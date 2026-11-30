"""Thirty-Hz SDK controller with two world-frame wrist pose inputs."""
import json
import logging
import os
from pathlib import Path
import time

import mujoco
import numpy as np
import torch

from teleop.controllers.MINK.mink_player import MinkRobot
from teleop.sdk_backend import SDKBackend
from teleop.simulation_state import SimulationStateReader

from . import features as f
from .chassis_chunk import ChunkPolicy, ChunkTracker, SPEED
from .checkpoint_bundle import CheckpointBundle
from .configuration import load_config
from .mobile_policy import MobilePolicy
from .official import OfficialWorld, StreamingWristController, compact_base, error_tools, tool_pose
from .timed_tracking import TimedWristController
from .world import BASE_SPEED, DT

PACKAGE = Path(__file__).resolve().parent
HZ = round(1 / DT)
WXYZ_TO_XYZW = [0, 1, 2, 4, 5, 6, 3]
XYZW_TO_WXYZ = [0, 1, 2, 6, 3, 4, 5]
LOG = logging.getLogger(__name__)


def simulation_domain():
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if (os.environ.get('ASTRIBOT_ON_SIMULATION_MODE') != '1'
            or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or os.environ.get('ROBOT_TYPE') != 'T1'
            or not domain.isdecimal()):
        raise RuntimeError('Source scripts/sdk_collect_env.sh simulation for T1 PolicyIK')
    return domain


def normalized_poses(value):
    poses = np.asarray(value, dtype=float)
    if poses.shape[-2:] != (2, 7) or not np.isfinite(poses).all():
        raise ValueError('Expected two finite poses [x, y, z, qw, qx, qy, qz], left then right')
    norms = np.linalg.norm(poses[..., 3:], axis=-1, keepdims=True)
    if not np.all(np.abs(norms - 1.) <= .01):
        raise ValueError('Wrist quaternions must have unit norm')
    poses = poses.copy()
    poses[..., 3:] /= norms
    return poses


class PolicyIKModel:
    """Verified weights shared by the SDK teleop adapter and isolated replay."""

    def __init__(self, robot, state_dir, *, checkpoint_dir=None, config_path=None):
        self.robot = robot
        profile = json.loads((Path(state_dir) / 'sdk_simulation_profile.json').read_text())
        if (profile['backend'] != 'mujoco' or str(profile['ros_domain_id']) != simulation_domain()
                or profile['initial_pose']['name'] != 'sdk-home'):
            raise RuntimeError('PolicyIK requires the matching SDK Home MuJoCo simulator')
        self.config = load_config(config_path)
        self.bundle = CheckpointBundle(checkpoint_dir, default_directory=self.config.checkpoint_dir)
        self.release = self.bundle.release
        self.timed = self.release['mode'] == 'timed-flashsac'
        name = 'qualified.pt' if self.timed else 'policy_checkpoint.pt'
        ckpt = torch.load(self.bundle.open_weights(name), weights_only=True, map_location='cpu')
        if self.timed:
            if (ckpt['stage'], ckpt['format'], ckpt['updates'], ckpt['preview_ticks']) != (
                    2, 'policyik-timed-flashsac-v2', self.release['step'], 5):
                raise ValueError('Timed FlashSAC checkpoint disagrees with the installed release')
            self.policy = torch.jit.load(self.bundle.open_weights('runtime/waist_tracker.ts'),
                                         map_location='cpu').eval()
            # The kernel includes the actor AND its embedded, fine-tuned parent.
            parameters = self.policy.state_dict()
            for prefix, key in (('parent.', 'parent_policy'), ('actor.', 'actor')):
                actual_keys = {k[len(prefix):] for k in parameters if k.startswith(prefix)}
                if actual_keys != set(ckpt[key]):
                    raise ValueError(f'Exported kernel has unexpected {key} tensors')
                if any(not torch.equal(parameters[prefix + k], v) for k, v in ckpt[key].items()):
                    raise ValueError(f'Exported kernel does not match qualified.pt: {key}')
            self.chunk = None
        else:
            if (ckpt['stage'], ckpt['mode'], ckpt['step']) != (3, 'production', self.release['step']):
                raise ValueError('Expected the installed, validated whole-body PolicyIK checkpoint')
            self.chunk = ChunkPolicy.load(self.bundle.open_weights('chassis_chunk.pt'))
            self.state = ckpt['policy']
        if (SPEED[0], SPEED[2]) != BASE_SPEED:
            raise ValueError('Chassis window and whole-body velocity limits disagree')
        self.manifest = self.bundle.manifest
        expected_names = [f'astribot_torso_joint_{i}' for i in range(1, 5)]
        expected_names += [n for side in ('left_arm', 'right_arm') for n in self.manifest['parts'][side]['joint_names']]
        if self.manifest['robot'] != 'astribot_t1' or robot.torso_joint_names + robot.joint_names != expected_names:
            raise ValueError('T1 simulator joint ordering disagrees with the trained policy')

    @torch.inference_mode()
    def initialize(self, snapshot, *, apply_command=None):
        r = self.robot
        world = OfficialWorld(r, snapshot, self.manifest, apply_command=apply_command)
        world.chassis_mapping()
        home = mujoco.MjData(r.model)
        home.qpos[:] = world.data.qpos
        home.qpos[world.a.joint_qadr] = world.home[3:].numpy()
        mujoco.mj_kinematics(r.model, home)
        dp, dr = error_tools(tool_pose(home, world.sites), world.tool())
        if dp.max() > 5. or dr.max() > 1.:
            raise RuntimeError(f'Simulation is not at SDK Home: {dp} mm, {dr} deg; start a fresh simulator')
        wrist_p, wrist_r = world.wrists()
        bridged_p, bridged_r = world.tool_to_wrist(world.tool())
        if ((wrist_p - bridged_p).abs().max() > 2e-6
                or f.rotation_error(wrist_r, bridged_r).abs().max() > 2e-6):
            raise RuntimeError('SDK tool and trained wrist frame calibration disagree')
        if self.timed:
            world.stage = 2
            world.active[:3] = False
        else:
            self.policy = MobilePolicy(world.home).eval()
            self.policy.load_state_dict(self.state, strict=True)
        return world

    def new_stream(self, world):
        if self.timed:
            return TimedWristController(world, self.policy, self.config.replan_interval_s,
                                        preview_ticks=self.release['preview_ticks'])
        return StreamingWristController(world, self.policy, self.config.replan_interval_s,
                                        chunk=ChunkTracker(self.chunk))


class PolicyIKController:
    """Isolated replay client; SDK teleop uses SDKPolicyIK instead.

    step(left_wrist, right_wrist) takes world poses on the two arm link_7
    frames in [x, y, z, qw, qx, qy, qz]. Call continuously at 30 Hz.
    """

    def __init__(self, *, state_dir=None, checkpoint_dir=None):
        self.domain = simulation_domain()
        self.checkpoint_dir = checkpoint_dir
        self.state_dir = (Path(state_dir) if state_dir is not None else
                          Path(os.environ['ASTRIBOT_SIMU_ROOT']) / '.tmp')
        self.backend = None
        self.world = self.stream = None

    @torch.inference_mode()
    def __enter__(self):
        if self.backend is not None:
            raise RuntimeError('PolicyIK controller is already active')
        robot = MinkRobot('t1', with_base=True, with_torso=True, limit_policy='urdf', balance=True,
                         motion_profile='direct')
        model = PolicyIKModel(robot, self.state_dir, checkpoint_dir=self.checkpoint_dir)
        self.release = model.release
        self.reader = SimulationStateReader(self.state_dir / 'sdk_simulation_state.json', robot.model)
        self.backend = SDKBackend('simulation', HZ, with_base=True, with_torso=True,
                                  limit_policy='urdf', native_joint_limits=robot.native_joint_limits)
        try:
            self.world = model.initialize(self.reader.read(), apply_command=self._apply)
            self.stream = model.new_stream(self.world)
            self.backend.acquire()
        except BaseException:
            self._close_after_error()
            raise
        self._start = None
        self._next_tick = 0.
        return self

    def _apply(self, position, velocity):
        self.backend.send(position, velocity, DT)
        delay = self._next_tick - time.monotonic()
        if delay > 0.:
            time.sleep(delay)
        self.world.refresh(self.reader.read())

    def __exit__(self, exc_type, exc, tb):
        if exc is None:
            self.close()
        else:
            self._close_after_error()

    def close(self):
        backend, self.backend = self.backend, None
        if backend is not None:
            try:
                backend.hold()
            finally:
                backend.close()

    def _close_after_error(self):
        try:
            self.close()
        except Exception:
            LOG.exception('Unable to hold or release the simulator after a controller error')

    def _require_active(self):
        if self.backend is None or not self.backend.acquired:
            raise RuntimeError('Use PolicyIKController in a with block')

    @torch.inference_mode()
    def measured_wrists(self):
        """Left and right world wrist poses in the input convention."""
        self._require_active()
        self.world.refresh(self.reader.read())
        p, r = self.world.wrists()
        return normalized_poses(np.c_[p[0].numpy(), r[0].numpy()])

    def step(self, left_wrist, right_wrist):
        """Advance the controller from one pair of link_7 wrist targets."""
        return self._step((left_wrist, right_wrist), sdk_tool=False)

    def step_sdk_tools(self, left_tool, right_tool):
        """Advance from the calibrated SDK arm_*_tool frames, also in world WXYZ."""
        return self._step((left_tool, right_tool), sdk_tool=True)

    @torch.inference_mode()
    def _step(self, pair, *, sdk_tool):
        self._require_active()
        try:
            target = normalized_poses(pair)
            if target.shape != (2, 7):
                raise ValueError('Supply a single pose per wrist for each step')
            delay = self._next_tick - time.monotonic()
            if delay > 0.:
                time.sleep(delay)
            tick = time.monotonic()
            if self._start is None:
                self._start = tick
            elapsed = tick - self._start
            # Anchor the cadence to the first tick. Time spent reading the
            # previous sample must not accumulate as drift on every step.
            self._next_tick = self._start + (int(elapsed / DT) + 1) * DT
            world = self.world
            world.refresh(self.reader.read())
            tool = target[:, WXYZ_TO_XYZW] if sdk_tool else world.wrist_to_sdk_tool(target)
            tier = self.stream.follow(elapsed, tool, wrist=None if sdk_tool else target)
            if sdk_tool:
                measured = world.tool()[:, XYZW_TO_WXYZ]
            else:
                p, r = world.wrists()
                measured = np.c_[p[0].numpy(), r[0].numpy()]
            reference = getattr(self.stream, 'target_tool', None)
            if reference is None:
                delayed = target
            elif sdk_tool:
                delayed = reference[:, XYZW_TO_WXYZ]
            else:
                dp, dr = world.tool_to_wrist(reference)
                delayed = np.c_[dp[0].numpy(), dr[0].numpy()]
            return {'actual': normalized_poses(measured), 'tier': tier, 'guard_fraction': world.command_fraction,
                    'tracking_target': delayed,
                    'base_world': compact_base(world.data, world.a.geometry.base),
                    'wheels': len(world.snapshot['support_wheels']), 'com_margin_m': world.margin,
                    'simulation_time_s': world.snapshot['simulation_time_s'],
                    'chunk_preferred': self.stream.preferred,
                    'locked_torso_ref_rad': world.ref[0, 5:7].numpy().copy()}
        except BaseException:
            self._close_after_error()
            raise
