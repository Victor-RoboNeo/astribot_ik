"""PolicyIK implementation of the SDK teleop update/solve controller interface."""
import time

import numpy as np
import torch

from ...sdk_backend import BodyOdometry
from ...simulation_state import BalanceFault
from .controller import PolicyIKModel, WXYZ_TO_XYZW, XYZW_TO_WXYZ, normalized_poses
from .official import compact_base, error_tools
from .teleop_axes import TeleopAxes
from .world import BASE_ACCEL, BASE_SPEED, DT


class SDKPolicyIK:
    """Consume one physics snapshot and return one guarded SDK command.

    The collector owns input handling, the SDK lease and command submission.
    Targets are the existing teleop world-frame arm_*_tool poses in XYZW.
    """

    stop_timeout = max(v/a for v, a in zip(BASE_SPEED, BASE_ACCEL)) + .4

    def __init__(self, robot, state_dir, *, checkpoint_dir=None, config_path=None):
        torch.set_num_threads(1)
        self.robot = robot
        self.model = PolicyIKModel(robot, state_dir, checkpoint_dir=checkpoint_dir,
                                   config_path=config_path)
        self.teleop_axes = TeleopAxes(self.model.config.teleop_frame)
        self.odometry = BodyOdometry(check_jumps=False)
        self.base_command = None
        self.base_position_gain = None
        self.world = None
        self.reset_tracking()

    def reset_tracking(self):
        self.stream = None
        self.started = None
        self.tier = -1
        self.teleop_axes.reset()
        self.input_tool = self.target_tool = None

    @torch.inference_mode()
    def update(self, feedback, initialize=False, simulation_state=None):
        if simulation_state is None:
            raise BalanceFault('PolicyIK requires coherent T1 simulator feedback')
        if self.world is None or initialize:
            self.world = self.model.initialize(simulation_state)
            self.reset_tracking()
        else:
            self.world.refresh(simulation_state)
        w, r = self.world, self.robot
        self.base_position_gain, _, self.base_command = w.chassis_mapping()
        self.odometry.pose[:] = compact_base(w.data, w.a.geometry.base)
        r.configuration.update(w.data.qpos)
        r.data = w.data
        if initialize:
            r.seed = r.data.qpos.copy()
            r.chassis = r.configuration.get_transform_frame_to_world('chassis_base', 'body')
        return r.data.qpos

    @torch.inference_mode()
    def solve(self, targets, feedback, dt, hand_enabled=(True, True), *, brake=False,
              hold_q=None, sample_dt=None):
        if abs(dt-DT) > 1e-8:
            raise ValueError('PolicyIK requires the trained 30 Hz command period')
        if self.world is None:
            raise RuntimeError('Update PolicyIK from simulation feedback before solving')
        tick = time.monotonic()
        tool = np.array([pose.as_list() for pose in targets])
        tool = normalized_poses(tool[:, XYZW_TO_WXYZ])[:, WXYZ_TO_XYZW]
        # The input mapper keeps the released wrist at its last world target.
        # Both poses remain constraints while either grip is active.
        if brake:
            self.reset_tracking()
            self.world.brake(hold_q)
        else:
            self.input_tool = tool.copy()
            tool = self.teleop_axes.map(tool, self.world.tool(), hand_enabled)
            self.target_tool = tool.copy()
            if self.stream is None:
                self.stream = self.model.new_stream(self.world)
                self.started = tick
            self.tier = self.stream.follow(tick - self.started, tool)
        position, velocity = self.world.command
        reference = getattr(self.stream, 'target_tool', None)
        p_mm, r_deg = error_tools(tool if reference is None else reference, self.world.tool())
        return position, velocity, (p_mm*.001, np.deg2rad(r_deg), (time.monotonic()-tick)*1000.)

    def diagnostics(self):
        w, stream = self.world, self.stream
        return {
            'ik/policyik_tier': np.int8(self.tier),
            'ik/policyik_guard_fraction': w.command_fraction,
            'ik/policyik_chunk_preferred': bool(stream and stream.preferred),
            'ik/policyik_chunk_velocity': stream.chunk_velocity if stream is not None else np.zeros(3),
            'ik/policyik_input_delay_s': getattr(stream, 'delay_s', 0.),
            'ik/policyik_reference_time_s': getattr(stream, 'reference_time_s', 0.),
            'ik/policyik_flip_xy': self.teleop_axes.frame == 'flip_xy',
            'ik/policyik_input_tool_xyzw': self.input_tool if self.input_tool is not None else w.tool(),
            'ik/policyik_mapped_tool_xyzw': self.target_tool if self.target_tool is not None else w.tool(),
            'ik/policyik_target_tool_xyzw': (stream.target_tool if stream is not None
                                            and getattr(stream, 'target_tool', None) is not None else w.tool()),
        }
