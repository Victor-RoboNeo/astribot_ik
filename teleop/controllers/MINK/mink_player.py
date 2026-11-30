"""Render Mink IK directly in MuJoCo, without the ROS/SDK control loop."""
import argparse
from collections import deque
from contextlib import nullcontext
from functools import partial
from importlib.metadata import PackageNotFoundError
import json
import math
import os
from pathlib import Path
import struct
import sys
import threading
import time
import zlib

import numpy as np

from .arm_reference import ArmReferenceLimit
from .arm_continuity import (ArmCommandContinuity, ArmCommandPositionLimit, ARM_TRACKING_RESPONSE_S,
                             ARM_HOLD_POSITION_M, ARM_HOLD_ROTATION_DEG, ARM_HOLD_MIN_QUAT_DOT)
from .ik_backend import IKRequest, add_ik_backend_argument, checked_velocity, load_ik_backend
from ... import ROOT
from ...cli import positive
from ...trajectory import Pose, Trajectory
from ...viewer import managed_viewer, set_camera

SIDES = ("left", "right")
MOTION_PROFILES = ("auto", "coordinated")
_ARM_TEMPORAL_COST = .05


def _arm_velocity_task(mink, nv, dofs):
    """Prefer the previous accepted velocity without imposing an A/J box."""
    class ArmVelocityTask(mink.Task):
        def __init__(self):
            self.dofs = np.asarray(dofs, dtype=int)
            self.previous_velocity = np.zeros(len(self.dofs))
            self.error = np.zeros(len(self.dofs))
            self.jacobian = np.eye(nv)[self.dofs]
            super().__init__(np.full(len(self.dofs), _ARM_TEMPORAL_COST))

        def prepare(self, velocity, dt):
            self.previous_velocity[:] = velocity
            self.error[:] = -self.previous_velocity * dt

        def compute_error(self, configuration):
            return self.error

        def compute_jacobian(self, configuration):
            return self.jacobian

    return ArmVelocityTask()


def pose_to_se3(pose, mink):
    return mink.SE3(np.concatenate([pose.quaternion[[3, 0, 1, 2]], pose.position]))


def se3_to_pose(transform):
    return Pose(transform.translation().copy(), transform.rotation().wxyz[[1, 2, 3, 0]])


def resolve_motion_profile(profile, *, with_base, with_torso, simulation=True):
    if profile == "auto":
        return "coordinated" if simulation and with_base and with_torso else "direct"
    if profile != "coordinated":
        raise ValueError(f"unknown motion profile: {profile}")
    if not simulation:
        raise ValueError("coordinated is only supported for Astribot simulation")
    if not (with_base and with_torso):
        raise ValueError("coordinated requires --with-base --with-torso")
    return profile


class MinkRobot:
    """Mink IK for dual-arm targets, with optional torso and planar base motion."""

    def __init__(self, robot, initial_joints=None, max_velocity=0.7, *,
                 with_base=False, max_base_velocity=0.25, max_base_yaw_velocity=0.4,
                 with_torso=False, max_torso_velocity=0.25, max_wrist_velocity=None,
                 arm_velocity_profile="configured", arm_dynamics_profile="bounded",
                 limit_policy="guarded", urdf_path=None,
                 motion_profile="auto", motion_config=None,
                 balance=False, balance_config=None, ik_backend="mink", load_sdk_home=False,
                 continuous_whole_body=False):
        if motion_profile != "direct":
            motion_profile = resolve_motion_profile(motion_profile, with_base=with_base,
                                                     with_torso=with_torso)
        coordinated = motion_profile == "coordinated"
        if arm_dynamics_profile not in ("bounded", "soft"):
            raise ValueError(f"unknown arm dynamics profile: {arm_dynamics_profile}")
        if arm_dynamics_profile == "soft" and (
                motion_profile != "direct" or with_base or with_torso or ik_backend != "mink"):
            raise ValueError("soft arm dynamics requires direct dual-arm MINK without base or torso")
        # Native coordinated continuity already uses a temporal objective and
        # has no added software A/J box. Report that effective behavior only.
        self.arm_dynamics_profile = ("soft" if continuous_whole_body and limit_policy == "urdf"
                                     else arm_dynamics_profile)
        if continuous_whole_body and (not coordinated or ik_backend != "mink"):
            raise ValueError("whole-body continuity requires coordinated MINK")
        self.continuous_whole_body = continuous_whole_body
        if motion_config is not None and not coordinated:
            raise ValueError("motion_config requires coordinated torso and base motion")
        import mink
        import mujoco
        import qpsolvers

        self.mink, self.mj = mink, mujoco
        self.ik_backend = ik_backend
        self._ik_solver = load_ik_backend(ik_backend)
        if limit_policy not in ("guarded", "urdf"):
            raise ValueError(f"unknown limit policy: {limit_policy}")
        self.limit_policy = limit_policy
        if arm_velocity_profile not in ("configured", "model"):
            raise ValueError(f"unknown arm velocity profile: {arm_velocity_profile}")
        self.arm_velocity_profile = "model" if limit_policy == "urdf" else arm_velocity_profile
        self.arm_velocity_provenance = None
        if "daqp" not in qpsolvers.available_solvers:
            raise ValueError("DAQP is unavailable; run scripts/install_mink_teleop.sh")
        # Load the same scene/configuration as the simulator, without importing its envs.
        sys.path.insert(0, str(ROOT / "src"))
        from simu_utils.config_loader import load_config

        previous_root = os.environ.get("ASTRIBOT_SIMU_ROOT")
        os.environ["ASTRIBOT_SIMU_ROOT"] = str(ROOT)
        try:
            config, _ = load_config(robot, backend="mujoco", verbose=False)
        finally:
            if previous_root is None:
                os.environ.pop("ASTRIBOT_SIMU_ROOT", None)
            else:
                os.environ["ASTRIBOT_SIMU_ROOT"] = previous_root
        self.model_path = config["model_path"]
        self.model = mujoco.MjModel.from_xml_path(self.model_path)
        self.model.vis.global_.fovy = 45.0
        self.joint_names = [f"astribot_arm_{s}_joint_{i}" for s in SIDES for i in range(1, 8)]
        ids = np.array([self.model.joint(n).id for n in self.joint_names])
        self.qids = self.model.jnt_qposadr[ids].copy()
        self.dids = self.model.jnt_dofadr[ids].copy()
        self.with_torso = with_torso
        self.torso_joint_names = [f"astribot_torso_joint_{i}" for i in range(1, 5)] if with_torso else []
        torso_ids = np.array([self.model.joint(n).id for n in self.torso_joint_names], dtype=int)
        self.torso_qids = self.model.jnt_qposadr[torso_ids].copy()
        self.torso_dids = self.model.jnt_dofadr[torso_ids].copy()
        self.controlled_joint_names = self.joint_names + self.torso_joint_names
        self.native_joint_limits, self.limit_provenance = {}, None
        if limit_policy == "urdf":
            from .model_limits import load_urdf_limits
            self.native_joint_limits, self.limit_provenance = load_urdf_limits(
                self.controlled_joint_names, urdf_path)
            for name, bounds in self.native_joint_limits.items():
                jid = self.model.joint(name).id
                self.model.jnt_limited[jid] = "lower" in bounds
                if "lower" in bounds:
                    self.model.jnt_range[jid] = [bounds["lower"], bounds["upper"]]
        self.with_base = with_base
        base_joint = self.model.joint("chassis_free").id
        self.base_qadr = int(self.model.jnt_qposadr[base_joint])
        self.base_dadr = int(self.model.jnt_dofadr[base_joint])
        self.base_dids = self.base_dadr + np.array([0, 1, 5])
        active = set(self.dids.tolist())
        active.update(self.torso_dids.tolist())
        if coordinated:
            # Keep measured/startup waist yaw fixed in every solve, including
            # the balance controller's braking fallback.
            active.discard(int(self.torso_dids[-1]))
        if with_base:
            active.update(self.base_dids.tolist())
        self.frozen = sorted(set(range(self.model.nv)) - active)
        self.configuration = mink.Configuration(self.model)
        q = self.model.qpos0.copy()
        # A bent-elbow, nonsingular starting pose. File-provided values override it.
        for side in SIDES:
            values = [0.7 if side == "left" else -0.7, -0.8,
                      -0.2 if side == "left" else 0.2, 1.1, 0.0, 0.1, 0.0]
            for i, value in enumerate(values, 1):
                joint = self.model.joint(f"astribot_arm_{side}_joint_{i}").id
                low, high = self.model.jnt_range[joint]
                q[self.model.jnt_qposadr[joint]] = np.clip(value, low + 1e-4, high - 1e-4)
        for name, value in (initial_joints or {}).items():
            joint = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint < 0:
                raise ValueError(f"unknown initial joint: {name}")
            if self.model.jnt_type[joint] not in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
                raise ValueError(f"initial_joints only supports scalar joints: {name}")
            if self.model.jnt_limited[joint] and not self.model.jnt_range[joint, 0] <= value <= self.model.jnt_range[joint, 1]:
                raise ValueError(f"initial joint outside model limits: {name}={value}")
            q[self.model.jnt_qposadr[joint]] = value
        self.configuration.update(q)
        self.seed = self.configuration.q.copy()
        self.data = mujoco.MjData(self.model)
        self.data.qpos[:] = self.seed
        mujoco.mj_forward(self.model, self.data)
        self.chassis = self.configuration.get_transform_frame_to_world("chassis_base", "body")
        self.base_trail = deque(maxlen=1000)
        self.base_trail.append(self.base_ground_position())
        prefer_arm_motion = not (with_base or with_torso) and self._ik_solver is None
        # A saturated wrist rotation must not trade away a stationary TCP.
        self.tasks = [
            mink.FrameTask(f"arm_{s}_tool", "site", position_cost=20.0 if prefer_arm_motion else 1.0,
                           orientation_cost=1.0, lm_damping=1e-6)
            for s in SIDES
        ]
        # Active dual-arm MINK only uses this posture to break a travel tie.
        self.posture = mink.PostureTask(self.model, cost=0.05 if with_base else 1e-5)
        self.posture.set_target_from_configuration(self.configuration)
        self.freeze = mink.DofFreezingTask(self.model, dof_indices=self.frozen)
        self._arm_dofs = np.split(self.dids, 2)
        self._arm_freeze = tuple(mink.DofFreezingTask(self.model, dof_indices=ids.tolist())
                                 for ids in self._arm_dofs)
        self.held_arms = (False, False)
        self.reference_qids = np.r_[self.qids, self.torso_qids[:3]] if continuous_whole_body else self.qids
        reference_dofs = np.r_[self.dids, self.torso_dids[:3]] if continuous_whole_body else self.dids
        self.reference_joint_names = self.joint_names + (self.torso_joint_names[:3] if continuous_whole_body else [])
        continuous = prefer_arm_motion or continuous_whole_body
        self.arm_continuity = (ArmCommandContinuity(
            mink, self.model.nv, reference_dofs,
            stop_groups=((14, 15, 16),) if continuous_whole_body else (),
            enforced=self.arm_dynamics_profile == "bounded") if continuous else None)
        self.arm_temporal = (_arm_velocity_task(mink, self.model.nv, reference_dofs)
                             if prefer_arm_motion and self.arm_dynamics_profile == "soft" else None)
        self.arm_position_limit = (ArmCommandPositionLimit(mink, self.model, self.reference_qids, reference_dofs)
                                   if continuous else None)
        self._arm_awake = [False, False]
        self._arm_quiet_s = [0., 0.]
        self._arm_last_targets = [None, None]
        self.limits = [mink.ConfigurationLimit(
            self.model, gain=1.0 if limit_policy == "urdf" else 0.95)]
        velocities = ({n: bounds["velocity"] for n, bounds in self.native_joint_limits.items()
                       if "velocity" in bounds} if limit_policy == "urdf" else
                      {**{n: max_velocity for n in self.joint_names},
                       **{n: max_torso_velocity for n in self.torso_joint_names}})
        if continuous_whole_body and limit_policy != "urdf":
            if max_wrist_velocity is None:
                max_wrist_velocity = 1.5
            # Guarded mode uses the requested software caps. URDF mode above
            # keeps the model's native speeds, including continuous whole-body IK.
            for name in self.reference_joint_names:
                cap = (max_torso_velocity if name in self.torso_joint_names else
                       max_wrist_velocity if name.endswith(("_5", "_6", "_7")) else max_velocity)
                velocities[name] = min(velocities.get(name, np.inf), cap)
        if max_wrist_velocity is not None:
            if not math.isfinite(max_wrist_velocity) or max_wrist_velocity <= 0:
                raise ValueError("max_wrist_velocity must be finite and positive")
            if limit_policy == "guarded":
                for side in SIDES:
                    for joint in (5, 6, 7):
                        velocities[f"astribot_arm_{side}_joint_{joint}"] = max_wrist_velocity
        if self.arm_velocity_profile == "model":
            from .model_limits import load_urdf_limits
            if self.native_joint_limits:
                arm_bounds, provenance = self.native_joint_limits, self.limit_provenance
            else:
                arm_bounds, provenance = load_urdf_limits(self.joint_names, urdf_path)
            if any("velocity" not in arm_bounds[name] for name in self.joint_names):
                raise ValueError("model arm velocity profile requires every arm joint's URDF speed")
            # This profile only selects arm speeds. Guarded position, feedback
            # and command validation retain their existing semantics on hardware.
            velocities.update({name: arm_bounds[name]["velocity"] for name in self.joint_names})
            self.arm_velocity_provenance = provenance
        self.joint_velocity_limits = velocities
        self.arm_reference_limit = (ArmReferenceLimit(
            mink, self.model.nv, self.reference_qids, reference_dofs,
            [velocities.get(n, np.inf) for n in self.reference_joint_names],
            enforced=not (continuous_whole_body and limit_policy == "urdf"))
            if continuous or not (with_base or with_torso) else None)
        if velocities:
            self.limits.append(mink.VelocityLimit(self.model, velocities))
        if with_base and limit_policy != "urdf":
            self.limits.append(mink.FreeJointVelocityLimit(
                self.model, joint_name="chassis_free",
                max_linear_velocity=max_base_velocity,
                max_angular_velocity=max_base_yaw_velocity,
            ))
        self.motion_profile = motion_profile
        self.motion_policy = None
        self.sdk_home = None
        if robot == "t1" and (coordinated or load_sdk_home):
            from ...sdk_simulation import sdk_home_initial_positions
            try:
                self.sdk_home = sdk_home_initial_positions(config)
            except PackageNotFoundError:
                if load_sdk_home:
                    raise
                # Standalone coordinated Mink can run without the Astribot SDK.
        self.arm_motion_preference = None
        if continuous:
            from .arm_motion import ArmMotionPreference
            self.arm_motion_preference = ArmMotionPreference(self, whole_body=continuous_whole_body)
        self.balance = None
        if balance:
            from .balance import SupportBalance
            self.balance = SupportBalance(self, balance_config)
            self.limits.append(self.balance)
        self.chassis_ramp = None
        self.native_chassis_speed = None
        if coordinated:
            from .chassis_rate import ChassisRateLimit
            from .coordinated_motion import CoordinatedMotion
            self.chassis_ramp = ChassisRateLimit(self)
            self.limits.append(self.chassis_ramp)
            if limit_policy == "urdf":
                from .chassis_speed import NativeChassisSpeedLimit
                self.native_chassis_speed = NativeChassisSpeedLimit(self, config["omni"])
                self.limits.append(self.native_chassis_speed)
            self.motion_policy = CoordinatedMotion(self, motion_config, sdk_home=self.sdk_home)

    def base_ground_position(self):
        position = self.configuration.q[self.base_qadr:self.base_qadr + 3].copy()
        position[2] = 0.012
        return position

    def poses(self):
        return tuple(se3_to_pose(self.configuration.get_transform_frame_to_world(
            f"arm_{side}_tool", "site")) for side in SIDES)

    def to_world(self, poses, frame):
        if frame == "world":
            return poses
        return tuple(se3_to_pose(self.chassis @ pose_to_se3(p, self.mink)) for p in poses)

    def reset_arm_tracking(self):
        self._arm_awake = [False, False]
        self._arm_quiet_s = [0., 0.]
        self._arm_last_targets = [None, None]
        if self.arm_continuity is not None:
            self.arm_continuity.reset()

    def reset(self):
        self.reset_arm_tracking()
        self.configuration.update(self.seed)
        self.data.qpos[:] = self.seed
        self.data.qvel[:] = 0
        self.data.time = 0.0
        self.mj.mj_forward(self.model, self.data)
        self.base_trail.clear()
        self.base_trail.append(self.base_ground_position())
        if self.motion_policy is not None:
            self.motion_policy.set_reference(self.seed)
        if self.balance is not None:
            self.balance.set_measured(self.seed, np.zeros(self.model.nv))
        if self.chassis_ramp is not None:
            self.chassis_ramp.reset(self.seed)

    def solve_velocity(self, tasks, dt, *, limits, constraints, targets=None,
                       hand_enabled=(True, True), brake=False, **solver_options):
        if self._ik_solver is None:
            return self.mink.solve_ik(self.configuration, tasks, dt, "daqp",
                                      limits=limits, constraints=constraints, **solver_options)

        self.configuration.check_limits(safety_break=False)
        qp = self.mink.build_ik(self.configuration, tasks, dt, limits=limits, constraints=constraints)
        request = IKRequest(
            model=self.model, qpos=self.configuration.q, qvel=self.data.qvel, dt=dt,
            phase="brake" if brake else "track",
            targets=None if brake or targets is None else np.array([p.as_list() for p in targets]),
            hand_enabled=(False, False) if brake else tuple(hand_enabled),
            P=qp.P, c=qp.q, G=qp.G, h=qp.h, A=qp.A, b=qp.b,
        )
        return checked_velocity(self._ik_solver.solve(request), request,
                                problem=qp, frozen=self.frozen, selector=self.ik_backend)

    def _seed_tracking_reference(self, reference):
        reference = np.asarray(reference, dtype=float)
        if reference.shape != self.reference_qids.shape or not np.isfinite(reference).all():
            raise ValueError("reference must contain one finite angle per tracked joint")
        planned = self.configuration.q.copy()
        self.arm_reference_limit.update(planned)
        planned[self.reference_qids] = reference
        self.configuration.update(planned)

    def _prepare_arm_reference(self, targets, hand_enabled, arm_reference, dt):
        """Latch stable arms; active motion follows continuously through deadband."""
        self._seed_tracking_reference(arm_reference)
        if self.arm_continuity is None:
            return tuple(not enabled or (
                np.linalg.norm(target.position - previous.position) <= ARM_HOLD_POSITION_M
                and abs(target.quaternion @ previous.quaternion) >= ARM_HOLD_MIN_QUAT_DOT)
                for target, previous, enabled in zip(targets, self.poses(), hand_enabled))
        held = []
        for side, (target, previous, enabled) in enumerate(zip(targets, self.poses(), hand_enabled)):
            close = (np.linalg.norm(target.position - previous.position) <= ARM_HOLD_POSITION_M
                     and abs(target.quaternion @ previous.quaternion) >= ARM_HOLD_MIN_QUAT_DOT)
            if not enabled:
                self._arm_awake[side] = False
                self._arm_quiet_s[side] = 0.
                self.arm_continuity.stop_side(side)
            elif not close:
                self._arm_awake[side] = True
            last = self._arm_last_targets[side]
            quiet = (last is not None and np.linalg.norm(target.position - last.position) < 2e-5
                     and abs(target.quaternion @ last.quaternion) > math.cos(0.0002 / 2))
            self._arm_quiet_s[side] = self._arm_quiet_s[side] + dt if quiet else 0.
            speed = np.max(np.abs(self.arm_continuity.velocity[side*7:(side+1)*7]))
            acceleration = np.max(np.abs(self.arm_continuity.acceleration[side*7:(side+1)*7]))
            if enabled and close and self._arm_quiet_s[side] >= .12 and speed < 1e-4 and acceleration < .01:
                self._arm_awake[side] = False
                self.arm_continuity.stop_side(side)
            held.append(not enabled or not self._arm_awake[side])
            self._arm_last_targets[side] = target
        return tuple(held)

    def step(self, targets, dt, hand_enabled=(True, True), *, brake=False, hold_q=None, sample_dt=None,
             arm_reference=None, joint_reference=None):
        started = time.perf_counter()
        self.held_arms = (False, False)
        limits = self.limits
        continuity = None
        measured_poses = measured_q = None
        if joint_reference is not None:
            if not self.continuous_whole_body or arm_reference is not None:
                raise ValueError("joint_reference requires coordinated MINK continuity")
            measured_poses = self.poses()
            measured_q = self.configuration.q.copy()
            self._seed_tracking_reference(joint_reference)
            limits = [*limits, self.arm_reference_limit, self.arm_position_limit]
            # Position/velocity/lead boxes set the stopping distance. The
            # coupled support and chassis inequalities are checked by the QP.
            joint_limits = [limit for limit in limits if limit is not self.balance and limit is not self.chassis_ramp]
            continuity = self.arm_continuity.prepare(self.configuration, dt, joint_limits, self.held_arms)
            limits = [*limits, continuity]
        if arm_reference is not None:
            if brake or self.arm_reference_limit is None or self.continuous_whole_body:
                raise ValueError("arm reference is only supported for direct dual-arm tracking")
            self.held_arms = self._prepare_arm_reference(targets, hand_enabled, arm_reference, dt)
            limits = [*limits, self.arm_reference_limit]
            if self.arm_continuity is not None:
                limits = [*limits, self.arm_position_limit]
                limits = [*limits, self.arm_continuity.prepare(self.configuration, dt, limits, self.held_arms)]
        for task, target in zip(self.tasks, targets):
            task.set_target(pose_to_se3(target, self.mink))
            task.gain = (1. - math.exp(-dt / ARM_TRACKING_RESPONSE_S)
                         if ((arm_reference is not None or joint_reference is not None)
                             and self.arm_continuity is not None) else 1.)
        tracking_tasks = [task for task, held in zip(self.tasks, self.held_arms) if not held]
        arm_constraints = [task for task, held in zip(self._arm_freeze, self.held_arms) if held]
        refine_posture = None
        policy = None if brake else self.motion_policy
        prefer_arm_motion = self.arm_motion_preference is not None and not brake and policy is None
        if policy is None:
            # Solve for EEF tracking first; Home must not pull shoulder/elbow
            # joints while the operator is trying to move only the wrist.
            regularizers = [] if prefer_arm_motion else [self.posture]
            if prefer_arm_motion:
                previous_velocity = None
                if self.arm_temporal is not None:
                    previous_velocity = self.arm_continuity.velocity.copy()
                    self.arm_temporal.prepare(previous_velocity, dt)
                    regularizers.append(self.arm_temporal)
                # Exact wrist motion retains its priority. General refinement
                # also references the last accepted velocity in the EEF null
                # space instead of replacing it with a history-free L1 choice.
                refine_posture = partial(self.arm_motion_preference.refine,
                    targets=targets, held=self.held_arms, previous_velocity=previous_velocity)
        else:
            regularizers = policy.prepare(targets, dt, hand_enabled, sample_dt=sample_dt,
                                          measured_poses=measured_poses, measured_q=measured_q)
            tracking_tasks = policy.tracking_tasks
            refine_posture = policy.refine_continuous if joint_reference is not None else policy.refine_home
        constraints = [self.freeze, *arm_constraints]
        if brake and self.chassis_ramp is not None:
            constraints.append(self.chassis_ramp.stop_all.prepare(dt))
        if policy is not None:
            constraints += policy.constraints
        if self.balance is not None:
            velocity = self.balance.solve(tracking_tasks + regularizers, dt,
                limits, constraints, brake=brake, hold_q=hold_q,
                fallback_constraints=policy.braking_constraints if policy is not None else arm_constraints,
                command_history=continuity, refine_posture=refine_posture,
                targets=targets, hand_enabled=hand_enabled)
        elif all(self.held_arms):
            velocity = np.zeros(self.model.nv)
        else:
            solver_options = {"primal_tol": 1e-9, "damping": 1e-6} if prefer_arm_motion else {}
            velocity = self.solve_velocity(
                tracking_tasks + regularizers, dt, limits=limits, constraints=constraints,
                targets=targets, hand_enabled=hand_enabled, brake=brake, **solver_options,
            )
            if refine_posture is not None:
                refined = refine_posture(velocity, dt,
                    [limit.compute_qp_inequalities(self.configuration, dt) for limit in limits],
                    [task.compute_jacobian(self.configuration) for task in constraints])
                if refined is not None:
                    velocity = refined
        if not np.isfinite(velocity).all():
            raise ValueError("IK returned a nonfinite velocity")
        if joint_reference is not None:
            # Balance may have chosen verified braking over a tracking equality.
            self.held_arms = tuple(held and np.max(np.abs(velocity[ids])) < 1e-8
                                   for ids, held in zip(self._arm_dofs, self.held_arms))
        else:
            for indices, held in zip(self._arm_dofs, self.held_arms):
                if held:
                    velocity[indices] = 0.0
        if (arm_reference is not None or joint_reference is not None or self.arm_temporal is not None) and self.arm_continuity is not None:
            self.arm_continuity.accept(velocity, dt)
        if self.chassis_ramp is not None:
            self.chassis_ramp.accept(self.configuration, velocity, dt)
        if self.motion_policy is not None:
            self.motion_policy.accept_velocity(velocity, brake=brake)
        base_rotation = self.configuration.get_transform_frame_to_world("chassis_base", "body").rotation().as_matrix()
        base_velocity = velocity[self.base_dadr:self.base_dadr + 6]
        self.base_velocity_body = np.concatenate([base_rotation.T @ base_velocity[:3], base_velocity[3:]])
        self.configuration.integrate_inplace(velocity, dt)
        solve_ms = 1000 * (time.perf_counter() - started)
        # Kinematic visualization: never instantiate an SDK/ROS controller or mj_step.
        self.data.qpos[:] = self.configuration.q
        self.data.qvel[:] = velocity
        self.data.time += dt
        self.mj.mj_forward(self.model, self.data)
        if self.with_base:
            position = self.base_ground_position()
            if np.linalg.norm(position - self.base_trail[-1]) >= 0.002:
                self.base_trail.append(position)
        errors = np.array([task.compute_error(self.configuration) for task in self.tasks])
        return np.linalg.norm(errors[:, :3], axis=1), np.linalg.norm(errors[:, 3:], axis=1), solve_ms, float(np.max(np.abs(velocity[self.dids])))


def make_demo(robot, robot_type, kind="circle", distance=1.0, duration=12.0,
              helix_radius=0.02, helix_turns=3.0):
    """Dual-hand paths anchored to initial FK; forward is chassis-local +X.

    This matches the chest mesh and lidar_front placement in the MJCF.
    """
    start = robot.poses()
    rows = []
    duration = duration if kind in ("forward", "helix") else 10.0
    rotation = robot.chassis.rotation().as_matrix()
    direction = rotation[:, 0]
    samples = int(math.ceil(duration * 50)) + 1 if kind in ("forward", "helix") else 101
    for t in np.linspace(0, duration, samples):
        angle = 2 * np.pi * t / duration
        poses = []
        for i, pose in enumerate(start):
            if kind in ("forward", "helix"):
                u = t / duration
                progress = u ** 3 * (10 - 15 * u + 6 * u * u)
                offset = distance * progress * direction
                if kind == "helix":
                    # Common phase preserves hand spacing. The offset vanishes
                    # at the start, preserving the original initial target.
                    phase = 2 * np.pi * helix_turns * progress
                    offset += rotation @ np.array([
                        0.0, helix_radius * np.sin(phase),
                        helix_radius * (1 - np.cos(phase)),
                    ])
            else:
                offset = np.array([0.0, (1 if i == 0 else -1) * 0.025 * np.sin(angle),
                                   0.025 * (1 - np.cos(angle))])
            poses.append(Pose(pose.position + offset, pose.quaternion).as_list())
        rows.append({"t": float(t), "left": poses[0], "right": poses[1]})
    joints = {robot.model.joint(i).name: float(robot.seed[robot.model.jnt_qposadr[i]])
              for i in range(robot.model.njnt)
              if robot.model.jnt_type[i] in (int(robot.mj.mjtJoint.mjJNT_HINGE), int(robot.mj.mjtJoint.mjJNT_SLIDE))
              and not robot.model.joint(i).name.startswith("wheel_")}
    return Trajectory.from_dict({"schema_version": 1, "robot": robot_type, "frame": "world",
                                 "initial_joints": joints, "keyframes": rows})


def draw_targets(scene, robot, paths, targets, reset=True):
    mj = robot.mj
    if reset:
        scene.ngeom = 0

    def sphere(position, color, radius):
        if scene.ngeom >= scene.maxgeom:
            return
        mj.mjv_initGeom(scene.geoms[scene.ngeom], mj.mjtGeom.mjGEOM_SPHERE,
                       np.array([radius, radius, radius]), position, np.eye(3).ravel(),
                       np.asarray(color, dtype=np.float32))
        scene.ngeom += 1

    def line(a, b, color):
        if scene.ngeom >= scene.maxgeom or np.linalg.norm(a - b) < 1e-9:
            return
        geom = scene.geoms[scene.ngeom]
        mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_LINE, np.zeros(3), np.zeros(3),
                       np.eye(3).ravel(), np.asarray(color, dtype=np.float32))
        mj.mjv_connector(geom, mj.mjtGeom.mjGEOM_LINE, 2.0, a, b)
        scene.ngeom += 1

    colors = ([0.05, 0.9, 1.0, 1.0], [1.0, 0.45, 0.1, 1.0])
    if robot.with_base:
        trail = list(robot.base_trail) + [robot.base_ground_position()]
        for a, b in zip(trail[:-1], trail[1:]):
            line(a, b, [1.0, 0.85, 0.1, 1.0])
        origin = robot.seed[robot.base_qadr:robot.base_qadr + 3].copy()
        origin[2] = 0.012
        # A persistent footprint at the start makes base translation visible.
        corners = [origin + [x, y, 0] for x, y in
                   [(-0.24, -0.24), (0.24, -0.24), (0.24, 0.24), (-0.24, 0.24), (-0.24, -0.24)]]
        for a, b in zip(corners[:-1], corners[1:]):
            line(a, b, [1.0, 0.85, 0.1, 1.0])
        sphere(origin, [1.0, 0.85, 0.1, 1.0], 0.018)
    actual = robot.poses()
    for path, target, achieved, color in zip(paths, targets, actual, colors):
        for a, b in zip(path[:-1], path[1:]):
            line(a, b, color)
        sphere(target.position, [*color[:3], 0.35], 0.014)
        sphere(achieved.position, [0.25, 1.0, 0.25, 1.0], 0.007)
        rotation = pose_to_se3(target, robot.mink).rotation().as_matrix()
        for axis in range(3):
            rgb = [0.15, 0.15, 0.15, 1.0]
            rgb[axis] = 1.0
            line(target.position, target.position + 0.07 * rotation[:, axis], rgb)


def save_snapshot(path, robot, paths, targets):
    """Write PNG without an additional imaging dependency."""
    mj = robot.mj
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    set_camera(camera, robot, paths)
    robot.model.vis.global_.offwidth = max(960, robot.model.vis.global_.offwidth)
    robot.model.vis.global_.offheight = max(720, robot.model.vis.global_.offheight)
    with mj.Renderer(robot.model, height=720, width=960) as renderer:
        renderer.update_scene(robot.data, camera=camera)
        draw_targets(renderer.scene, robot, paths, targets, reset=False)
        pixels = renderer.render()
    height, width = pixels.shape[:2]
    rows = b"".join(b"\x00" + row.tobytes() for row in pixels)

    def chunk(kind, content):
        return struct.pack("!I", len(content)) + kind + content + struct.pack("!I", zlib.crc32(kind + content) & 0xffffffff)

    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack("!2I5B", width, height, 8, 2, 0, 0, 0))
    Path(path).write_bytes(png + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))


def main(argv=None):
    parser = argparse.ArgumentParser(description="Mink dual-hand kinematic trajectory viewer (no ROS/SDK)")
    parser.add_argument("--robot", choices=["s1", "t1"], default="t1")
    parser.add_argument("--trajectory", type=Path, help="JSON: timed left/right xyz+xyzw poses")
    parser.add_argument("--write-demo", type=Path, help="export a complete example JSON and exit")
    parser.add_argument("--demo", choices=["circle", "forward", "helix"], default="circle")
    parser.add_argument("--forward-distance", type=positive, default=1.0, help="forward/helix demo axial travel (m)")
    parser.add_argument("--forward-duration", type=positive, default=12.0, help="forward/helix demo duration (s)")
    parser.add_argument("--helix-radius", type=positive, default=0.02, help="helix radius in the initial chassis YZ plane (m)")
    parser.add_argument("--helix-turns", type=positive, default=3.0, help="number of helix turns")
    parser.add_argument("--with-base", action="store_true", help="include chassis x/y/yaw in Mink IK")
    parser.add_argument("--with-torso", action="store_true", help="include torso joints; coordinated freezes torso yaw")
    parser.add_argument("--max-base-velocity", type=positive, default=0.25, help="per-axis base-frame translation limit (m/s)")
    parser.add_argument("--max-base-yaw-velocity", type=positive, default=0.4, help="base yaw speed limit (rad/s)")
    parser.add_argument("--max-torso-velocity", type=positive, default=0.25, help="torso joint speed limit in guarded mode (rad/s)")
    parser.add_argument("--limit-policy", choices=("guarded", "urdf"), default="guarded",
                        help="guarded: existing motion bounds; urdf: native joint bounds without extra base speed caps")
    parser.add_argument("--motion-profile", choices=MOTION_PROFILES, default="auto",
                        help="auto uses coordinated when both --with-base and --with-torso are set")
    parser.add_argument("--motion-config", type=Path, help="JSON settings for coordinated motion")
    add_ik_backend_argument(parser)
    parser.add_argument("--balance", action="store_true", help="enable support/wrench constraints in kinematic playback")
    parser.add_argument("--balance-config", type=Path, help="JSON settings for --balance")
    parser.add_argument("--hz", type=positive, default=50.0)
    parser.add_argument("--speed", type=positive, default=1.0, help="trajectory playback speed")
    parser.add_argument("--max-velocity", type=positive, default=0.7, help="arm joint speed limit (rad/s)")
    parser.add_argument("--lead-in", type=float, default=1.0, help="seconds to blend into first target")
    parser.add_argument("--loop", action="store_true")
    parser.add_argument("--headless", action="store_true", help="run as fast as possible without a window")
    parser.add_argument("--duration", type=positive, help="maximum simulated playback seconds")
    parser.add_argument("--stats", type=Path, help="write tracking and constraint metrics as JSON")
    parser.add_argument("--snapshot", type=Path, help="save final PNG (headless: set MUJOCO_GL=egl)")
    args = parser.parse_args(argv)
    if not math.isfinite(args.lead_in) or args.lead_in < 0:
        parser.error("--lead-in must be finite and nonnegative")
    if args.headless and args.loop and args.duration is None:
        parser.error("--headless --loop requires --duration")
    if args.trajectory and args.write_demo:
        parser.error("--trajectory and --write-demo are mutually exclusive")
    if args.balance_config and not args.balance:
        parser.error("--balance-config requires --balance")
    try:
        trajectory = Trajectory.load(args.trajectory) if args.trajectory else None
        if trajectory and trajectory.robot and trajectory.robot != args.robot:
            raise ValueError(f"trajectory is for {trajectory.robot}; select --robot {trajectory.robot}")
        initial = trajectory.initial_joints if trajectory else None
        if trajectory is None and args.demo in ("forward", "helix"):
            initial = {"astribot_arm_left_joint_1": -1.0, "astribot_arm_right_joint_1": 1.0}
        robot = MinkRobot(args.robot, initial, args.max_velocity,
                          with_base=args.with_base, max_base_velocity=args.max_base_velocity,
                          max_base_yaw_velocity=args.max_base_yaw_velocity,
                          with_torso=args.with_torso, max_torso_velocity=args.max_torso_velocity,
                          limit_policy=args.limit_policy, motion_profile=args.motion_profile,
                          motion_config=args.motion_config, balance=args.balance,
                          balance_config=args.balance_config, ik_backend=args.ik_backend)
        if trajectory is None:
            trajectory = make_demo(robot, args.robot, args.demo, args.forward_distance,
                                   args.forward_duration, args.helix_radius, args.helix_turns)
        if args.write_demo:
            args.write_demo.write_text(json.dumps(trajectory.as_dict(), indent=2) + "\n")
            print(f"Wrote {args.write_demo}")
            return 0
        from mink.exceptions import MinkError

        try:
            return play(robot, trajectory, args)
        except MinkError as exc:
            raise ValueError(f"IK failed: {exc}") from exc
    except (ValueError, OSError, ImportError, RuntimeError) as exc:
        print(f"Mink player: {exc}", file=sys.stderr)
        return 1


def play(robot, trajectory, args):
    dt = 1.0 / args.hz
    paths = [[], []]
    for t in np.linspace(0, trajectory.duration, 100):
        for path, pose in zip(paths, robot.to_world(trajectory.sample(t), trajectory.frame)):
            path.append(pose.position)
    controls = {"paused": False, "restart": False}
    control_lock = threading.Lock()

    def key_callback(key):
        with control_lock:
            if key == 32:
                controls["paused"] = not controls["paused"]
            elif key in (ord("R"), ord("r")):
                controls["restart"] = True

    if args.headless:
        context = nullcontext(None)
    else:
        if sys.platform.startswith("linux") and not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
            raise ValueError("no desktop display; use --headless or run from a graphical terminal")
        context = managed_viewer(robot, key_callback)
    elapsed = cycle_time = 0.0
    cycle_length = args.lead_in + trajectory.duration / args.speed
    initial_poses = robot.poses()
    targets = initial_poses
    count = 0
    position_max, position_squares, orientation_max = np.zeros(2), np.zeros(2), np.zeros(2)
    solve_ms_sum = velocity_max = 0.0
    base_axis_velocity_max = np.zeros(3)
    interrupted = False
    print(f"Model={args.robot}, mode=kinematic, base={'x/y/yaw' if robot.with_base else 'frozen'}, "
          f"IK={robot.ik_backend} @ {args.hz:g} Hz, duration={trajectory.duration:g}s", flush=True)
    print("Left=cyan, right=orange, actual tips=green. Space=pause/resume; R=restart; close window=exit.", flush=True)
    last_report = 0.0
    playback_started = time.monotonic()
    try:
        with context as viewer:
            if viewer is not None:
                with viewer.lock():
                    set_camera(viewer.cam, robot, paths)
            playback_started = time.monotonic()
            while viewer is None or viewer.is_running():
                started = time.monotonic()
                with control_lock:
                    restart, paused = controls["restart"], controls["paused"]
                    controls["restart"] = False
                if restart:
                    robot.reset()
                    cycle_time = 0.0
                    initial_poses = robot.poses()
                if not paused:
                    if cycle_time >= cycle_length and args.loop:
                        cycle_time = 0.0
                        initial_poses = robot.poses()
                    first = robot.to_world(trajectory.sample(0), trajectory.frame)
                    if cycle_time < args.lead_in:
                        u = cycle_time / args.lead_in
                        u = u * u * (3 - 2 * u)
                        targets = tuple(a.interpolate(b, u) for a, b in zip(initial_poses, first))
                    else:
                        targets = robot.to_world(trajectory.sample((cycle_time - args.lead_in) * args.speed), trajectory.frame)
                    pos, ori, ms, velocity = robot.step(targets, dt)
                    count += 1
                    position_max = np.maximum(position_max, pos)
                    position_squares += pos ** 2
                    orientation_max = np.maximum(orientation_max, ori)
                    solve_ms_sum += ms
                    velocity_max = max(velocity_max, velocity)
                    base_axis_velocity_max = np.maximum(base_axis_velocity_max, np.abs(robot.base_velocity_body[[0, 1, 5]]))
                    cycle_time += dt
                    elapsed += dt
                    if elapsed - last_report >= 1.0:
                        print(f"t={elapsed:.1f}s | position mm L/R={pos[0]*1000:.3f}/{pos[1]*1000:.3f} | IK {ms:.2f} ms", flush=True)
                        last_report = elapsed
                if viewer is not None:
                    with viewer.lock():
                        draw_targets(viewer.user_scn, robot, paths, targets)
                    viewer.sync()
                if args.duration is not None and elapsed >= args.duration - 1e-9:
                    break
                if args.headless and not args.loop and cycle_time > cycle_length + dt:
                    break
                if not args.headless:
                    time.sleep(max(0.0, dt - (time.monotonic() - started)))
    except KeyboardInterrupt:
        interrupted = True
    wall_elapsed = time.monotonic() - playback_started
    if args.snapshot:
        save_snapshot(args.snapshot, robot, paths, targets)
    if count:
        delta = np.empty(robot.model.nv)
        robot.mj.mj_differentiatePos(robot.model, delta, 1.0, robot.seed, robot.configuration.q)
        stats = {
            "mode": "kinematic", "robot": args.robot, "steps": count,
            "ik_backend": robot.ik_backend,
            "motion_profile": robot.motion_profile, "limit_policy": robot.limit_policy,
            "torso_enabled": robot.with_torso,
            "elapsed_sim_s": elapsed, "interrupted": interrupted,
            "wall_elapsed_s": wall_elapsed, "effective_hz": count / max(wall_elapsed, 1e-9),
            "max_position_error_m": position_max.tolist(),
            "rms_position_error_m": np.sqrt(position_squares / count).tolist(),
            "final_position_error_m": pos.tolist(),
            "max_orientation_error_rad": orientation_max.tolist(),
            "mean_ik_ms": solve_ms_sum / count,
            "max_arm_velocity_rad_s": velocity_max,
            "max_frozen_dof_change": float(np.max(np.abs(delta[robot.frozen]))),
            "base_enabled": robot.with_base,
            "base_displacement_world_m": (robot.configuration.q[robot.base_qadr:robot.base_qadr + 3] - robot.seed[robot.base_qadr:robot.base_qadr + 3]).tolist(),
            "base_rotation_change_rad": delta[robot.base_dadr + 3:robot.base_dadr + 6].tolist(),
            "max_base_xy_axis_velocity_m_s": base_axis_velocity_max[:2].tolist(),
            "max_base_yaw_velocity_rad_s": float(base_axis_velocity_max[2]),
        }
        if args.stats:
            args.stats.write_text(json.dumps(stats, indent=2) + "\n")
        print(json.dumps(stats, indent=2), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
