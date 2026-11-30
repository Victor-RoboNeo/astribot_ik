"""Feedback-driven teleoperation and collection over the official SDK."""
import argparse
from contextlib import nullcontext
from datetime import datetime, timezone
from dataclasses import replace
import importlib.metadata
import json
import os
from pathlib import Path
import shutil
import time
import uuid

import h5py
import numpy as np
from scipy.spatial.transform import Rotation

from . import ROOT
from .cli import positive
from .controllers.MINK import SOURCE_DIR as MINK_SOURCE_DIR
from .controllers.MINK.arm_reference import ARM_REFERENCE_LAG_MARGIN_RAD
from .controllers.MINK.arm_targets import ArmOrientationReference
from .controllers.MINK.arm_continuity import (ARM_COMMAND_ACCELERATION, ARM_COMMAND_JERK, ARM_TRACKING_RESPONSE_S,
                                               ARM_COMMAND_POSITION_MARGIN, ARM_LEAD_PLANNING_MARGIN, arm_control_timestep)
from .controllers.MINK.mink_player import (
    ARM_HOLD_POSITION_M, ARM_HOLD_ROTATION_DEG, MOTION_PROFILES, MinkRobot, pose_to_se3, resolve_motion_profile,
)
from .controllers.MINK.sdk_ik import FeedbackIK
from .sdk_viewer import SDKFeedbackViewer
from .sdk_backend import PARTS, DOFS, ARMS, SDKBackend
from .sdk_home import SDKArmHomeReturn, SDKHomeReturn
from .sdk_inputs import RelativeSource, XRSource, EVENT_A, EVENT_B
from .sdk_recording import XRSessionWriter
from .xrobotoolkit_bridge import XRChunkLogger, file_sha256, load_toolkit
from .diagnostics import DiagnosticBuffer


class EpisodeWriter:
    """state[t] is measured BEFORE action[t]; submission is not acknowledgement."""
    def __init__(self, output, metadata, logger):
        self.path = Path(output)
        self.path.mkdir(parents=True, exist_ok=False)
        self.metadata = metadata
        self.metadata.update(status="initializing", frames=0, schema="astribot-sdk-mink-v1")
        self.write_metadata()
        self.file = h5py.File(self.path / "episode.h5", "w")
        self.file.attrs["schema"] = self.metadata["schema"]
        self.file.attrs["transition"] = "state[t] precedes action[t]; next recorded state is state[t+1]"
        self.file.attrs["state_components"] = json.dumps(list(zip(PARTS, DOFS)))
        self.xr = XRChunkLogger(self.path / "xrobotoolkit", logger)
        self.count = 0

    def write_metadata(self):
        pending = self.path / ".metadata.pending"
        pending.write_text(json.dumps(self.metadata, indent=2, ensure_ascii=False, allow_nan=False))
        pending.replace(self.path / "metadata.json")

    def add(self, values):
        for key, value in values.items():
            array = np.asarray(value)
            if key not in self.file:
                self.file.create_dataset(key, shape=(0, *array.shape), maxshape=(None, *array.shape),
                                         dtype=array.dtype, chunks=True)
            ds = self.file[key]
            ds.resize(self.count + 1, axis=0)
            ds[self.count] = array
        self.xr.add({"frame_index": self.count, **values})
        self.count += 1
        if self.count % 50 == 0:
            self.file.flush()

    def close(self, status, error=None):
        try:
            self.xr.flush()
        except Exception as exc:
            status, error = "failed", f"XR flush failed: {exc}"
            raise
        finally:
            self.file.attrs["frames"] = self.count
            self.file.attrs["status"] = status
            self.file.close()
            self.metadata.update(status=status, frames=self.count, error=error,
                                 xr_chunks=self.xr.chunks)
            self.write_metadata()


def check_fk(robot, backend, sdk_chassis_from_model_chassis):
    """Catch wrong real model/tool offsets before any control lease is requested."""
    official = backend.bot.get_current_cartesian_pose(list(ARMS), frame="chassis")
    base = robot.configuration.get_transform_frame_to_world("chassis_base", "body")
    from .trajectory import Pose
    calibration = pose_to_se3(Pose.parse(sdk_chassis_from_model_chassis), robot.mink)
    errors = []
    for side, pose in zip(("left", "right"), official):
        fk = calibration @ base.inverse() @ robot.configuration.get_transform_frame_to_world(f"arm_{side}_tool", "site")
        p = np.linalg.norm(fk.translation() - np.asarray(pose[:3]))
        r = (Rotation.from_quat(fk.rotation().wxyz[[1, 2, 3, 0]]).inv()
             * Rotation.from_quat(pose[3:])).magnitude()
        errors.append([float(p), float(r)])
    if backend.mode == "real" and any(p > 0.02 or r > 0.1 for p, r in errors):
        raise ValueError(f"real SDK/MuJoCo EEF frames differ (m, rad): {errors}; align the actual T1 model/tool frames first")
    return errors



def prepare_tracking_sample(sample, actual, dt, orientation_reference, *, guarded, max_distance):
    """Keep requested poses for recording; govern only direct-arm orientation."""
    requested = sample.targets
    if orientation_reference is not None:
        if not sample.calibrated or sample.events & (EVENT_A | EVENT_B):
            orientation_reference.reset()
        enabled = sample.hand_enabled if sample.enabled else (False, False)
        effective = orientation_reference.update(requested, actual, dt, enabled)
        sample = replace(sample, targets=effective)
    if guarded:
        for target, current in zip(requested, actual):
            if np.linalg.norm(target.position - current.position) > max_distance:
                raise ValueError("EEF translation target too far from measured pose; slow the input or press B then A to re-zero")
            if orientation_reference is None:
                angle = (Rotation.from_quat(current.quaternion).inv()
                         * Rotation.from_quat(target.quaternion)).magnitude()
                if angle > .8:
                    raise ValueError("EEF target too far from measured pose; slow the input or press B then A to re-zero")
    return sample, requested


def collect(args):
    ik_backend = getattr(args, "ik_backend", "mink")
    use_policyik = ik_backend == "policyik"
    if getattr(args, "hz", None) is None:
        args.hz = 30 if use_policyik else 50
    if args.hz > 125:
        raise ValueError("this collector is limited to 125 Hz")
    state_dir = getattr(args, 'sim_state_dir', None) or ROOT / '.tmp'
    if args.backend != 'simulation' and getattr(args, 'sim_state_dir', None) is not None:
        raise ValueError('--sim-state-dir is only supported for simulation')
    if use_policyik:
        if args.backend != 'simulation':
            raise ValueError('PolicyIK requires the official T1 MuJoCo simulation')
        if args.hz != 30:
            raise ValueError('PolicyIK uses the trained 30 Hz command period; omit --hz or set --hz 30')
        if getattr(args, 'motion_profile', 'auto') != 'auto':
            raise ValueError('PolicyIK owns motion allocation; omit --motion-profile')
        args.with_base = args.with_torso = True
    if args.disable_base_lag_check and args.backend != "simulation":
        raise ValueError("--disable-base-lag-check is only supported for simulation")
    limit_policy = getattr(args, "limit_policy", "auto")
    if limit_policy == "auto":
        limit_policy = "urdf" if args.backend == "simulation" else "guarded"
    if limit_policy == "urdf" and args.backend != "simulation":
        raise ValueError("URDF-only limit policy is only supported for simulation")
    if use_policyik and limit_policy != 'urdf':
        raise ValueError('PolicyIK uses the validated URDF limit profile')
    motion_profile = 'policyik' if use_policyik else resolve_motion_profile(
        getattr(args, 'motion_profile', 'auto'), with_base=args.with_base,
        with_torso=args.with_torso, simulation=args.backend == 'simulation')
    coordinated = motion_profile == "coordinated"
    motion_config = getattr(args, "motion_config", None)
    controller_config = getattr(args, "controller_config", None)
    if motion_config is not None and controller_config is not None:
        raise ValueError("Use either --controller-config or --motion-config")
    if not use_policyik and controller_config is not None:
        motion_config = controller_config
    if motion_config is not None and not coordinated:
        raise ValueError("A MINK motion config requires coordinated torso and base motion in simulation")
    extra_motion_limits = limit_policy != "urdf"
    base_lag_check = extra_motion_limits and not args.disable_base_lag_check
    match_real_arms = getattr(args, 'match_real_arms', False)
    arm_xr_home = (args.source == 'xr' and motion_profile == 'direct' and (extra_motion_limits or match_real_arms)
                   and not args.with_base and not args.with_torso)
    if match_real_arms and (args.backend != 'simulation' or ik_backend != 'mink' or not arm_xr_home
                            or getattr(args, 'balance_config', None) is not None):
        raise ValueError('--match-real-arms requires simulated XR with direct dual-arm MINK and no balance config')
    # Use the hardware arms' SDK feedback path while staying on the simulation transport.
    balance_enabled = args.backend == 'simulation' and not match_real_arms
    if not balance_enabled and getattr(args, 'balance_config', None):
        raise ValueError('balance configuration is simulation only; real hardware needs equivalent attitude/contact telemetry')
    stabilize_arms = arm_xr_home and ik_backend == 'mink'
    continuous_whole_body = coordinated and ik_backend == 'mink'
    continuous_joints = stabilize_arms or continuous_whole_body
    orientation_reference = ArmOrientationReference(joint_constrained=True) if continuous_joints else None
    with_xr_home = args.source == 'xr' and (coordinated or arm_xr_home)
    b_action = ('stop then return both arms to SDK Home' if arm_xr_home else
                'brake then return to SDK Home' if with_xr_home else
                'brake and hold' if use_policyik else 'hold/reset')
    home_return = None
    last_command = None
    source = backend = writer = balance_reader = robot = ik = None
    fault_history = DiagnosticBuffer(args.hz)
    motion_history = DiagnosticBuffer(args.hz) if continuous_joints else None
    status, error = "failed", None
    logger, _, toolkit = load_toolkit()
    if args.backend == "real" and args.execute and args.source == "relative":
        # Explicit --execute is the operator's request; no automatic homing.
        print("Real trajectory execution requested; checking feedback/model before acquiring control.")
    prefix = "session" if args.source == "xr" else "episode"
    path = args.output or (ROOT / "datasets/xrobotoolkit" / f"sdk_{args.backend}" /
                           f"{prefix}_{datetime.now(timezone.utc):%Y%m%dT%H%M%S}_{uuid.uuid4().hex[:8]}")
    metadata = {"backend": args.backend, "source": args.source, "execute": args.execute,
                "robot": "t1", "control_hz": args.hz, "with_base": args.with_base,
                "with_torso": args.with_torso,
                "limit_policy": limit_policy,
                "motion_profile": motion_profile,
                "head_view_task": False,
                "balance_enabled": balance_enabled,
                "base_lag_check": base_lag_check,
                "xr_control": "A confirms zero; each grip >= 0.5 controls its own EEF; "
                              + ("released arm holds its last joint command; " if stabilize_arms else
                                 "released EEF target fixed in world; ") + f"B: {b_action}, then A required again",
                "ik": "mink/daqp" if ik_backend == "mink" else ik_backend,
                "ik_backend": ik_backend, "sdk_wbc": False, "toolkit": toolkit,
                "created_utc": datetime.now(timezone.utc).isoformat(),
                "control_acquired": False, "exit_hold_submitted": False,
                "state_semantics": "SDK current feedback, before action; APIs are sequential, not an atomic snapshot",
                "base_semantics": "SDK body-velocity accumulator; world state reconstructed by wheel odometry",
                "source_stamp_semantics": "per-part ROS position message matched to SDK current position",
                "images": "none (official simulator publishes no cameras)",
                "constraints": ("official URDF joint position/velocity limits; no added base/EEF/jump bounds; "
                                if not extra_motion_limits else
                                "model position limits; additional arm/torso/base velocity and motion bounds; ") +
                               "head/grippers and disabled DOFs frozen in IK; posture regularization; no collision constraints",
                "feedback_limit_handling": ("measured state unchanged; IK starting point and all commanded joint positions projected to URDF range"
                                            if not extra_motion_limits else "reject model range violation above 0.001 rad"),
                "args": {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()},
                "versions": {p: importlib.metadata.version(p) for p in ("astribot-sdk", "astribot-link", "mink", "mujoco", "numpy")},
                "ros_domain_id": os.getenv("ROS_DOMAIN_ID")}
    if stabilize_arms:
        metadata['arm_stability'] = {'position_deadband_m': ARM_HOLD_POSITION_M,
                                     'rotation_deadband_deg': ARM_HOLD_ROTATION_DEG,
                                     'reference': 'last accepted joint command, initialized from feedback; bounded lead',
                                      'hold': 'latched until motion exceeds deadband; active tracking settles before holding',
                                      'acceleration_rad_s2': ARM_COMMAND_ACCELERATION,
                                      'jerk_rad_s3': ARM_COMMAND_JERK,
                                      'tracking_response_s': ARM_TRACKING_RESPONSE_S,
                                      'command_position_margin_rad': ARM_COMMAND_POSITION_MARGIN,
                                      'lead_planning_margin_rad': ARM_LEAD_PLANNING_MARGIN,
                                      'target_reference': 'full requested SE3; bounded joint motion from the last accepted command',
                                       'orientation_max_lag_rad': None,
                                      'orientation_max_velocity_rad_s': None,
                                      'dynamic_bounds_priority': 'joint/feedback safety, acceleration, then jerk; relaxation recorded'}
    if continuous_whole_body:
        metadata['constraints'] += '; accepted joint reference, per-joint velocity/acceleration/jerk and feedback lead'
        metadata['joint_continuity'] = {
            'reference': 'last accepted arm and pitch joint positions; base/waist yaw from coherent physics',
            'acceleration_rad_s2': ARM_COMMAND_ACCELERATION,
            'jerk_rad_s3': ARM_COMMAND_JERK,
            'command_position_margin_rad': ARM_COMMAND_POSITION_MARGIN,
            'lead_planning_margin_rad': ARM_LEAD_PLANNING_MARGIN,
            'control_dt': 'elapsed cycle time; steps capped at max(nominal period, 0.04 s)',
            'inactive_hand': 'world anchor; hold joint positions when settled with a stationary body',
        }
    if use_policyik:
        metadata.update(constraints='PolicyIK reference and chassis speed/acceleration limits; '
                        'URDF joint position bounds; torso joints 3/4 fixed; head/grippers held',
                        feedback_limit_handling='measured state unchanged; PolicyIK bounds references, '
                                                'SDK clips transmitted joint positions to URDF ranges')
    try:
        writer = (XRSessionWriter(path, metadata, logger, EpisodeWriter) if args.source == "xr"
                  else EpisodeWriter(path, metadata, logger))
        if args.source == "relative":
            if args.left is None or args.right is None:
                raise ValueError("relative input requires --left and --right")
            source = RelativeSource(args.left, args.right, args.input_hz)
        else:
            source = XRSource(args.input_timeout, args.xr_rotation, args.scale)
        provenance = writer.path / "provenance"
        provenance.mkdir()
        for name in ("cli.py", "diagnostics.py", "sdk_collect.py", "sdk_backend.py", "sdk_home.py",
                     "sdk_inputs.py", "sdk_recording.py", "sdk_simulation.py", "sdk_viewer.py", "simulation_state.py",
                     "relative_trajectory.py", "trajectory.py", "viewer.py", "xrobotoolkit_bridge.py"):
            shutil.copy2(Path(__file__).with_name(name), provenance / name)
        for code_path in sorted(MINK_SOURCE_DIR.glob("*.py")):
            if code_path.name != "__init__.py":
                shutil.copy2(code_path, provenance / code_path.name)
        robot = MinkRobot("t1", max_velocity=args.max_arm_velocity, with_base=args.with_base,
                          max_base_velocity=args.max_base_velocity,
                          max_base_yaw_velocity=args.max_base_yaw_velocity,
                          with_torso=args.with_torso, max_torso_velocity=args.max_torso_velocity,
                          limit_policy=limit_policy, motion_profile='direct' if use_policyik else motion_profile,
                          motion_config=motion_config,
                          balance=balance_enabled, balance_config=getattr(args, 'balance_config', None),
                          ik_backend='mink' if use_policyik else ik_backend,
                          load_sdk_home=arm_xr_home,
                          max_wrist_velocity=getattr(args, 'max_wrist_velocity', None),
                          arm_velocity_profile=getattr(args, 'arm_velocity_profile', 'configured'),
                          arm_dynamics_profile=getattr(args, 'arm_dynamics_profile', 'bounded'),
                          continuous_whole_body=continuous_whole_body)
        metadata['arm_velocity_profile'] = robot.arm_velocity_profile
        arm_velocity_source = robot.arm_velocity_provenance
        metadata['arm_velocity_provenance'] = (
            {key: arm_velocity_source[key] for key in ('source', 'sha256')}
            if arm_velocity_source is not None else None)
        metadata['arm_dynamics_profile'] = robot.arm_dynamics_profile
        if stabilize_arms:
            dynamic_enforced = bool(robot.arm_continuity.enforced)
            metadata['arm_stability'].update(
                dynamics_profile=robot.arm_dynamics_profile,
                hard_acceleration_jerk_enforced=dynamic_enforced,
                acceleration_rad_s2=ARM_COMMAND_ACCELERATION if dynamic_enforced else None,
                jerk_rad_s3=ARM_COMMAND_JERK if dynamic_enforced else None,
                lead_planning_margin_rad=ARM_LEAD_PLANNING_MARGIN if dynamic_enforced else None,
                temporal_smoothing=('hard acceleration/jerk box' if dynamic_enforced else
                                    'previous accepted velocity in main QP and strict-convex nullspace motion refinement; exact wrist priority; position/velocity/feedback bounds'),
                dynamic_bounds_priority=('joint/feedback safety, acceleration, then jerk; relaxation recorded'
                                         if dynamic_enforced else
                                         'position/velocity/feedback bounds; soft velocity continuity'),
                hardware_acceleration_jerk_limits='not exposed by the installed SDK')
            metadata['arm_stability']['tracking_lead_rad'] = robot.arm_reference_limit.max_lead_rad.tolist()
            metadata['arm_stability']['joint_velocity_limits_rad_s'] = [
                robot.joint_velocity_limits[n] for n in robot.joint_names]
            metadata['arm_stability']['control_dt'] = 'elapsed cycle time; steps capped at max(nominal period, 0.04 s)'
        if continuous_whole_body:
            metadata['joint_continuity'].update(
                joint_names=robot.reference_joint_names,
                joint_velocity_limits_rad_s=[robot.joint_velocity_limits[n] for n in robot.reference_joint_names],
                tracking_lead_rad=(robot.arm_reference_limit.max_lead_rad.tolist()
                                   if robot.arm_reference_limit.enforced else None),
                tracking_lead_enforced=robot.arm_reference_limit.enforced,
                hard_acceleration_jerk_enforced=robot.arm_continuity.enforced,
                acceleration_rad_s2=(ARM_COMMAND_ACCELERATION if robot.arm_continuity.enforced else None),
                jerk_rad_s3=(ARM_COMMAND_JERK if robot.arm_continuity.enforced else None),
                lead_planning_margin_rad=(ARM_LEAD_PLANNING_MARGIN if robot.arm_continuity.enforced else None),
                temporal_smoothing=('hard acceleration/jerk box' if robot.arm_continuity.enforced else
                                    'soft previous-velocity objective; model position/velocity box'))
        if use_policyik:
            from .controllers.PolicyIK.controller import PACKAGE as POLICYIK_SOURCE_DIR
            from .controllers.PolicyIK.sdk_ik import SDKPolicyIK
            ik = SDKPolicyIK(robot, state_dir, config_path=controller_config)
            metadata['policyik'] = ik.model.release
            metadata['policyik_config'] = {
                'source': str(ik.model.config.source),
                'checkpoint_dir': str(ik.model.bundle.directory),
                'replan_interval_s': ik.model.config.replan_interval_s,
            }
            metadata['policyik_tiers'] = {'-1': 'hold or unallocated', '0': 'arms',
                                         '1': 'waist and arms', '2': 'base, waist and arms'}
            policy_sources = provenance / 'PolicyIK'
            policy_sources.mkdir()
            for source_path in sorted(POLICYIK_SOURCE_DIR.glob('*.py')):
                shutil.copy2(source_path, policy_sources / source_path.name)
            ik.model.bundle.copy_metadata(policy_sources)
            shutil.copy2(ik.model.config.source, policy_sources / 'teleop_config.json')
        else:
            ik = FeedbackIK(robot)
        if robot.balance is not None:
            from .simulation_state import SimulationStateReader
            balance_reader = SimulationStateReader(state_dir / 'sdk_simulation_state.json',
                                                    robot.model, robot.balance.cfg['state_timeout_s'])
            metadata['balance'] = robot.balance.provenance
            metadata['constraints'] += '; HARD inset-support CoM, centroidal ZMP/normal-force/friction inequalities; nonlinear command validation'
            metadata['base_semantics'] = 'simulation physics world pose; balanced velocity mapped to measured SDK accumulator + body velocity / verified chassis P gain; no target accumulation'
            metadata['model_state_semantics'] = 'coherent simulator physics snapshot, including free-base attitude and wheel contacts; SDK feedback recorded separately'
            shutil.copy2(robot.balance.provenance['config_source'], provenance/'balance_config.json')
        if robot.motion_policy is not None:
            metadata['motion_allocation'] = robot.motion_policy.provenance
            shutil.copy2(robot.motion_policy.provenance['config_source'], provenance / 'motion_config.json')
            metadata['coordinated_columns'] = list(robot.motion_policy.diagnostic_columns)
            metadata['constraints'] += '; coordinated Mink motion allocation and hard chassis acceleration/jerk; torso yaw frozen at measured pose; no head task'
        metadata["native_limits"] = robot.limit_provenance
        if robot.limit_provenance:
            shutil.copy2(robot.limit_provenance["source"], provenance / "limits.urdf")
        metadata["model_path"] = robot.model_path
        metadata["model_xml_sha256"] = file_sha256(robot.model_path)
        from .collector import save_model_snapshot
        metadata["model_mjb_sha256"], metadata["model_storage"] = save_model_snapshot(robot, writer.path)
        # Track included model XML as well as the top-level scene.
        metadata["model_files"] = {}
        for root in (ROOT / "astribot_descriptions", ROOT / "astribot_scenes"):
            if root.exists():
                for f in root.rglob("*.xml"):
                    metadata["model_files"][str(f.relative_to(ROOT))] = file_sha256(f)
        backend = SDKBackend(args.backend, args.hz, args.with_base, args.state_timeout, args.ip,
                             with_torso=args.with_torso, limit_policy=limit_policy,
                             native_joint_limits=robot.native_joint_limits)
        if with_xr_home:
            if robot.sdk_home is None:
                raise RuntimeError('The Astribot SDK Home profile is required for XR control')
            home_joints, home_profile = robot.sdk_home
            if arm_xr_home:
                if tuple(backend.names) != ARMS:
                    raise RuntimeError('Dual-arm Home requires exactly the two arm command groups')
                home_return = SDKArmHomeReturn(robot, home_joints, backend.lower, backend.upper,
                                               backend.velocity_limits)
            else:
                home_return = SDKHomeReturn(robot, home_joints)
            metadata['xr_home_return'] = {**home_profile, 'action/home_phase': list(SDKHomeReturn.PHASES)}
        profile_file = state_dir / 'sdk_simulation_profile.json'
        if args.backend == 'simulation' and profile_file.exists():
            profile = json.loads(profile_file.read_text())
            if str(profile.get('ros_domain_id')) == os.getenv('ROS_DOMAIN_ID'):
                try:
                    os.kill(int(profile['pid']), 0)
                except (ProcessLookupError, PermissionError):
                    pass
                else:
                    metadata['simulator_launch_profile'] = profile
        def whole_body_reference(measured, accepted):
            count = len(robot.reference_qids)
            if accepted is not None:
                return accepted[:count].copy()
            initial = np.split(measured[robot.reference_qids], [7, 14])
            return np.concatenate(backend.bound_position(initial))

        feedback = backend.read()
        ik.update(feedback, initialize=True,
                  simulation_state=balance_reader.read() if balance_reader else None)
        if robot.balance is not None:
            metadata['balance']['chassis_position_gain'] = ik.base_position_gain
        metadata["sdk_fk_errors_m_rad"] = check_fk(robot, backend, args.sdk_chassis_transform)
        metadata["sdk_chassis_from_model_chassis"] = args.sdk_chassis_transform
        source.bind(robot)
        if isinstance(source, RelativeSource):
            (writer.path / "relative_inputs.json").write_text(json.dumps(source.trajectory.as_dict()))
        metadata["command_names"] = backend.names
        metadata["status"] = "ready"
        writer.write_metadata()
        viewer_context = SDKFeedbackViewer(writer.path / 'model.mjb', robot.data.qpos, writer.path,
            balance_config=provenance/'balance_config.json' if robot.balance is not None else None) if args.viewer else nullcontext(None)
        with viewer_context as viewer:
            if isinstance(source, XRSource):
                print(f"Waiting up to {args.xr_startup_timeout:g}s for XR input; release A/B/X/Y. No control lease held.", flush=True)
                def poll_startup():
                    if viewer and not viewer.is_running():
                        raise KeyboardInterrupt("viewer closed while waiting for XR input")
                    if viewer and balance_reader:
                        # Keep the rendering truthful while no controller stream
                        # exists; do not acquire control during startup waiting.
                        viewer.update(balance_reader.read()['qpos'])
                source.wait_ready(robot.poses(), args.xr_startup_timeout, poll=poll_startup)
                # The robot may have moved while the operator connected the headset.
                feedback = backend.read()
                ik.update(feedback, simulation_state=balance_reader.read() if balance_reader else None)
                metadata["sdk_fk_errors_m_rad"] = check_fk(robot, backend, args.sdk_chassis_transform)
            else:
                source.sample(0, robot.poses())  # input must be valid before a lease
            if args.execute:
                backend.acquire()
                metadata["control_acquired"] = True
                writer.write_metadata()
            print(f"Collecting {args.backend}; commands={'ON' if args.execute else 'OFF (preview)'}; output={writer.path}", flush=True)
            if args.source == "xr":
                release = "hold last joint command" if stabilize_arms else "hold world-frame EEF target"
                print(f"A: confirm zero; each grip: follow its own EEF, release: {release}; "
                      f"B: {b_action} (A required again); Y: record/save; X: discard. "
                      "Ctrl-C / viewer Q exits.", flush=True)
            print(f"Torso IK={'ON' if args.with_torso else 'OFF'}; base lag check={'ON' if base_lag_check else 'OFF (simulation)'}", flush=True)
            print(f"Limit policy={limit_policy}; extra motion limits={'ON' if extra_motion_limits else 'OFF'}", flush=True)
            print(f"Motion profile={motion_profile}; IK backend={ik_backend}; head/view task=OFF", flush=True)
            if stabilize_arms:
                print(f"Arm dynamics={robot.arm_dynamics_profile}; hard software acceleration/jerk={'ON' if robot.arm_continuity.enforced else 'OFF'}; previous accepted solution reference=ON", flush=True)
            if robot.motion_policy is not None:
                reference = robot.motion_policy.provenance['home_posture']['name']
                print(f'IK secondary posture preference: {reference}; preserves EEF twists and chassis motion.', flush=True)
            if robot.balance is not None:
                print('Balance=HARD CoM/support + centroidal wrench; nonlinear verification ON; physics feedback ON', flush=True)
            if use_policyik:
                print(f"PolicyIK update {ik.model.release['step']}; 30 Hz, dual wrist goals; torso 3/4 fixed.", flush=True)
            elif robot.limit_provenance:
                print(f"Native position/velocity limits: {robot.limit_provenance['source']}; planar base has no added speed cap.", flush=True)
            if robot.chassis_ramp is not None:
                print(f"Model-derived chassis acceleration: {robot.chassis_ramp.acceleration.round(4)}; "
                      f"jerk: {robot.chassis_ramp.jerk.round(4)} (SDK x/y/yaw)", flush=True)
            start = time.monotonic()
            dt = 1 / args.hz
            duration = min(source.duration, args.duration if args.duration else float("inf"))
            end_time = duration + (args.settle_time if args.source == "relative" else 0)
            deadline = start
            last_command_time = start
            index = 0
            last_status = -1.0
            hold_position = None
            hold_q = None
            while True:
                if isinstance(writer, XRSessionWriter):
                    writer.check()
                cycle = time.monotonic()
                elapsed = cycle - start
                if viewer and not viewer.is_running():
                    raise KeyboardInterrupt("viewer stopped collection")
                if elapsed > end_time + dt:
                    break
                if cycle - deadline > args.state_timeout or (index and cycle - previous_cycle > args.state_timeout):
                    raise TimeoutError("control loop missed its deadline")
                sample_dt = cycle - previous_cycle if index else dt
                previous_cycle = cycle
                control_dt = arm_control_timestep(dt, sample_dt) if continuous_joints else dt
                tracking_reference = None
                feedback = backend.read()
                simulation_state = balance_reader.read() if balance_reader else None
                measured_q = ik.update(feedback, simulation_state=simulation_state).copy()
                actual = robot.poses()
                if home_return is not None:
                    source.allow_arm = not home_return.in_progress
                sample = source.sample(min(elapsed, duration), actual)
                sample, requested_targets = prepare_tracking_sample(
                    sample, actual, control_dt, orientation_reference,
                    guarded=extra_motion_limits, max_distance=args.max_target_distance)
                if stabilize_arms and (not sample.enabled or sample.events & (EVENT_A | EVENT_B)):
                    robot.reset_arm_tracking()
                if sample.events & EVENT_A:
                    if use_policyik:
                        ik.reset_tracking()
                    ik.base_command = feedback.position[0].copy()
                    if home_return is not None:
                        home_return.clear()
                        hold_position = hold_q = None
                home_requested = False
                if home_return is not None and sample.events & EVENT_B:
                    anchor = (last_command if last_command is not None else measured_q[robot.qids]) if arm_xr_home else measured_q
                    if continuous_whole_body and last_command is not None:
                        anchor = measured_q.copy()
                        anchor[robot.reference_qids] = last_command[:len(robot.reference_qids)]
                    home_requested = home_return.request(anchor)
                previous_home_phase = home_return.phase if home_return is not None else 'idle'
                if robot.motion_policy is not None and (not sample.calibrated or sample.events & (EVENT_A | EVENT_B)):
                    robot.motion_policy.cancel_elastic()
                recenter = bool(not sample.enabled and robot.motion_policy is not None
                                and robot.motion_policy.can_settle(sample.calibrated))
                if not (arm_xr_home or continuous_whole_body) and (not sample.enabled or sample.events & EVENT_A):
                    last_command = None
                joint_options = {}
                if continuous_whole_body:
                    tracking_reference = whole_body_reference(measured_q, last_command)
                    joint_options['joint_reference'] = tracking_reference
                if sample.enabled or recenter:
                    hold_position = None
                    hold_q = None
                    tracking_options = {'sample_dt': sample_dt, **joint_options}
                    if stabilize_arms:
                        tracking_reference = (last_command if last_command is not None else
                            np.concatenate(backend.bound_position(np.split(measured_q[robot.qids], 2)))).copy()
                        tracking_options['arm_reference'] = tracking_reference
                    pos, vel, diagnostic = ik.solve(sample.targets, feedback, control_dt, sample.hand_enabled,
                                                     **tracking_options)
                else:
                    if robot.motion_policy is not None:
                        robot.motion_policy.sync_targets(sample.targets)
                    if hold_position is None or (home_return is None and sample.events & EVENT_B):
                        hold_q = measured_q.copy()
                        if arm_xr_home and last_command is not None:
                            hold_position = np.split(last_command, 2)
                            hold_q[robot.qids] = last_command
                        else:
                            hold_position = [feedback.position[PARTS.index(n)].copy() for n in backend.names]
                            if continuous_whole_body:
                                hold_q[robot.reference_qids] = tracking_reference
                    target_q, home_pos, home_vel = hold_q, None, None
                    if previous_home_phase != 'idle':
                        if arm_xr_home:
                            indices = [PARTS.index(n) for n in backend.names]
                            measured_arms = np.concatenate([feedback.position[i] for i in indices])
                            velocity_arms = np.concatenate([feedback.velocity[i] for i in indices])
                            home_pos, home_vel = home_return.arm_target(measured_arms, velocity_arms, control_dt)
                            target_q = measured_q.copy()
                            target_q[robot.qids] = home_pos
                        else:
                            command_q = None
                            if continuous_whole_body:
                                command_q = measured_q.copy()
                                command_q[robot.reference_qids] = tracking_reference
                            target_q = home_return.target(measured_q, robot.data.qvel, control_dt,
                                                          robot.chassis_ramp.stopped(), command_q=command_q)
                    if robot.balance is not None:
                        pos, vel, diagnostic = ik.solve(actual, feedback, control_dt, (False, False),
                                                        brake=True, hold_q=target_q, **joint_options)
                    else:
                        if home_pos is not None:
                            pos, vel = np.split(home_pos, 2), np.split(home_vel, 2)
                        else:
                            pos = [p.copy() for p in hold_position]
                            vel = [np.zeros_like(p) for p in pos]
                        diagnostic = (np.zeros(2), np.zeros(2), 0.0, 0.0)
                    ik.base_command = feedback.position[0].copy()
                # B ends tracking. Once Home stops, leave the arms disarmed and
                # end the command stream. A alone only sets the new zero. The
                # next enabled Grip starts tracking from fresh feedback.
                output_active = (not arm_xr_home or home_return.in_progress or sample.enabled
                                 or (sample.calibrated and last_command is not None))
                pos = backend.bound_position(pos)
                flat_pos = np.concatenate(pos)
                if output_active and extra_motion_limits:
                    limits = np.r_[[robot.joint_velocity_limits[n] for n in robot.joint_names],
                                   np.full(4, args.max_torso_velocity) if args.with_torso else [],
                                   [args.max_base_velocity, args.max_base_velocity, args.max_base_yaw_velocity] if args.with_base else []]
                    current = np.concatenate([feedback.position[PARTS.index(n)] for n in backend.names])
                    joint_dofs = 14 + (4 if args.with_torso else 0)
                    if sample.enabled:
                        lag = np.abs(flat_pos[:joint_dofs] - current[:joint_dofs])
                        if stabilize_arms:
                            exceeded = lag > robot.arm_reference_limit.max_lead_rad + ARM_REFERENCE_LAG_MARGIN_RAD
                            if np.any(exceeded):
                                sides = ", ".join(side for side, bad in zip(
                                    ("left", "right"), exceeded.reshape(2, 7).any(axis=1)) if bad)
                                raise ValueError(f"{sides} arm feedback exceeded the joint tracking bound")
                        elif continuous_whole_body:
                            lead = np.abs(flat_pos[:len(robot.reference_qids)] - measured_q[robot.reference_qids])
                            if np.any(lead > robot.arm_reference_limit.max_lead_rad + ARM_REFERENCE_LAG_MARGIN_RAD):
                                raise ValueError("whole-body joint feedback exceeded the tracking bound")
                        elif np.any(lag > limits[:joint_dofs] * dt + 0.002):
                            raise ValueError("IK command exceeds per-step bounds")
                    if args.with_base and base_lag_check and np.any(np.abs(flat_pos[joint_dofs:] - current[joint_dofs:]) > [0.05, 0.05, 0.15]):
                        raise ValueError("chassis command tracking lag exceeds 5 cm / 0.15 rad")
                    if last_command is not None and np.any(np.abs(flat_pos-last_command) >
                                                          2 * limits * max(dt, cycle-last_command_time) + 0.01):
                        raise ValueError("command discontinuity")
                submitted_at = 0
                if output_active and args.execute:
                    if (time.monotonic_ns() - feedback.read_start_ns) / 1e9 > args.state_timeout:
                        raise TimeoutError("IK command was computed from feedback that is now stale")
                    backend.send(pos, vel, control_dt)
                    submitted_at = time.monotonic_ns()
                if output_active:
                    last_command, last_command_time = flat_pos.copy(), cycle
                else:
                    last_command = None
                    hold_position = hold_q = None
                values = {"time/elapsed_s": elapsed, "time/wall_ns": np.int64(time.time_ns()),
                          "time/cycle_dt_s": sample_dt, "time/control_dt_s": control_dt,
                          "time/read_start_ns": np.int64(feedback.read_start_ns),
                          "time/read_end_ns": np.int64(feedback.read_end_ns),
                          "time/source_stamp_ns": feedback.source_stamp_ns,
                          "time/received_monotonic_s": feedback.received_monotonic,
                          "time/submitted_ns": np.int64(submitted_at),
                          "state/sdk_position": np.concatenate(feedback.position),
                          "state/sdk_velocity": np.concatenate(feedback.velocity),
                          "state/sdk_torque": np.concatenate(feedback.torque),
                          "state/model_qpos": measured_q,
                          "state/base_odometry": ik.odometry.pose.copy(),
                          "state/eef_pose": np.array([p.as_list() for p in actual]),
                          "action/sdk_position": flat_pos,
                          "action/sdk_velocity": np.concatenate(vel),
                          "action/submitted": bool(submitted_at),
                          "target/eef_pose": np.array([p.as_list() for p in sample.targets]),
                          "input/raw_pose": sample.raw, "input/enabled": sample.enabled,
                          "input/hand_enabled": np.array(sample.hand_enabled),
                          "input/calibrated": sample.calibrated,
                          "action/elastic_recenter": recenter,
                          "input/stamp_ns": np.int64(sample.source_stamp_ns),
                          "input/grips": np.array(sample.grips), "input/triggers": np.array(sample.triggers),
                          "input/buttons_abxy": np.array(sample.buttons),
                          "input/events": np.uint8(sample.events),
                          "input/calibration_id": np.int64(sample.calibration_id),
                          "tracking/position_error_m": np.array([np.linalg.norm(a.position-b.position) for a,b in zip(actual,sample.targets)]),
                          "ik/position_error_m": diagnostic[0], "ik/rotation_error_rad": diagnostic[1],
                          "ik/solve_ms": diagnostic[2]}
                if continuous_joints:
                    values['action/arm_held'] = np.array(robot.held_arms if sample.enabled else (False, False))
                    values['action/arm_reference'] = (tracking_reference[:14].copy() if tracking_reference is not None
                                                       else flat_pos[:14].copy())
                    values['target/requested_eef_pose'] = np.array([p.as_list() for p in requested_targets])
                    values['target/orientation_limited'] = np.array(orientation_reference.limited)
                    values['target/orientation_recovering'] = np.array(orientation_reference.recovering)
                    values['tracking/requested_rotation_error_rad'] = orientation_reference.requested_rotation_lag.copy()
                    values['tracking/reference_rotation_error_rad'] = orientation_reference.rotation_lag.copy()
                    values['ik/arm_jerk_relaxed'] = robot.arm_continuity.jerk_relaxed[:14].copy()
                    values['ik/arm_acceleration_relaxed'] = robot.arm_continuity.acceleration_relaxed[:14].copy()
                if continuous_whole_body:
                    values['action/joint_reference'] = tracking_reference.copy()
                    values['ik/joint_jerk_relaxed'] = robot.arm_continuity.jerk_relaxed.copy()
                    values['ik/joint_acceleration_relaxed'] = robot.arm_continuity.acceleration_relaxed.copy()
                if use_policyik:
                    values.update(ik.diagnostics())
                if robot.motion_policy is not None:
                    values['ik/coordinated'] = robot.motion_policy.diagnostics.copy()
                if robot.balance is not None:
                    for key, value in robot.balance.diagnostics.items():
                        values['balance/'+key] = np.asarray(value)
                    values['state/model_qvel'] = simulation_state['qvel']
                    values['balance/physics_state_age_s'] = simulation_state['age_s']
                    values['balance/physics_sequence'] = np.int64(simulation_state['sequence'])
                    values['balance/max_support_gap_m'] = np.max(simulation_state['support_gap_m'])
                    values['balance/wheel_min_gap_m'] = np.array([
                        simulation_state['wheel_min_gap_m'][name]
                        for name in sorted(simulation_state['wheel_min_gap_m'])])
                    values['balance/support_wheel_count'] = len(simulation_state['support_wheels'])
                home_phase = home_return.phase if home_return is not None else 'idle'
                if home_return is not None:
                    values['action/home_phase'] = np.uint8(SDKHomeReturn.PHASES.index(home_phase))
                writer.add(values)
                fault_history.add(values, simulation_state)
                if motion_history is not None and sample.enabled:
                    motion_history.add(values, simulation_state)
                if sample.events & EVENT_B:
                    if home_return is not None and not home_requested:
                        print(f'SDK HOME: repeated B ignored ({home_phase}).', flush=True)
                    else:
                        print(f"CONTROL RESET: {b_action}; press A again once stopped.", flush=True)
                elif sample.events & EVENT_A:
                    print(f"CONTROL ZERO #{sample.calibration_id}: confirmed; hold each grip to control its EEF.", flush=True)
                if home_phase != previous_home_phase:
                    if home_phase == 'returning':
                        message = ('arms stopped; returning both arms.' if arm_xr_home else
                                   'chassis brake complete; returning arms and torso.')
                        print(f'SDK HOME: {message}', flush=True)
                    elif home_phase == 'home':
                        stopped = 'arm commands stopped; ' if arm_xr_home else ''
                        print(f'SDK HOME: reached; {stopped}press A to confirm a new zero.', flush=True)
                    elif home_phase == 'incomplete':
                        stopped = 'arm commands stopped' if arm_xr_home else 'holding measured pose'
                        print(f'SDK HOME: not reached; {stopped}. B retries; A confirms a new zero here.', flush=True)
                if args.source == "xr" and (index == 0 or elapsed - last_status >= 1):
                    idle_state = 'HOLD' if output_active else 'READY' if sample.calibrated else 'LOCKED'
                    display_state = (f'HOME_{home_phase.upper()}' if home_phase != 'idle' else
                                     'FOLLOW' if sample.enabled else 'SETTLE' if recenter else idle_state)
                    print(f"XR {display_state} "
                          f"recording={'ON' if writer.recording else 'OFF'} "
                          f"calibrated={sample.calibrated} hands_LR={sample.hand_enabled} "
                          f"grip={np.round(sample.grips, 2)} trigger={np.round(sample.triggers, 2)} "
                          f"base={np.round(ik.odometry.pose, 3)} "
                          f"eef_error_m={np.round(values['tracking/position_error_m'], 3)} frames={index+1} "
                          + (f"balance_margin_m={robot.balance.diagnostics['measured_margin_m']:.3f} "
                             f"zmp_margin_m={robot.balance.diagnostics['predicted_zmp_margin_m']:.3f}"
                             if robot.balance is not None else '')
                          + (f" mode={int(robot.motion_policy.diagnostics[0])}"
                             if continuous_whole_body else ''), flush=True)
                    last_status = elapsed
                if viewer:
                    # Show measured state. The integrated IK state is only a command.
                    viewer.update(measured_q)
                index += 1
                deadline += dt
                # Never run a burst of catch-up commands after a slow tick.
                now = time.monotonic()
                if deadline < now:
                    deadline = now
                time.sleep(max(0, deadline - time.monotonic()))
            status = "complete"
    except KeyboardInterrupt as exc:
        status, error = "aborted", str(exc) or "Ctrl-C"
        if writer:
            try:
                metadata['fault_trace_frames'] = fault_history.save(writer.path, error,
                    balance_reader.last_snapshot if balance_reader else None)
            except Exception as diagnostic_error:
                metadata['fault_trace_error'] = str(diagnostic_error)
    except BaseException as exc:
        error = f"{type(exc).__name__}: {exc}"
        if writer:
            try:
                metadata['fault_trace_frames'] = fault_history.save(writer.path, error,
                    balance_reader.last_snapshot if balance_reader else None)
            except Exception as diagnostic_error:
                metadata['fault_trace_error'] = str(diagnostic_error)
        if writer and robot is not None and robot.balance is not None and hasattr(robot.balance, 'failure'):
            (writer.path/'balance_failure.json').write_text(json.dumps(robot.balance.failure,indent=2))
        raise
    finally:
        cleanup = []
        if backend:
            try:
                if robot is not None and robot.balance is not None:
                    # Never bypass balance validation with an abrupt zero-speed
                    # hold. If feedback is invalid, leave the last verified
                    # target and release the lease; report the failure.
                    metadata['exit_balance_brake_submitted'] = False
                    if backend.acquired and (not arm_xr_home or last_command is not None):
                        ramp = robot.chassis_ramp
                        timeout = (ik.stop_timeout if use_policyik else
                                   max(.8, ramp.stop_timeout(1/args.hz)) if ramp else .8)
                        deadline = time.monotonic()+timeout
                        exit_hold_q = None
                        while time.monotonic() < deadline:
                            feedback = backend.read()
                            q = ik.update(feedback, simulation_state=balance_reader.read())
                            exit_options = {}
                            if continuous_whole_body:
                                exit_reference = whole_body_reference(q, last_command)
                                exit_options['joint_reference'] = exit_reference
                                if exit_hold_q is None:
                                    exit_hold_q = q.copy()
                                    exit_hold_q[robot.reference_qids] = exit_reference
                            if use_policyik and exit_hold_q is None:
                                exit_hold_q = q.copy()
                            pos, vel, _ = ik.solve(robot.poses(), feedback, 1/args.hz,
                                                  (False, False), brake=True, hold_q=exit_hold_q, **exit_options)
                            pos = backend.bound_position(pos)
                            backend.send(pos, vel, 1/args.hz)
                            if continuous_whole_body:
                                last_command = np.concatenate(pos)
                            metadata['exit_balance_brake_submitted'] = True
                            if np.max(np.abs(np.concatenate(vel))) < 1e-4 and (not ramp or ramp.stopped()):
                                break
                            time.sleep(1/args.hz)
                elif arm_xr_home:
                    # Do not turn tracking error into a fresh target on exit.
                    if backend.acquired and last_command is not None and status != 'failed':
                        pos = np.split(last_command, 2)
                        backend.send(pos, [np.zeros_like(p) for p in pos], 1/args.hz)
                        metadata['exit_hold_submitted'] = True
                else:
                    metadata["exit_hold_submitted"] = backend.hold()
            except Exception as exc:
                cleanup.append(f"hold: {exc}")
            try:
                backend.close()
            except Exception as exc:
                cleanup.append(f"SDK shutdown: {exc}")
        if source:
            try:
                source.close()
            except Exception as exc:
                cleanup.append(f"input close: {exc}")
        if writer:
            if motion_history is not None and motion_history.frames:
                try:
                    motion_path = writer.path / 'motion_diagnostics'
                    motion_path.mkdir(exist_ok=True)
                    metadata['motion_trace_frames'] = motion_history.save(motion_path, error or status)
                except Exception as diagnostic_error:
                    metadata['motion_trace_error'] = str(diagnostic_error)
            metadata["cleanup_errors"] = cleanup
            if cleanup and status == "complete":
                status, error = "failed", "; ".join(cleanup)
            writer.close(status, error)
            print(f"{'Session' if args.source == 'xr' else 'Episode'} {status}: {writer.path}", flush=True)
    if status == "failed":
        raise RuntimeError(error or "episode failed")
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("simulation", "real"), required=True)
    parser.add_argument("--source", choices=("relative", "xr"), default="relative")
    parser.add_argument("--left", type=Path)
    parser.add_argument("--right", type=Path)
    parser.add_argument("--input-hz", type=positive, default=50)
    parser.add_argument("--hz", type=positive, help="command rate (default: Mink 50 Hz, PolicyIK 30 Hz)")
    parser.add_argument("--duration", type=positive)
    parser.add_argument("--settle-time", type=positive, default=1.0,
                        help="hold the final relative target while recording feedback, in seconds")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--ip")
    parser.add_argument("--execute", action="store_true", help="acquire control and send SDK commands; default is preview")
    parser.add_argument("--with-base", action="store_true")
    parser.add_argument("--with-torso", action="store_true", help="include torso in IK/SDK commands; coordinated freezes torso yaw")
    parser.add_argument("--limit-policy", choices=("auto", "urdf", "guarded"), default="auto",
                        help="auto: native URDF bounds in simulation and guarded on real; coordinated MINK uses native joint and wheel speed boundaries")
    parser.add_argument("--motion-profile", choices=MOTION_PROFILES, default="auto",
                        help="auto uses coordinated with --with-base --with-torso in simulation only")
    parser.add_argument("--motion-config", type=Path, help="JSON settings for coordinated MINK motion")
    parser.add_argument("--controller-config", type=Path,
                        help="JSON settings for the selected controller (coordinated MINK or PolicyIK)")
    parser.add_argument("--ik-backend", default="mink", metavar="mink|policyik|MODULE:FACTORY",
                        help="Mink/DAQP, PolicyIK whole-body T1 simulation, or a custom Mink candidate solver")
    parser.add_argument("--sim-state-dir", type=Path,
                        help="read simulation feedback from the directory used by run_sdk_simulation.sh --state-dir")
    parser.add_argument("--balance-config", type=Path,
                        help="hard balance settings for SDK simulation collection")
    parser.add_argument("--match-real-arms", action="store_true",
                        help="simulation only: use the real dual-arm MINK feedback and Home path with the selected limit policy")
    parser.add_argument("--disable-base-lag-check", action="store_true", help="simulation only: disable the 5 cm / 0.15 rad chassis tracking lag stop")
    parser.add_argument("--viewer", action="store_true", help="render SDK feedback in a separate local MuJoCo viewer")
    parser.add_argument("--arm-dynamics-profile", choices=("bounded", "soft"), default="bounded",
                        help="direct arms: bounded adds software A/J caps; soft keeps velocity continuity as an objective without claiming hardware A/J limits")
    parser.add_argument("--arm-velocity-profile", choices=("configured", "model"), default="configured",
                        help="model uses each arm joint's URDF speed limits, overriding --max-arm-velocity and --max-wrist-velocity")
    parser.add_argument("--max-arm-velocity", type=positive, default=0.5,
                        help="guarded mode arm speed cap; URDF mode uses native model speeds")
    parser.add_argument("--max-wrist-velocity", type=positive,
                        help="guarded mode joints 5/6/7 speed cap in rad/s; URDF mode uses native model speeds")
    parser.add_argument("--max-torso-velocity", type=positive, default=0.25,
                        help="guarded mode waist speed cap; URDF mode uses native model speeds")
    parser.add_argument("--max-base-velocity", type=positive, default=0.15)
    parser.add_argument("--max-base-yaw-velocity", type=positive, default=0.25)
    parser.add_argument("--max-target-distance", type=positive, default=0.15)
    parser.add_argument("--state-timeout", type=positive, default=0.3)
    parser.add_argument("--input-timeout", type=positive, default=0.25)
    parser.add_argument("--xr-startup-timeout", type=positive, default=15,
                        help="wait for advancing valid XR input and released A/B/X/Y before acquiring control")
    parser.add_argument("--scale", type=positive, default=1)
    parser.add_argument("--xr-rotation", nargs=9, type=float, help="row-major XR-to-initial-chassis rotation")
    parser.add_argument("--sdk-chassis-transform", nargs=7, type=float,
                        default=[0, 0, 0.0562, 0, 0, 0, 1],
                        help="xyz+xyzw: SDK chassis from MuJoCo chassis; default verified against local SDK 3.1.3 T1 v3 profile, real startup still checks live FK")
    args = parser.parse_args(argv)
    if args.hz is not None and args.hz > 125:
        parser.error("this collector is limited to 125 Hz")
    collect(args)


if __name__ == "__main__":
    main()
