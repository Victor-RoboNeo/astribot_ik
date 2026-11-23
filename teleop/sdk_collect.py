"""Feedback-driven Mink teleoperation and collection over the official SDK."""
import argparse
from contextlib import nullcontext
from datetime import datetime, timezone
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

from .mink_player import MinkRobot, ROOT, positive
from .sdk_viewer import SDKFeedbackViewer
from .sdk_backend import PARTS, DOFS, ARMS, SDKBackend, FeedbackIK
from .sdk_home import SDKHomeReturn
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
    from .mink_player import pose_to_se3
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


def collect(args):
    if args.disable_base_lag_check and args.backend != "simulation":
        raise ValueError("--disable-base-lag-check is only supported for simulation")
    limit_policy = getattr(args, "limit_policy", "auto")
    if limit_policy == "auto":
        limit_policy = "urdf" if args.backend == "simulation" else "guarded"
    if limit_policy == "urdf" and args.backend != "simulation":
        raise ValueError("URDF-only limit policy is only supported for simulation")
    motion_profile = getattr(args, "motion_profile", "auto")
    if motion_profile == "auto":
        motion_profile = "arms-first" if args.backend == "simulation" else "legacy"
    if motion_profile == 'hommi' and args.backend != 'simulation':
        raise ValueError('hommi is an Astribot simulation test profile; real hardware is not enabled')
    if motion_profile == 'coordinated':
        if args.backend != 'simulation':
            raise ValueError('coordinated is only supported for Astribot simulation')
        if not (args.with_base and args.with_torso):
            raise ValueError('coordinated requires --with-base --with-torso')
    extra_motion_limits = limit_policy != "urdf"
    balance_enabled = args.backend == 'simulation'
    if not balance_enabled and getattr(args, 'balance_config', None):
        raise ValueError('balance configuration is simulation only; real hardware needs equivalent attitude/contact telemetry')
    base_lag_check = extra_motion_limits and not args.disable_base_lag_check
    with_xr_home = args.source == 'xr' and motion_profile == 'coordinated'
    b_action = 'brake then return to SDK Home' if with_xr_home else 'hold/reset'
    home_return = None
    source = backend = writer = balance_reader = robot = ik = None
    fault_history = DiagnosticBuffer(args.hz)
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
                              f"released EEF target fixed in world; B: {b_action}, then A required again",
                "ik": "mink/daqp", "sdk_wbc": False, "toolkit": toolkit,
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
        shutil.copy2(Path(__file__).parent/'diagnostics.py', provenance/'diagnostics.py')
        for name in ("sdk_collect.py", "sdk_backend.py", "sdk_home.py", "sdk_inputs.py", "sdk_recording.py", "sdk_simulation.py", "sdk_viewer.py", "mink_player.py", "model_limits.py", "motion_priority.py", "eef_spring.py", "hommi_motion.py", "coordinated_motion.py", "coordinated_signals.py", "coordinated_reach.py", "chassis_rate.py", "balance.py", "balance_view.py", "simulation_state.py", "relative_trajectory.py", "trajectory.py", "xrobotoolkit_bridge.py"):
            shutil.copy2(Path(__file__).parent / name, provenance / name)
        robot = MinkRobot("t1", max_velocity=args.max_arm_velocity, with_base=args.with_base,
                          max_base_velocity=args.max_base_velocity,
                          max_base_yaw_velocity=args.max_base_yaw_velocity,
                          with_torso=args.with_torso, max_torso_velocity=args.max_torso_velocity,
                          limit_policy=limit_policy, motion_profile=motion_profile,
                          motion_config=getattr(args, 'motion_config', None),
                          balance=balance_enabled, balance_config=getattr(args, 'balance_config', None))
        if with_xr_home:
            if robot.sdk_home is None:
                raise RuntimeError('The Astribot SDK Home profile is required for XR control')
            home_joints, home_profile = robot.sdk_home
            home_return = SDKHomeReturn(robot, home_joints)
            metadata['xr_home_return'] = {**home_profile, 'action/home_phase': list(SDKHomeReturn.PHASES)}
        ik = FeedbackIK(robot)
        if robot.balance is not None:
            from .simulation_state import SimulationStateReader
            balance_reader = SimulationStateReader(ROOT/'.tmp/sdk_simulation_state.json',
                                                    robot.model, robot.balance.cfg['state_timeout_s'])
            metadata['balance'] = robot.balance.provenance
            metadata['constraints'] += '; HARD inset-support CoM, centroidal ZMP/normal-force/friction inequalities; nonlinear command validation'
            metadata['base_semantics'] = 'simulation physics world pose; balanced velocity mapped to measured SDK accumulator + body velocity / verified chassis P gain; no target accumulation'
            metadata['model_state_semantics'] = 'coherent simulator physics snapshot, including free-base attitude and wheel contacts; SDK feedback recorded separately'
            shutil.copy2(robot.balance.provenance['config_source'], provenance/'balance_config.json')
        if robot.motion_policy is not None:
            metadata['motion_allocation'] = robot.motion_policy.provenance
            shutil.copy2(robot.motion_policy.provenance['config_source'], provenance / 'motion_config.json')
        if motion_profile == 'hommi':
            info = robot.motion_policy.provenance
            metadata['hommi_columns'] = ['torso_dx_m', 'torso_dy_m', 'torso_pitch_sum_error_rad', 'arm_nominal_error_rad']
            metadata['constraints'] += '; HoMMI nominal/current posture and torso-over-base tasks; coupled torso pitch; no head task'
            shutil.copy2(info['upstream_source'], provenance/'hommi_upstream_whole_body_ik.py')
            shutil.copy2(info['upstream_config'], provenance/'hommi_upstream_wbik.yaml')
        if motion_profile == 'arms-first':
            metadata['motion_allocation_columns'] = ['torso_assistance', 'arm_excursion_ratio',
                'arms_only_residual_m_equivalent', 'direction_x', 'direction_y', 'direction_z']
            metadata['elastic_return_columns'] = ['stillness', 'torso_horizontal_offset_m',
                'torso_relative_rotation_rad', 'base_engagement']
            metadata['eef_spring_columns'] = ['torso_relative_dx_m','torso_relative_dy_m',
                'torso_relative_dz_m','elbow_rad','elbow_edge_activation']
            metadata['eef_spring_rows'] = ['left','right']
            metadata['constraints'] += '; soft arms-first posture/base/directional-waist motion costs; no head task'
        if motion_profile == 'coordinated':
            metadata['coordinated_columns'] = list(robot.motion_policy.diagnostic_columns)
            metadata['constraints'] += '; coordinated Mink motion allocation and hard chassis acceleration/jerk; torso yaw frozen at measured pose; no head task or HoMMI source dependency'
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
        profile_file = ROOT / '.tmp/sdk_simulation_profile.json'
        if args.backend == 'simulation' and profile_file.exists():
            profile = json.loads(profile_file.read_text())
            if str(profile.get('ros_domain_id')) == os.getenv('ROS_DOMAIN_ID'):
                try:
                    os.kill(int(profile['pid']), 0)
                except (ProcessLookupError, PermissionError):
                    pass
                else:
                    metadata['simulator_launch_profile'] = profile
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
                print(f"A: confirm zero; each grip: follow its own EEF, release: hold EEF; B: {b_action} "
                      "(A required again); Y: record/save; X: discard. Ctrl-C / viewer Q exits.", flush=True)
            print(f"Torso IK={'ON' if args.with_torso else 'OFF'}; base lag check={'ON' if base_lag_check else 'OFF (simulation)'}", flush=True)
            print(f"Limit policy={limit_policy}; extra motion limits={'ON' if extra_motion_limits else 'OFF'}", flush=True)
            print(f"Motion profile={motion_profile}; head/view task=OFF", flush=True)
            if motion_profile == 'coordinated':
                reference = robot.motion_policy.provenance['home_posture']['name']
                print(f'IK secondary posture preference: {reference}; preserves EEF twists and chassis motion.', flush=True)
            if robot.balance is not None:
                print('Balance=HARD CoM/support + centroidal wrench; nonlinear verification ON; physics feedback ON', flush=True)
            if robot.limit_provenance:
                print(f"Native position/velocity limits: {robot.limit_provenance['source']}; planar base has no added speed cap.", flush=True)
            if robot.chassis_ramp is not None:
                print(f"Model-derived chassis acceleration: {robot.chassis_ramp.acceleration.round(4)}; "
                      f"jerk: {robot.chassis_ramp.jerk.round(4)} (SDK x/y/yaw)", flush=True)
            start = time.monotonic()
            dt = 1 / args.hz
            duration = min(source.duration, args.duration if args.duration else float("inf"))
            end_time = duration + (args.settle_time if args.source == "relative" else 0)
            deadline = start
            last_command = None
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
                feedback = backend.read()
                simulation_state = balance_reader.read() if balance_reader else None
                measured_q = ik.update(feedback, simulation_state=simulation_state).copy()
                actual = robot.poses()
                if home_return is not None:
                    source.allow_arm = not home_return.in_progress
                sample = source.sample(min(elapsed, duration), actual)
                if extra_motion_limits:
                    for target, current in zip(sample.targets, actual):
                        angle = (Rotation.from_quat(current.quaternion).inv() * Rotation.from_quat(target.quaternion)).magnitude()
                        if np.linalg.norm(target.position - current.position) > args.max_target_distance or angle > 0.8:
                            raise ValueError("EEF target too far from measured pose; slow the input or press B then A to re-zero")
                if sample.events & EVENT_A:
                    ik.base_command = feedback.position[0].copy()
                    if home_return is not None:
                        home_return.clear()
                        hold_position = hold_q = None
                if home_return is not None and sample.events & EVENT_B:
                    home_return.request(measured_q)
                previous_home_phase = home_return.phase if home_return is not None else 'idle'
                if robot.motion_policy is not None and (not sample.calibrated or sample.events & (EVENT_A | EVENT_B)):
                    robot.motion_policy.cancel_elastic()
                recenter = bool(not sample.enabled and robot.motion_policy is not None
                                and robot.motion_policy.can_settle(sample.calibrated))
                if not sample.enabled or sample.events & EVENT_A:
                    last_command = None
                if sample.enabled or recenter:
                    hold_position = None
                    hold_q = None
                    pos, vel, diagnostic = ik.solve(sample.targets, feedback, dt, sample.hand_enabled,
                                                     sample_dt=sample_dt)
                else:
                    if robot.motion_policy is not None:
                        robot.motion_policy.sync_targets(sample.targets)
                    if hold_position is None or sample.events & EVENT_B:
                        hold_position = [feedback.position[PARTS.index(n)].copy() for n in backend.names]
                        hold_q = measured_q.copy()
                    if robot.balance is not None:
                        target_q = hold_q
                        if previous_home_phase != 'idle':
                            target_q = home_return.target(measured_q, robot.data.qvel, dt,
                                                          robot.chassis_ramp.stopped())
                        pos, vel, diagnostic = ik.solve(actual, feedback, dt, (False, False),
                                                        brake=True, hold_q=target_q)
                    else:
                        pos = [p.copy() for p in hold_position]
                        vel = [np.zeros_like(p) for p in pos]
                        diagnostic = (np.zeros(2), np.zeros(2), 0.0, 0.0)
                    ik.base_command = feedback.position[0].copy()
                pos = backend.bound_position(pos)
                flat_pos = np.concatenate(pos)
                if extra_motion_limits:
                    limits = np.r_[np.full(14, args.max_arm_velocity),
                                   np.full(4, args.max_torso_velocity) if args.with_torso else [],
                                   [args.max_base_velocity, args.max_base_velocity, args.max_base_yaw_velocity] if args.with_base else []]
                    current = np.concatenate([feedback.position[PARTS.index(n)] for n in backend.names])
                    joint_dofs = 14 + (4 if args.with_torso else 0)
                    if sample.enabled and np.any(np.abs(flat_pos[:joint_dofs] - current[:joint_dofs]) > limits[:joint_dofs] * dt + 0.002):
                        raise ValueError("Mink command exceeds per-step bounds")
                    if args.with_base and base_lag_check and np.any(np.abs(flat_pos[joint_dofs:] - current[joint_dofs:]) > [0.05, 0.05, 0.15]):
                        raise ValueError("chassis command tracking lag exceeds 5 cm / 0.15 rad")
                    if last_command is not None and np.any(np.abs(flat_pos-last_command) >
                                                          2 * limits * max(dt, cycle-last_command_time) + 0.01):
                        raise ValueError("command discontinuity")
                submitted_at = 0
                if args.execute:
                    if (time.monotonic_ns() - feedback.read_start_ns) / 1e9 > args.state_timeout:
                        raise TimeoutError("IK command was computed from feedback that is now stale")
                    backend.send(pos, vel, dt)
                    submitted_at = time.monotonic_ns()
                last_command, last_command_time = flat_pos.copy(), cycle
                values = {"time/elapsed_s": elapsed, "time/wall_ns": np.int64(time.time_ns()),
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
                          "action/submitted": args.execute,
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
                if robot.motion_policy is not None:
                    if motion_profile == 'hommi':
                        values['ik/hommi'] = robot.motion_policy.diagnostics.copy()
                    elif motion_profile == 'coordinated':
                        values['ik/coordinated'] = robot.motion_policy.diagnostics.copy()
                    elif motion_profile == 'arms-first':
                        values['ik/motion_allocation'] = robot.motion_policy.diagnostics.copy()
                        values['ik/elastic_return'] = robot.motion_policy.elastic_diagnostics.copy()
                        values['ik/eef_spring'] = robot.motion_policy.eef_spring_diagnostics.copy()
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
                if sample.events & EVENT_B:
                    print(f"CONTROL RESET: {b_action}; press A again once stopped.", flush=True)
                elif sample.events & EVENT_A:
                    print(f"CONTROL ZERO #{sample.calibration_id}: confirmed; hold each grip to control its EEF.", flush=True)
                if home_phase != previous_home_phase:
                    if home_phase == 'returning':
                        print('SDK HOME: chassis brake complete; returning arms and torso.', flush=True)
                    elif home_phase == 'home':
                        print('SDK HOME: reached; press A to confirm a new zero.', flush=True)
                    elif home_phase == 'incomplete':
                        print('SDK HOME: not reached; holding measured pose. B retries; A confirms a new zero here.', flush=True)
                if args.source == "xr" and (index == 0 or elapsed - last_status >= 1):
                    display_state = (f'HOME_{home_phase.upper()}' if home_phase != 'idle' else
                                     'FOLLOW' if sample.enabled else 'SETTLE' if recenter else 'HOLD')
                    print(f"XR {display_state} "
                          f"recording={'ON' if writer.recording else 'OFF'} "
                          f"calibrated={sample.calibrated} hands_LR={sample.hand_enabled} "
                          f"grip={np.round(sample.grips, 2)} trigger={np.round(sample.triggers, 2)} "
                          f"base={np.round(ik.odometry.pose, 3)} "
                          f"eef_error_m={np.round(values['tracking/position_error_m'], 3)} frames={index+1} "
                          + (f"balance_margin_m={robot.balance.diagnostics['measured_margin_m']:.3f} "
                             f"zmp_margin_m={robot.balance.diagnostics['predicted_zmp_margin_m']:.3f}"
                             if robot.balance is not None else ''), flush=True)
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
                    # verified target and release the lease; report the failure.
                    metadata['exit_balance_brake_submitted'] = False
                    if backend.acquired:
                        ramp = robot.chassis_ramp
                        timeout = max(.8, ramp.stop_timeout(1/args.hz)) if ramp else .8
                        deadline = time.monotonic()+timeout
                        while time.monotonic() < deadline:
                            feedback = backend.read()
                            ik.update(feedback, simulation_state=balance_reader.read())
                            pos, vel, _ = ik.solve(robot.poses(), feedback, 1/args.hz,
                                                  (False, False), brake=True)
                            backend.send(pos, vel, 1/args.hz)
                            metadata['exit_balance_brake_submitted'] = True
                            if np.max(np.abs(np.concatenate(vel))) < 1e-4 and (not ramp or ramp.stopped()):
                                break
                            time.sleep(1/args.hz)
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
    parser.add_argument("--hz", type=positive, default=50)
    parser.add_argument("--duration", type=positive)
    parser.add_argument("--settle-time", type=positive, default=1.0,
                        help="hold the final relative target while recording feedback, in seconds")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--ip")
    parser.add_argument("--execute", action="store_true", help="acquire control and send SDK commands; default is preview")
    parser.add_argument("--with-base", action="store_true")
    parser.add_argument("--with-torso", action="store_true", help="include torso in IK/SDK commands; coordinated freezes torso yaw")
    parser.add_argument("--limit-policy", choices=("auto", "urdf", "guarded"), default="auto",
                        help="auto: native URDF limits only in simulation, existing motion guards on real; urdf is simulation only; --max-* applies only to guarded")
    parser.add_argument("--motion-profile", choices=("auto", "arms-first", "hommi", "coordinated", "legacy"), default="auto",
                        help="auto: arms-first in simulation, legacy on real; hommi/coordinated: simulation comparison profiles; no head/view task")
    parser.add_argument("--motion-config", type=Path, help="JSON settings for the selected motion profile")
    parser.add_argument("--balance-config", type=Path,
                        help="simulation hard balance settings; balance is always enabled for SDK simulation collection")
    parser.add_argument("--disable-base-lag-check", action="store_true", help="simulation only: disable the 5 cm / 0.15 rad chassis tracking lag stop")
    parser.add_argument("--viewer", action="store_true", help="render SDK feedback in a separate local MuJoCo viewer")
    parser.add_argument("--max-arm-velocity", type=positive, default=0.5)
    parser.add_argument("--max-torso-velocity", type=positive, default=0.25)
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
                        help="xyz+xyzw: SDK chassis from MuJoCo chassis; default verified against local SDK 3.4.8 T1 v3 profile, real startup still checks live FK")
    args = parser.parse_args(argv)
    if args.hz > 125:
        parser.error("this collector is limited to 125 Hz; simulation default is 50 Hz")
    collect(args)


if __name__ == "__main__":
    main()
