"""Offline MINK arm continuity checks. Never connects to SDK, ROS or hardware.

Example, from the repository root:
  .venv/bin/python -m teleop.controllers.MINK.check_arm_continuity \
    --trace datasets/xrobotoolkit/sdk_real/session_.../fault_trace.npz \
    --output .tmp/arm_continuity.json --cases

Recorded feedback is replayed unchanged: it is the old controller's response,
not a simulation of how the real robot would respond to the revised commands.
Synthetic cases use an ideal position follower, not a physics/servo model.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

_STATE_SPLITS = (3, 7, 9, 16, 17, 24)


def assert_offline():
    """Fail if an accidentally added import loaded a hardware/ROS client."""
    loaded = [name for name in sys.modules
              if name == "astribot_sdk" or name.startswith("astribot_sdk.")
              or name == "rclpy" or name.startswith("rclpy.")]
    if loaded:
        raise RuntimeError("Offline check unexpectedly imported clients: " + ", ".join(loaded))


def pose_error(actual, target):
    actual, target = np.asarray(actual), np.asarray(target)
    position = np.linalg.norm(actual[..., :3] - target[..., :3], axis=-1)
    shape = actual.shape[:-1]
    rotation = (Rotation.from_quat(actual[..., 3:].reshape(-1, 4)).inv()
                * Rotation.from_quat(target[..., 3:].reshape(-1, 4))).magnitude()
    return position, rotation.reshape(shape)


def continuous_runs(mask):
    edges = np.flatnonzero(np.diff(np.r_[False, np.asarray(mask, dtype=bool), False].astype(int)))
    return [np.arange(a, b) for a, b in zip(edges[::2], edges[1::2])]


def motion_metrics(q, v, times, indices, dt):
    """Derivatives use the command period, skipping gaps between tracking runs."""
    q, v, times = map(np.asarray, (q, v, times))
    indices = np.asarray(indices, dtype=int)
    if not len(indices):
        return {"frames": 0}
    pairs = np.flatnonzero(np.diff(indices) == 1) + 1
    dv = v[pairs] - v[pairs - 1]
    acceleration = dv / dt
    triples = np.flatnonzero(np.diff(indices[pairs]) == 1) + 1
    jerk = ((acceleration[triples] - acceleration[triples - 1]) / dt
            if len(triples) else np.empty((0, 14)))

    def peak(array):
        return np.max(np.abs(array), axis=0).tolist() if len(array) else [0.] * 14

    wall_dt = np.diff(times)[np.diff(indices) == 1]
    return {
        "frames": len(q),
        "nominal_dt_s": dt,
        "wall_dt_p50_p95_max_s": (np.percentile(wall_dt, [50, 95, 100]).tolist()
                                  if len(wall_dt) else []),
        "speed_peak_rad_s_by_joint": peak(v),
        "position_step_peak_rad_by_joint": peak(q[pairs] - q[pairs - 1]),
        "velocity_step_peak_rad_s_by_joint": peak(dv),
        "acceleration_peak_rad_s2_by_joint": peak(acceleration),
        "jerk_peak_rad_s3_by_joint": peak(jerk),
        "direction_reversals_by_joint": np.sum(
            (v[pairs] * v[pairs - 1] < 0)
            & (np.minimum(np.abs(v[pairs]), np.abs(v[pairs - 1])) > .01),
            axis=0).tolist(),
        "zero_nonzero_switches_by_joint": np.sum(
            (np.abs(v[pairs]) > .01) != (np.abs(v[pairs - 1]) > .01),
            axis=0).tolist(),
        "position_range_rad_by_joint": np.ptp(q, axis=0).tolist(),
        "joint_travel_rad_by_joint": np.abs(q[pairs] - q[pairs - 1]).sum(axis=0).tolist(),
    }


def continuity_snapshot(robot):
    limiter = robot.arm_continuity
    return (limiter.acceleration_relaxed.copy(), limiter.jerk_relaxed.copy(),
            np.asarray(robot.held_arms, dtype=bool).copy())


def continuity_metrics(snapshots, velocities, indices, dt):
    acceleration, jerk, held = map(np.asarray, zip(*snapshots))
    result = {
        "acceleration_relaxed_frames": int(np.any(acceleration, axis=1).sum()),
        "acceleration_relaxed_counts_by_joint": acceleration.sum(axis=0).tolist(),
        "jerk_relaxed_frames": int(np.any(jerk, axis=1).sum()),
        "jerk_relaxed_counts_by_joint": jerk.sum(axis=0).tolist(),
        "held_frames_LR": held.sum(axis=0).tolist(),
    }
    velocities, indices = np.asarray(velocities), np.asarray(indices)
    pairs = np.flatnonzero(np.diff(indices) == 1) + 1
    a = (velocities[pairs] - velocities[pairs - 1]) / dt
    continuous = ~np.repeat(held[pairs] != held[pairs - 1], 7, axis=1)
    permitted = ~acceleration[pairs] & continuous
    result["unrelaxed_acceleration_peak_rad_s2_by_joint"] = (
        np.where(permitted, np.abs(a), 0.).max(axis=0).tolist()
        if len(a) else [0.] * 14)
    triples = np.flatnonzero(np.diff(indices[pairs]) == 1) + 1
    j = (a[triples] - a[triples - 1]) / dt
    current = pairs[triples]
    permitted = (~jerk[current] & ~acceleration[current]
                 & continuous[triples] & continuous[triples - 1])
    result["unrelaxed_jerk_peak_rad_s3_by_joint"] = (
        np.where(permitted, np.abs(j), 0.).max(axis=0).tolist()
        if len(j) else [0.] * 14)
    return result


def error_metrics(actual, raw_targets, accepted_targets=None):
    p, a = pose_error(actual, raw_targets)
    result = {
        "raw_target_position_error_peak_m_LR": p.max(axis=0).tolist(),
        "raw_target_rotation_error_peak_rad_LR": a.max(axis=0).tolist(),
        "raw_target_position_error_p95_m_LR": np.percentile(p, 95, axis=0).tolist(),
        "raw_target_rotation_error_p95_rad_LR": np.percentile(a, 95, axis=0).tolist(),
        "raw_target_position_error_last_m_LR": p[-1].tolist(),
        "raw_target_rotation_error_last_rad_LR": a[-1].tolist(),
    }
    if accepted_targets is not None:
        gp, ga = pose_error(actual, accepted_targets)
        result.update(accepted_target_position_error_peak_m_LR=gp.max(axis=0).tolist(),
                      accepted_target_rotation_error_peak_rad_LR=ga.max(axis=0).tolist())
    return result


def trace_data(path, max_frames=None):
    path = Path(path)
    if path.is_dir():
        path /= "fault_trace.npz"
    with np.load(path, allow_pickle=False) as source:
        values = {key: source[key].copy() for key in source.files}
    required = ["action/sdk_position", "action/sdk_velocity", "action/submitted",
                "action/home_phase", "action/arm_held", "state/sdk_position",
                "state/model_qpos", "state/eef_pose", "target/eef_pose", "time/elapsed_s"]
    missing = [key for key in required if key not in values]
    if missing:
        raise ValueError("Trace lacks fields: " + ", ".join(missing))
    mask = values["action/submitted"] & (values["action/home_phase"] == 0)
    runs = continuous_runs(mask)
    if max_frames is not None:
        remaining = max_frames
        trimmed = []
        for run in runs:
            if remaining <= 0:
                break
            trimmed.append(run[:remaining])
            remaining -= len(trimmed[-1])
        runs = trimmed
    if not runs:
        raise ValueError("Trace has no submitted, normal tracking frames")
    metadata = {}
    metadata_path = path.parent / "metadata.json"
    if metadata_path.is_file():
        metadata = json.loads(metadata_path.read_text())
    dt = 1 / float(metadata.get("control_hz", 125.))
    return path, values, runs, metadata, dt


def recorded_baseline(values, runs, dt):
    indices = np.concatenate(runs)
    result = motion_metrics(values["action/sdk_position"][indices],
                            values["action/sdk_velocity"][indices],
                            values["time/elapsed_s"][indices], indices, dt)
    result.update(error_metrics(values["state/eef_pose"][indices],
                                values["target/eef_pose"][indices]))
    result["source"] = "recorded commands and measured EEF; not a rerun of old source"
    return result


def new_solver():
    # These imports construct only a local MuJoCo/MINK model. FeedbackIK's
    # sdk_backend import provides constants/odometry; it does not load Astribot.
    from teleop.controllers.MINK.mink_player import MinkRobot
    from teleop.controllers.MINK.sdk_ik import FeedbackIK
    robot = MinkRobot("t1", motion_profile="direct", max_velocity=.5,
                      limit_policy="guarded", load_sdk_home=True)
    ik = FeedbackIK(robot)
    assert_offline()
    return robot, ik


def new_governor():
    from teleop.controllers.MINK.arm_targets import ArmOrientationReference
    governor = ArmOrientationReference(joint_constrained=True)
    governor.reset()
    assert_offline()
    return governor


def feedback_from_flat(position, velocity=None):
    position = np.asarray(position)
    velocity = np.zeros_like(position) if velocity is None else np.asarray(velocity)
    return SimpleNamespace(position=[a.copy() for a in np.split(position, _STATE_SPLITS)],
                           velocity=[a.copy() for a in np.split(velocity, _STATE_SPLITS)],
                           torque=[np.zeros_like(a) for a in np.split(position, _STATE_SPLITS)])


def poses_from_array(array):
    from teleop.trajectory import Pose
    return tuple(Pose.parse(row) for row in array)


def pose_arrays(poses):
    return np.array([pose.as_list() for pose in poses])


def revised_replay(values, runs, dt):
    robot, ik = new_solver()
    governor = new_governor()
    q, v, model_poses, raw_targets, accepted_targets, durations = [], [], [], [], [], []
    measured_poses, continuity = [], []
    indices, failures, inferred = [], [], []
    for run in runs:
        # arm_held also includes the small-target deadband: using it as the
        # instantaneous Grip state would create spurious release/regrip events.
        # A side is inferred active for this segment if it moved in any frame.
        enabled = tuple(bool(x) for x in np.any(~values["action/arm_held"][run], axis=0))
        inferred.append({"start_frame": int(run[0]), "end_frame": int(run[-1]),
                         "hand_enabled_LR": list(enabled)})
        robot.reset()
        governor.reset()
        reference = None
        for index in run:
            try:
                velocity = values.get("state/sdk_velocity")
                feedback = feedback_from_flat(values["state/sdk_position"][index],
                                              None if velocity is None else velocity[index])
                model_state = {"qpos": values["state/model_qpos"][index],
                               "qvel": np.zeros(robot.model.nv)}
                ik.update(feedback, initialize=reference is None, simulation_state=model_state)
                actual = robot.poses()
                if reference is None:
                    reference = np.r_[feedback.position[3], feedback.position[5]]
                raw = poses_from_array(values["target/eef_pose"][index])
                accepted = governor.update(raw, actual, dt, enabled)
                started = time.perf_counter()
                position, velocity, _ = ik.solve(accepted, feedback, dt, enabled,
                                                sample_dt=dt, arm_reference=reference)
                durations.append((time.perf_counter() - started) * 1000)
                reference = np.concatenate(position)
                q.append(reference.copy())
                v.append(np.concatenate(velocity))
                model_poses.append(pose_arrays(robot.poses()))
                measured_poses.append(pose_arrays(actual))
                raw_targets.append(pose_arrays(raw))
                accepted_targets.append(pose_arrays(accepted))
                indices.append(int(index))
                continuity.append(continuity_snapshot(robot))
            except Exception as exc:
                failures.append({"frame": int(index), "error": type(exc).__name__ + ": " + str(exc)})
                break
    assert_offline()
    result = {"solver_failures": failures, "inferred_hand_enabled_segments": inferred,
              "inference": "A side is enabled throughout each contiguous submitted home_phase=idle "
                           "segment when any frame has arm_held=false; exact Grip/calibration "
                           "events are absent from diagnostic traces.",
              "feedback": "Unchanged recorded measured states, not a physical response to new commands."}
    if q:
        indices = np.array(indices)
        result.update(motion_metrics(q, v, values["time/elapsed_s"][indices], indices, dt))
        result.update(error_metrics(model_poses, raw_targets, accepted_targets))
        result.update(continuity_metrics(continuity, v, indices, dt))
        result["error_evaluation"] = "Predicted post-step command FK; baseline error uses recorded measured FK."
        measured_p, measured_a = pose_error(measured_poses, accepted_targets)
        result["accepted_measured_position_error_peak_m_LR"] = measured_p.max(axis=0).tolist()
        result["accepted_measured_rotation_error_peak_rad_LR"] = measured_a.max(axis=0).tolist()
        result["accepted_measured_rotation_error_above_0_8rad_frames_LR"] = (measured_a > .8).sum(axis=0).tolist()
        result["solve_ms_p50_p95_max"] = np.percentile(durations, [50, 95, 100]).tolist()
    return result


def synthetic_case(name, dt=1 / 125):
    from teleop.trajectory import Pose
    robot, ik = new_solver()
    q0 = robot.configuration.q.copy()
    if robot.sdk_home is not None:
        for joint_name, value in robot.sdk_home[0].items():
            jid = robot.mj.mj_name2id(robot.model, robot.mj.mjtObj.mjOBJ_JOINT, joint_name)
            if jid >= 0:
                q0[robot.model.jnt_qposadr[jid]] = value
    # A straight wrist gives the requested door-handle twist a single exact
    # hinge solution, and tests whether shoulder/elbow motion stays minimal.
    q0[robot.qids[[5, 6, 12, 13]]] = 0.
    robot.configuration.update(q0)
    flat = np.r_[np.zeros(3), [.26, -.52, .26, 0.], np.zeros(2),
                 q0[robot.qids[:7]], [0.], q0[robot.qids[7:]], [0.]]
    feedback = feedback_from_flat(flat)
    ik.update(feedback, initialize=True)
    origin = robot.poses()
    right_dof = robot._arm_dofs[1][4]
    jid = robot.model.dof_jntid[right_dof]
    axis = robot.configuration.data.xaxis[jid].copy()
    reference = np.r_[feedback.position[3], feedback.position[5]]
    governor = new_governor()
    duration = {"micro_noise": 2., "slow_wrist": 8., "fast_90deg_wrist": 8.,
                "unreachable_boundary": 3.}[name]
    output_q, output_v, actual, raw_targets, accepted_targets, durations = [], [], [], [], [], []
    failures, continuity = [], []
    for frame in range(int(round(duration / dt))):
        t = frame * dt
        position = origin[1].position.copy()
        if name == "micro_noise":
            position += [.0003 * math.sin(19 * t), .0002 * math.sin(23 * t), 0.]
            angle = math.radians(.15) * math.sin(17 * t)
        elif name == "slow_wrist":
            angle = .25 * math.sin(2 * math.pi * .25 * t)
        elif name == "fast_90deg_wrist":
            angle = math.pi / 2 * math.sin(2 * math.pi * .7 * t)
        else:
            position += [.9, .02 * math.sin(2 * t), 0.]
            angle = math.pi / 2
        rotation = Rotation.from_rotvec(angle * axis) * Rotation.from_quat(origin[1].quaternion)
        raw = (origin[0], Pose(position, rotation.as_quat()))
        try:
            ik.update(feedback)
            accepted = governor.update(raw, robot.poses(), dt, (False, True))
            started = time.perf_counter()
            position, velocity, _ = ik.solve(accepted, feedback, dt, (False, True),
                                            sample_dt=dt, arm_reference=reference)
            durations.append((time.perf_counter() - started) * 1000)
            reference = np.concatenate(position)
            output_q.append(reference.copy())
            output_v.append(np.concatenate(velocity))
            actual.append(pose_arrays(robot.poses()))
            raw_targets.append(pose_arrays(raw))
            accepted_targets.append(pose_arrays(accepted))
            continuity.append(continuity_snapshot(robot))
            # Ideal follower only: no claim about motor dynamics or audible noise.
            feedback.position[3], feedback.position[5] = [row.copy() for row in position]
        except Exception as exc:
            failures.append({"frame": frame, "error": type(exc).__name__ + ": " + str(exc)})
            break
    assert_offline()
    result = {"solver_failures": failures, "feedback": "ideal position follower, no physics"}
    if output_q:
        indices = np.arange(len(output_q))
        result.update(motion_metrics(output_q, output_v, indices * dt, indices, dt))
        result.update(error_metrics(actual, raw_targets, accepted_targets))
        result.update(continuity_metrics(continuity, output_v, indices, dt))
        actual_array = np.array(actual)
        result["tcp_displacement_peak_m_LR"] = np.linalg.norm(
            actual_array[:, :, :3] - pose_arrays(origin)[None, :, :3], axis=-1).max(axis=0).tolist()
        result["inactive_arm_command_range_rad"] = float(np.ptp(output_q, axis=0)[:7].max())
        result["solve_ms_p50_p95_max"] = np.percentile(durations, [50, 95, 100]).tolist()
    return result


def self_check():
    """Small metric/inference checks; no model imports or hardware clients."""
    runs = continuous_runs([False, True, True, False, True])
    assert [run.tolist() for run in runs] == [[1, 2], [4]]
    dt = .008
    q = np.zeros((4, 14)); v = np.zeros_like(q)
    v[:, 7] = [0., .5, -.5, -.5]
    q[1:, 7] = np.cumsum(v[1:, 7] * dt)
    m = motion_metrics(q, v, np.arange(4) * dt, np.arange(4), dt)
    assert math.isclose(m["acceleration_peak_rad_s2_by_joint"][7], 125.)
    assert m["direction_reversals_by_joint"][7] == 1
    sparse = motion_metrics(q[[0, 3]], v[[0, 3]], np.array([0., 3 * dt]), np.array([0, 3]), dt)
    assert max(sparse["acceleration_peak_rad_s2_by_joint"]) == 0.
    assert max(sparse["direction_reversals_by_joint"]) == 0
    identity = np.zeros((2, 2, 7)); identity[:, :, 6] = 1.
    p, a = pose_error(identity, identity)
    assert np.all(p == 0) and np.all(a == 0)
    assert_offline()
    return {"metric_checks": "passed", "hardware_clients_loaded": False}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", type=Path, help="fault_trace.npz or its session directory")
    parser.add_argument("--output", type=Path, help="new JSON result file (never overwrites)")
    parser.add_argument("--max-frames", type=int, help="limit replay tracking frames")
    parser.add_argument("--baseline-only", action="store_true", help="quantify recorded commands without a model")
    parser.add_argument("--cases", action="store_true", help="also run deterministic ideal-follower cases")
    parser.add_argument("--self-check", action="store_true", help="run metric checks only")
    args = parser.parse_args(argv)
    if args.max_frames is not None and args.max_frames <= 0:
        parser.error("--max-frames must be positive")
    if args.baseline_only and args.trace is None:
        parser.error("--baseline-only requires --trace")
    if args.output is not None and args.output.exists():
        parser.error("--output already exists; choose a new result file")
    report = {"schema": "mink-arm-continuity-offline-v1", "offline": True,
              "limitations": ["No SDK client, ROS, motor commands or physical simulation.",
                              "Peak derivatives use the nominal controller period.",
                              "This check cannot establish the cause of hardware noise."]}
    report["self_check"] = self_check()
    if not args.self_check:
        if args.trace is not None:
            path, values, runs, metadata, dt = trace_data(args.trace, args.max_frames)
            report.update(trace=str(path), recorded_error=metadata.get("error"),
                          recorded_baseline=recorded_baseline(values, runs, dt))
            if not args.baseline_only:
                report["revised_replay"] = revised_replay(values, runs, dt)
        if args.cases or args.trace is None:
            report["synthetic_current"] = {
                name: synthetic_case(name)
                for name in ("micro_noise", "slow_wrist", "fast_90deg_wrist", "unreachable_boundary")}
    assert_offline()
    output = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x") as handle:
            handle.write(output)
        print(json.dumps({"output": str(args.output), "offline": True}))
    else:
        print(output, end="")
    return report


if __name__ == "__main__":
    main()

