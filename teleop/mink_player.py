"""Render Mink IK directly in MuJoCo, without the ROS/SDK control loop."""
import argparse
from collections import deque
from contextlib import contextmanager, nullcontext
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

from .trajectory import Pose, Trajectory

ROOT = Path(__file__).resolve().parents[1]
SIDES = ("left", "right")


def pose_to_se3(pose, mink):
    return mink.SE3(np.concatenate([pose.quaternion[[3, 0, 1, 2]], pose.position]))


def se3_to_pose(transform):
    return Pose(transform.translation().copy(), transform.rotation().wxyz[[1, 2, 3, 0]])


class MinkRobot:
    """Dual-arm IK with an optional planar mobile base; other DOFs stay fixed."""

    def __init__(self, robot, initial_joints=None, max_velocity=0.7, *,
                 with_base=False, max_base_velocity=0.25, max_base_yaw_velocity=0.4,
                 with_torso=False, max_torso_velocity=0.25,
                 limit_policy="guarded", urdf_path=None,
                 motion_profile="legacy", motion_config=None,
                 balance=False, balance_config=None):
        if motion_profile not in ("legacy", "arms-first", "hommi", "coordinated"):
            raise ValueError(f"unknown motion profile: {motion_profile}")
        if motion_profile == "coordinated" and not (with_base and with_torso):
            raise ValueError("coordinated requires both with_base and with_torso")
        import mink
        import mujoco
        import qpsolvers

        self.mink, self.mj = mink, mujoco
        if limit_policy not in ("guarded", "urdf"):
            raise ValueError(f"unknown limit policy: {limit_policy}")
        self.limit_policy = limit_policy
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
        if motion_profile == "coordinated":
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
        self.tasks = [
            mink.FrameTask(f"arm_{s}_tool", "site", position_cost=1.0,
                           orientation_cost=1.0, lm_damping=1e-6)
            for s in SIDES
        ]
        # PostureTask excludes floating-base DOFs. Prefer the starting arm shape
        # so common hand translation is naturally assigned to the mobile base.
        self.posture = mink.PostureTask(self.model, cost=0.05 if with_base else 1e-5)
        self.posture.set_target_from_configuration(self.configuration)
        self.freeze = mink.DofFreezingTask(self.model, dof_indices=self.frozen)
        self.limits = [mink.ConfigurationLimit(
            self.model, gain=1.0 if limit_policy == "urdf" else 0.95)]
        velocities = ({n: bounds["velocity"] for n, bounds in self.native_joint_limits.items()
                       if "velocity" in bounds} if limit_policy == "urdf" else
                      {**{n: max_velocity for n in self.joint_names},
                       **{n: max_torso_velocity for n in self.torso_joint_names}})
        self.joint_velocity_limits = velocities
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
        self.balance = None
        if balance:
            from .balance import SupportBalance
            self.balance = SupportBalance(self, balance_config)
            self.limits.append(self.balance)
        self.chassis_ramp = None
        if motion_profile == "arms-first":
            from .motion_priority import ArmsFirstMotion
            self.motion_policy = ArmsFirstMotion(self, motion_config)
        elif motion_profile == "hommi":
            from .hommi_motion import HoMMIMotion
            self.motion_policy = HoMMIMotion(self, motion_config)
        elif motion_profile == "coordinated":
            from .chassis_rate import ChassisRateLimit
            from .coordinated_motion import CoordinatedMotion
            from .sdk_simulation import sdk_home_initial_positions
            if robot == "t1":
                try:
                    self.sdk_home = sdk_home_initial_positions(config)
                except PackageNotFoundError:
                    pass  # Standalone Mink can run without the Astribot SDK.
            self.chassis_ramp = ChassisRateLimit(self)
            self.limits.append(self.chassis_ramp)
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

    def reset(self):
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

    def step(self, targets, dt, hand_enabled=(True, True), *, brake=False, hold_q=None, sample_dt=None):
        for task, target in zip(self.tasks, targets):
            task.set_target(pose_to_se3(target, self.mink))
        started = time.perf_counter()
        tracking_tasks = self.tasks
        refine_posture = None
        if self.motion_policy is None or brake:
            regularizers = [self.posture]
        elif self.motion_profile == 'coordinated':
            regularizers = self.motion_policy.prepare(targets, dt, hand_enabled, sample_dt=sample_dt)
            tracking_tasks = self.motion_policy.tracking_tasks
            refine_posture = self.motion_policy.refine_home
        else:
            regularizers = self.motion_policy.prepare(targets, dt, hand_enabled)
        constraints = [self.freeze]
        if brake and self.chassis_ramp is not None:
            constraints.append(self.chassis_ramp.stop_all.prepare(dt))
        if self.motion_policy is not None and not brake:
            constraints += getattr(self.motion_policy, 'constraints', [])
        if self.balance is not None:
            fallback_constraints = (getattr(self.motion_policy, 'braking_constraints', ())
                                    if not brake else ())
            velocity = self.balance.solve(tracking_tasks + regularizers, dt,
                self.limits, constraints, brake=brake, hold_q=hold_q,
                fallback_constraints=fallback_constraints, refine_posture=refine_posture)
        else:
            velocity = self.mink.solve_ik(
                self.configuration, tracking_tasks + regularizers, dt, "daqp",
                limits=self.limits, constraints=constraints,
            )
            if refine_posture is not None:
                refined = refine_posture(velocity, dt,
                    [limit.compute_qp_inequalities(self.configuration, dt) for limit in self.limits],
                    [task.compute_jacobian(self.configuration) for task in constraints])
                if refined is not None:
                    velocity = refined
        if not np.isfinite(velocity).all():
            raise ValueError("IK returned a nonfinite velocity")
        if self.chassis_ramp is not None:
            self.chassis_ramp.accept(self.configuration, velocity, dt)
        if self.motion_policy is not None and hasattr(self.motion_policy, 'accept_velocity'):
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


def set_camera(camera, robot=None, paths=None):
    camera.lookat[:] = [-0.1, 0.0, 0.85]
    camera.distance, camera.azimuth, camera.elevation = 2.5, 165, -15
    if robot is not None and robot.with_base and paths is not None:
        points = np.concatenate([np.asarray(p) for p in paths])
        start = robot.seed[robot.base_qadr:robot.base_qadr + 3]
        xy = np.vstack([points[:, :2], start[:2]])
        camera.lookat[:2] = (xy.min(axis=0) + xy.max(axis=0)) / 2 + [0.1, 0]
        camera.distance = max(3.2, 2.5 + float(np.max(np.ptp(xy, axis=0))))
        camera.azimuth, camera.elevation = 125, -20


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


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be a positive finite number")
    return number


@contextmanager
def managed_viewer(robot, key_callback):
    """Wait for MuJoCo's rendering workers before Python finalizes GLFW.

    launch_passive creates daemon threads; Handle.close only requests shutdown.
    This standalone process has no other Python worker producers during launch.
    Joining the workers created by launch prevents a native shutdown race.
    """
    import mujoco.viewer

    previous = set(threading.enumerate())
    viewer = mujoco.viewer.launch_passive(
        robot.model, robot.data, key_callback=key_callback,
        show_left_ui=False, show_right_ui=False,
    )
    workers = [thread for thread in threading.enumerate() if thread not in previous]
    try:
        yield viewer
    finally:
        viewer.close()
        for thread in workers:
            thread.join()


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
    parser.add_argument("--motion-profile", choices=("legacy", "arms-first", "hommi", "coordinated"), default="legacy")
    parser.add_argument("--motion-config", type=Path, help="JSON settings for the selected motion profile")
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
    if args.motion_profile == "coordinated" and not (args.with_base and args.with_torso):
        parser.error("--motion-profile coordinated requires --with-base --with-torso")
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
                          balance_config=args.balance_config)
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
    print(f"Model={args.robot}, mode=kinematic, base={'x/y/yaw' if robot.with_base else 'frozen'}, IK={args.hz:g} Hz, duration={trajectory.duration:g}s", flush=True)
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
