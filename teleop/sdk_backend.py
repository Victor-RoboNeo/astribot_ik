"""Official Astribot SDK transport. No Cartesian command / vendor IK calls.

The ROS subscriber only witnesses state age, identity and source timestamps.
All control and numeric feedback use the supported Astribot public methods.
"""
from collections import deque
from dataclasses import dataclass
import inspect
import os
import threading
import time

import numpy as np

PARTS = ("astribot_chassis", "astribot_torso", "astribot_head",
         "astribot_arm_left", "astribot_gripper_left",
         "astribot_arm_right", "astribot_gripper_right")
DOFS = (3, 4, 2, 7, 1, 7, 1)
ARMS = (PARTS[3], PARTS[5])


def rot2(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


class BodyOdometry:
    """Convert body-velocity accumulators to an episode-local world pose.

    SDK x/y are NOT a world position. Integrate measured increments using the
    midpoint heading. This is wheel odometry, not external localization.
    """
    def __init__(self, check_jumps=True):
        self.previous = None
        self.pose = np.zeros(3)
        self.check_jumps = check_jumps

    def update(self, value):
        value = np.asarray(value, dtype=float)
        if value.shape != (3,) or not np.isfinite(value).all():
            raise ValueError("invalid SDK chassis state")
        if self.previous is not None:
            delta = value - self.previous  # yaw is an unbounded accumulator
            if self.check_jumps and (np.linalg.norm(delta[:2]) > 0.2 or abs(delta[2]) > 0.3):
                raise ValueError("chassis state jumped/reset; start a new episode")
            self.pose[:2] += rot2(self.pose[2] + delta[2] / 2) @ delta[:2]
            self.pose[2] += delta[2]
        self.previous = value.copy()
        return self.pose.copy()

    def command(self, current_sdk, world_velocity, dt):
        body_velocity = np.r_[rot2(self.pose[2]).T @ world_velocity[:2], world_velocity[2]]
        return np.asarray(current_sdk) + dt * body_velocity, body_velocity


class StateWitness:
    """Fail closed on a wrong source, stale stamps, missing parts or SDK cache lag."""
    def __init__(self, mode, timeout=0.3):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from astribot_msgs.msg import RobotJointState

        self.timeout, self.mode = timeout, mode
        self.lock = threading.Lock()
        self.samples = {n: deque(maxlen=30) for n in PARTS}
        self.fault = None
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("mink_collect_state_witness", context=self.context)
        for name in PARTS:
            self.node.create_subscription(RobotJointState, f"/{name}/joint_space_states",
                                          lambda msg, n=name: self.receive(n, msg),
                                          qos_profile_sensor_data)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def receive(self, name, msg):
        with self.lock:
            simulation = msg.header.frame_id == "simulation"
            if simulation != (self.mode == "simulation"):
                self.fault = f"wrong state source for {name}: frame_id={msg.header.frame_id!r}"
                return
            stamp = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
            rows = self.samples[name]
            if rows and stamp < rows[-1][1]:
                self.fault = f"{name} source clock moved backwards"
                return
            if not rows or stamp > rows[-1][1]:
                rows.append((time.monotonic(), stamp, np.array(msg.position), msg.header.frame_id))

    def snapshot(self, positions=None):
        now = time.monotonic()
        with self.lock:
            if self.fault:
                raise RuntimeError(self.fault)
            result = []
            for index, name in enumerate(PARTS):
                rows = self.samples[name]
                if not rows or now - rows[-1][0] > self.timeout:
                    raise TimeoutError(f"missing/stale state: {name}")
                row = rows[-1]
                if positions is not None:
                    matches = [r for r in rows if now - r[0] <= self.timeout
                               and r[2].shape == positions[index].shape
                               and np.allclose(r[2], positions[index], rtol=0, atol=1e-7)]
                    if not matches:
                        raise TimeoutError(f"SDK feedback does not match fresh ROS state: {name}")
                    row = matches[-1]
                result.append((row[0], row[1], row[3]))
            return result

    def wait(self, seconds=10):
        deadline = time.monotonic() + seconds
        while True:
            try:
                return self.snapshot()
            except TimeoutError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.02)

    def close(self):
        self.executor.shutdown(timeout_sec=2)
        self.thread.join(timeout=2)
        self.node.destroy_node()
        self.context.shutdown()


@dataclass
class Feedback:
    position: list
    velocity: list
    torque: list
    read_start_ns: int
    read_end_ns: int
    source_stamp_ns: np.ndarray
    received_monotonic: np.ndarray


class SDKBackend:
    def __init__(self, mode, hz=50, with_base=False, timeout=0.3, ip=None, *, with_torso=False,
                 limit_policy="guarded", native_joint_limits=None):
        self.bot = self.witness = None
        self.acquired = False
        if limit_policy not in ("guarded", "urdf"):
            raise ValueError(f"unknown limit policy: {limit_policy}")
        if limit_policy == "urdf" and mode != "simulation":
            raise ValueError("URDF-only limit policy is only supported for simulation")
        self.limit_policy = limit_policy
        self.native_joint_limits = native_joint_limits or {}
        if limit_policy == "urdf" and not self.native_joint_limits:
            raise ValueError("URDF-only policy requires native joint limits")
        self.mode, self.timeout = mode, timeout
        self.names = list(ARMS) + ([PARTS[1]] if with_torso else []) + ([PARTS[0]] if with_base else [])
        flag = os.environ.get("ASTRIBOT_ON_SIMULATION_MODE", "0")
        if (flag == "1") != (mode == "simulation"):
            raise ValueError("SDK simulation environment flag disagrees with --backend")
        if mode == "simulation" and (os.environ.get("ROS_LOCALHOST_ONLY") != "1" or ip):
            raise ValueError("simulation requires ROS_LOCALHOST_ONLY=1 and no --ip")
        from astribot_sdk import Astribot
        if "auto_acquire_control" not in inspect.signature(Astribot).parameters:
            raise RuntimeError("SDK needs auto_acquire_control=False (tested: 3.4.8); old SDK rejected before construction")
        try:
            self.witness = StateWitness(mode, timeout)
            self.witness.wait()
            self.bot = Astribot(freq=hz, ip=ip, node_name="mink_collect",
                                auto_acquire_control=False)
            dofs = self.bot.get_dof(list(PARTS))
            if tuple(dofs) != DOFS:
                raise ValueError(f"T1 model requires {DOFS}, SDK reports {dofs}")
            self.lower, self.upper = [list(map(np.asarray, v)) for v in
                                     self.bot.get_joints_position_limit(self.names)]
            self.velocity_limits = list(map(np.asarray, self.bot.get_joints_velocity_limit(self.names)))
        except BaseException:
            self.close()
            raise

    def read(self):
        self.witness.snapshot()
        if not self.bot.is_robot_alive() or self.bot.session_state() != "ready":
            raise RuntimeError("SDK robot/session is not ready")
        start = time.monotonic_ns()
        values = []
        for method in (self.bot.get_current_joints_position, self.bot.get_current_joints_velocity,
                       self.bot.get_current_joints_torque):
            rows = list(map(lambda x: np.array(x, dtype=float), method(list(PARTS))))
            if len(rows) != len(PARTS) or any(a.shape != (d,) or not np.isfinite(a).all()
                                            for a, d in zip(rows, DOFS)):
                raise ValueError("invalid SDK joint feedback dimensions/values")
            values.append(rows)
        end = time.monotonic_ns()
        if (end - start) / 1e9 > self.timeout:
            raise TimeoutError("SDK feedback read took too long")
        # DDS may deliver a state to the SDK subscriber a few milliseconds before
        # our independent witness. Wait a bounded interval for that exact sample;
        # do not relax freshness or substitute a newer state as its timestamp.
        match_deadline = time.monotonic() + min(0.06, self.timeout / 2)
        while True:
            try:
                stamps = self.witness.snapshot(values[0])
                break
            except TimeoutError:
                if time.monotonic() >= match_deadline:
                    raise
                time.sleep(0.001)
        return Feedback(*values, start, end, np.array([r[1] for r in stamps], dtype=np.int64),
                        np.array([r[0] for r in stamps]))

    def acquire(self):
        self.witness.snapshot()
        result = self.bot.acquire_control(objects=self.names, reason="Mink teleoperation collection")
        if not isinstance(result, dict) or not result.get("granted"):
            raise RuntimeError(f"SDK did not grant control: {result}")
        self.acquired = True

    def send(self, position, velocity, dt):
        if not self.acquired:
            raise RuntimeError("control has not been acquired")
        self.witness.snapshot()
        if self.bot.session_state() != "ready" or not self.bot.is_robot_alive():
            raise RuntimeError("SDK unavailable before command")
        if len(position) != len(self.names) or len(velocity) != len(self.names):
            raise ValueError("command part count differs from acquired parts")
        for name, q, dq in zip(self.names, position, velocity):
            expected = (DOFS[PARTS.index(name)],)
            if np.shape(q) != expected or np.shape(dq) != expected:
                raise ValueError(f"wrong command dimensions for {name}")
            if not np.isfinite(q).all() or not np.isfinite(dq).all():
                raise ValueError("nonfinite command")
        position = self.bound_position(position)
        if self.limit_policy != "urdf":
            for q, dq, lo, hi, vmax in zip(position, velocity, self.lower, self.upper, self.velocity_limits):
                # Chassis limits in some profiles are unspecified (all zero).
                bounded = hi > lo
                if np.any(np.asarray(q)[bounded] < lo[bounded] - 1e-6) or np.any(np.asarray(q)[bounded] > hi[bounded] + 1e-6):
                    raise ValueError("command exceeds SDK position limits")
                if np.any(np.abs(dq)[vmax > 0] > vmax[vmax > 0] + 1e-6):
                    raise ValueError("command exceeds SDK velocity limits")
        self.bot.set_joints_position(self.names, [q.tolist() for q in position],
                                    velocity=[v.tolist() for v in velocity], dt=dt,
                                    control_way="direct", use_wbc=False, add_default_torso=False)

    def bound_position(self, position):
        """Keep all simulation commands, including release/B/exit holds, in URDF bounds."""
        result = [np.array(q, dtype=float, copy=True) for q in position]
        if self.limit_policy == "urdf":
            for name, q in zip(self.names, result):
                for i in range(len(q)):
                    bounds = self.native_joint_limits.get(f"{name}_joint_{i+1}", {})
                    if "lower" in bounds:
                        q[i] = np.clip(q[i], bounds["lower"], bounds["upper"])
        return result

    def hold(self):
        if self.acquired:
            state = self.read()
            position = [state.position[PARTS.index(n)] for n in self.names]
            self.send(position, [np.zeros_like(q) for q in position], 0.02)
            return True
        return False

    def close(self):
        try:
            if self.bot is not None:
                try:
                    if self.acquired:
                        if self.bot.release_control(objects=self.names) is False:
                            raise RuntimeError("SDK could not release all acquired parts")
                finally:
                    self.acquired = False
                    self.bot.shutdown()
                    self.bot = None
        finally:
            if self.witness is not None:
                self.witness.close()
                self.witness = None


class FeedbackIK:
    """Reset Mink to current SDK feedback every cycle, then solve exactly one step."""
    def __init__(self, robot):
        self.robot = robot
        self.odometry = BodyOdometry(check_jumps=robot.limit_policy != "urdf")
        self.base_command = None
        self.base_position_gain = None
        # Limits constrain joints we actually command. Frozen torso/gripper
        # feedback must remain measured, including small physical stop deflection.
        # These flags affect only this solver's model (it is never mj_step'ed).
        arm_ids = {robot.model.joint(n).id for n in robot.controlled_joint_names}
        for jid in range(robot.model.njnt):
            if jid not in arm_ids:
                robot.model.jnt_limited[jid] = False
        robot.limits[0] = robot.mink.ConfigurationLimit(
            robot.model, gain=1.0 if robot.limit_policy == "urdf" else 0.95)

    def update(self, feedback, initialize=False, simulation_state=None):
        r = self.robot
        q = r.configuration.q.copy()
        for part_index in (1, 2, 3, 5):
            for i, value in enumerate(feedback.position[part_index], 1):
                joint = r.model.joint(f"{PARTS[part_index]}_joint_{i}")
                q[joint.qposadr[0]] = value
        for side, index in (("left", 4), ("right", 6)):
            for suffix in ("L1", "L2", "R1", "R2", "R11", "R12"):
                name = f"astribot_gripper_{side}_joint_{suffix}"
                jid = r.mj.mj_name2id(r.model, r.mj.mjtObj.mjOBJ_JOINT, name)
                if jid >= 0:
                    q[r.model.jnt_qposadr[jid]] = feedback.position[index][0] * 0.0093 * (-1 if suffix in ("L2", "R11") else 1)
        base = self.odometry.update(feedback.position[0])
        a = r.base_qadr
        q[a:a+2] = base[:2]
        q[a+3:a+7] = [np.cos(base[2]/2), 0, 0, np.sin(base[2]/2)]
        if simulation_state is not None:
            # Balance needs true floating-base attitude and contacts, which the
            # SDK planar accumulator cannot provide. Retain SDK feedback in the
            # dataset; use the coherent physics snapshot for simulation IK/FK.
            q = np.array(simulation_state['qpos'], copy=True)
            quat = q[a+3:a+7]
            yaw = np.arctan2(2*(quat[0]*quat[3]+quat[1]*quat[2]),
                            1-2*(quat[2]**2+quat[3]**2))
            self.odometry.pose[:] = [q[a], q[a+1], yaw]
            if r.balance is not None and r.with_base:
                from .balance import BalanceFault
                controller = simulation_state.get('chassis_control') or {}
                gain = controller.get('vel_scale', 0.)
                if (not np.isfinite(gain) or gain <= 0 or any(controller.get(name) != 0 for name in
                        ('vel_ff_scale', 'kd', 'pos_deadband', 'yaw_deadband'))):
                    raise BalanceFault('balance requires verified simulation chassis P control with FF/D/deadbands disabled')
                self.base_position_gain = float(gain)
                lead = controller.get('command_position_lead_s')
                accumulator = np.asarray(simulation_state.get('chassis_sdk_position'), dtype=float)
                if (not isinstance(lead, (int, float)) or not np.isfinite(lead) or lead < 0
                        or accumulator.shape != (3,) or not np.isfinite(accumulator).all()):
                    raise BalanceFault('simulation chassis lead/coherent accumulator missing; restart the SDK simulator')
                self.base_position_lead_s = float(lead)
                self.base_measured_accumulator = accumulator.copy()
        # URDF mode preserves measured feedback, including physical stop deflection.
        # Projection is performed only on the IK starting point in solve().
        for jid in range(r.model.njnt):
            if r.limit_policy != "urdf" and r.model.jnt_limited[jid]:
                adr = r.model.jnt_qposadr[jid]
                lo, hi = r.model.jnt_range[jid]
                if q[adr] < lo - 1e-3 or q[adr] > hi + 1e-3:
                    raise ValueError(f"feedback outside MuJoCo model limits: {r.model.joint(jid).name}={q[adr]}")
                q[adr] = np.clip(q[adr], lo, hi)
        r.configuration.update(q)
        r.data.qpos[:] = q
        r.data.qvel[:] = 0
        if simulation_state is not None:
            r.data.qvel[:] = simulation_state['qvel']
        r.mj.mj_forward(r.model, r.data)
        if r.balance is not None:
            r.balance.set_measured(q, r.data.qvel,
                simulation_state['support_world'] if simulation_state is not None else None,
                simulation_state['ground_z'] if simulation_state is not None else 0.)
        if initialize:
            r.seed = q.copy()
            r.chassis = r.configuration.get_transform_frame_to_world("chassis_base", "body")
            r.posture.set_target_from_configuration(r.configuration)
            if r.motion_policy is not None:
                r.motion_policy.set_reference(q)
            if getattr(r, 'chassis_ramp', None) is not None:
                r.chassis_ramp.reset(q)
            self.base_command = feedback.position[0].copy()
        return q

    def solve(self, targets, feedback, dt, hand_enabled=(True, True), *, brake=False, hold_q=None, sample_dt=None):
        r = self.robot
        if r.balance is not None and r.with_base and self.base_position_gain is None:
            from .balance import BalanceFault
            raise BalanceFault('simulation chassis controller has not been verified')
        if r.limit_policy == "urdf":
            q = r.configuration.q.copy()
            for name, bounds in r.native_joint_limits.items():
                if "lower" in bounds:
                    adr = r.model.joint(name).qposadr[0]
                    q[adr] = np.clip(q[adr], bounds["lower"], bounds["upper"])
            r.configuration.update(q)
        diagnostic = r.step(targets, dt, hand_enabled, brake=brake, hold_q=hold_q, sample_dt=sample_dt)
        q, dq = r.configuration.q, r.data.qvel
        position = [q[r.qids[:7]].copy(), q[r.qids[7:]].copy()]
        velocity = [dq[r.dids[:7]].copy(), dq[r.dids[7:]].copy()]
        if r.with_torso:
            position.append(q[r.torso_qids].copy())
            velocity.append(dq[r.torso_dids].copy())
        if r.with_base:
            # Official examples 202/203 integrate the COMMAND accumulator.
            # Replacing it with measured position every tick feeds wheel/pose
            # tracking noise into the simulator's position-difference feedforward.
            # The simulator maps virtual pose error to wheel velocity with Kp.
            # Invert that verified P mapping so the requested physical velocity
            # matches the balanced QP velocity. Rebase on measured SDK state to
            # prevent an accumulated distant target. FF/D/deadbands must be off.
            if r.balance is not None:
                from .balance import BalanceFault
                origin = getattr(self, 'base_measured_accumulator', feedback.position[0])
                # The official env first adds velocity * control_dt to every
                # position command, then applies chassis Kp. Invert both stages.
                command_scale = 1/self.base_position_gain - getattr(self, 'base_position_lead_s', 0.)
            else:
                origin, command_scale = self.base_command, dt
            p, v = self.odometry.command(origin, dq[r.base_dids], command_scale)
            self.base_command = p.copy()
            position.append(p)
            velocity.append(v)
        return position, velocity, diagnostic
