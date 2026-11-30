"""Map Astribot SDK feedback and commands to a single MINK control step."""
import numpy as np

from ...sdk_backend import BodyOdometry, PARTS

class FeedbackIK:
    """Sync SDK feedback and solve one step, with an optional fixed arm reference."""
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
            # Use coherent floating-base attitude for simulation IK/FK, which
            # planar SDK feedback cannot provide. Wheel contacts are diagnostic;
            # retain SDK feedback separately in the dataset.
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
            r.balance.set_measured(q, r.data.qvel, ground_z=(
                simulation_state['ground_z'] if simulation_state is not None else 0.))
            r.balance.provenance.update(measured_contact_support_enforced=False, support_geometry='model wheel footprint')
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

    def solve(self, targets, feedback, dt, hand_enabled=(True, True), *, brake=False, hold_q=None,
              sample_dt=None, arm_reference=None, joint_reference=None):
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
        reference_options = {} if joint_reference is None else {'joint_reference': joint_reference}
        diagnostic = r.step(targets, dt, hand_enabled, brake=brake, hold_q=hold_q, sample_dt=sample_dt,
                            arm_reference=arm_reference, **reference_options)
        q, dq = r.configuration.q, r.data.qvel
        position = [q[r.qids[:7]].copy(), q[r.qids[7:]].copy()]
        velocity = [dq[r.dids[:7]].copy(), dq[r.dids[7:]].copy()]
        if r.with_torso:
            torso_position = q[r.torso_qids].copy()
            torso_velocity = dq[r.torso_dids].copy()
            if r.motion_policy is not None:
                # Keep measured waist yaw for FK, but command the startup
                # angle. Echoing fresh deflection each tick lets it drift.
                torso_position[-1] = r.seed[r.torso_qids[-1]]
                torso_velocity[-1] = 0.
            position.append(torso_position)
            velocity.append(torso_velocity)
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
