"""Pure-model regressions for continuous wrist preference and small rotations."""
import math
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.mink_player import MinkRobot, pose_to_se3
from teleop.trajectory import Pose


class ArmMotionContinuityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = MinkRobot(
            "t1", motion_profile="direct", max_velocity=.5, load_sdk_home=True)
        cls.home = cls.robot.configuration.q.copy()
        cls.home[cls.robot.qids] = [
            .133, -.566, -1.523, 1.822, -.556, -.084, .113,
            -.133, -.566, 1.523, 1.822, .556, -.084, -.113,
        ]
        for i, value in enumerate([.26, -.52, .26, 0.], 1):
            cls.home[cls.robot.model.joint(f"astribot_torso_joint_{i}").qposadr[0]] = value

    def setUp(self):
        self.r = self.robot
        self.r.reset_arm_tracking()
        self.r.configuration.update(self.home)
        for task in self.r.tasks:
            task.gain = 1.
        self.initial = self.r.poses()
        self.dt = .008
        # Exercise the preference independently of the collector, transport,
        # target hold state and command continuity layer.
        self.limits = [
            self.r.mink.ConfigurationLimit(self.r.model, gain=.95),
            self.r.mink.VelocityLimit(
                self.r.model, {name: .5 for name in self.r.joint_names}),
        ]
        self.constraints = [self.r.freeze, self.r._arm_freeze[0]]

    def target(self, axis, angle):
        pose = self.initial[1]
        rotation = Rotation.from_rotvec(angle * axis) * Rotation.from_quat(pose.quaternion)
        return Pose(pose.position.copy(), rotation.as_quat())

    def inequalities(self):
        values = [x.compute_qp_inequalities(self.r.configuration, self.dt) for x in self.limits]
        return (np.vstack([x.G for x in values if x.G is not None]),
                np.concatenate([x.h for x in values if x.G is not None]))

    def wrist_candidate(self, target, G=None, h=None):
        self.r.tasks[1].set_target(pose_to_se3(target, self.r.mink))
        if G is None:
            G, h = self.inequalities()
        return self.r.arm_motion_preference._wrist_step(
            1, target, self.r.qids[7:], self.r._arm_dofs[1], G, h,
            np.zeros(self.r.model.nv))

    def integrate(self, target):
        targets = (self.initial[0], target)
        for task, pose in zip(self.r.tasks, targets):
            task.set_target(pose_to_se3(pose, self.r.mink))
        primary = self.r.mink.solve_ik(
            self.r.configuration, self.r.tasks, self.dt, "daqp",
            limits=self.limits, constraints=self.constraints, primal_tol=1e-9)
        limits = [x.compute_qp_inequalities(self.r.configuration, self.dt) for x in self.limits]
        equalities = [x.compute_jacobian(self.r.configuration) for x in self.constraints]
        velocity = self.r.arm_motion_preference.refine(
            primary, self.dt, limits, equalities,
            targets=targets, held=(True, False))
        self.r.configuration.integrate_inplace(velocity, self.dt)
        return velocity[self.r.dids].copy()

    def straighten_wrists(self):
        q = self.r.configuration.q.copy()
        q[self.r.qids[[5, 6, 12, 13]]] = 0.
        self.r.configuration.update(q)
        self.initial = self.r.poses()

    def wrist_axis(self, joint=4):
        dof = self.r._arm_dofs[1][joint]
        return self.r.configuration.data.xaxis[self.r.model.dof_jntid[dof]].copy()

    def test_tiny_off_axis_rotation_does_not_choose_an_unrelated_wrist(self):
        dofs = self.r._arm_dofs[1]
        axes = self.r.configuration.data.xaxis[self.r.model.dof_jntid[dofs[-3:]]]
        axis = axes[0] + axes[1]
        axis /= np.linalg.norm(axis)
        self.assertLess(np.max(np.abs(axes @ axis)), math.cos(math.radians(2)))
        # The old absolute 0.25-degree test admitted all axes for this request.
        for angle in np.deg2rad([.01, .03, .05, -.04]):
            self.assertIsNone(self.wrist_candidate(self.target(axis, angle)))

    def test_exact_wrist_rotation_only_moves_that_joint_and_never_reverses(self):
        self.straighten_wrists()
        target = self.target(self.wrist_axis(), .24)
        start = self.r.configuration.q[self.r.qids].copy()
        velocities = np.array([self.integrate(target) for _ in range(100)])
        delta = self.r.configuration.q[self.r.qids] - start
        # This direct solver probe bypasses endpoint hold; allow only the
        # sub-microradian numerical settling of its last correction.
        np.testing.assert_allclose(np.delete(delta, 11), 0., atol=1e-6)
        self.assertLess(np.max(np.abs(np.delete(velocities, 11, axis=1))), 1e-4)
        self.assertAlmostEqual(delta[11], .24, delta=1e-6)
        self.assertGreaterEqual(np.min(velocities[:, 11]), -1e-8)
        np.testing.assert_allclose(velocities[-10:], 0., atol=1e-7)

    def test_wrist_shortcut_uses_frame_task_response_gain(self):
        self.straighten_wrists()
        target = self.target(self.wrist_axis(), .002)
        gain = self.r.tasks[1].gain
        try:
            self.r.tasks[1].gain = .1
            candidate = self.wrist_candidate(target)
            self.assertIsNotNone(candidate)
            self.assertAlmostEqual(candidate[self.r._arm_dofs[1][4]], .0002, places=10)
        finally:
            self.r.tasks[1].gain = gain

    def test_exact_wrist_branch_brakes_without_recruiting_other_joints(self):
        self.straighten_wrists()
        target = self.target(self.wrist_axis(), -.002)
        G, h = self.inequalities()
        dof = self.r._arm_dofs[1][4]
        row = np.eye(self.r.model.nv)[dof]
        # The target just reversed, but hard acceleration/jerk bounds still
        # require positive wrist motion while its previous motion brakes.
        G = np.vstack((G, row, -row))
        h = np.r_[h, .0003, -.0002]
        candidate = self.wrist_candidate(target, G, h)
        self.assertIsNotNone(candidate)
        self.assertAlmostEqual(candidate[dof], .0002, places=12)
        np.testing.assert_array_equal(np.delete(candidate, dof), 0.)
        self.assertLessEqual(np.max(G @ candidate - h), 1e-8)

    def test_wrist_shortcut_preserves_tighter_displacement_bounds(self):
        self.straighten_wrists()
        target = self.target(self.wrist_axis(), .2)
        G, h = self.inequalities()
        dof = self.r._arm_dofs[1][4]
        row = np.eye(self.r.model.nv)[dof]
        # Stand in for a caller's acceleration bound. The preference must not
        # replace it with the larger nominal wrist velocity limit.
        G = np.vstack((G, row, -row))
        h = np.r_[h, .0001, .0001]
        candidate = self.wrist_candidate(target, G, h)
        self.assertIsNotNone(candidate)
        self.assertGreater(candidate[dof], 0.)
        self.assertLessEqual(candidate[dof], .0001 + 1e-12)
        self.assertLessEqual(np.max(G @ candidate - h), 1e-8)

    def test_slow_in_place_rotation_has_no_full_speed_correction_pulses(self):
        axis = Rotation.from_quat(self.initial[1].quaternion).as_matrix()[:, 0]
        velocity = np.array([
            self.integrate(self.target(axis, .05 * math.sin(2 * math.pi * i * self.dt / 6.)))
            for i in range(751)
        ])[:, 7:]
        acceleration = np.max(np.abs(np.diff(velocity, axis=0) / self.dt), axis=1)
        self.assertLess(np.max(np.abs(velocity)), .15)
        self.assertLess(np.quantile(acceleration, .99), 1.)
        # Exclude only the first entry from a stationary initial command.
        self.assertLess(np.max(acceleration[1:]), 5.)

    def test_slow_wrist_reversals_keep_the_same_joint_with_command_dynamics(self):
        self.straighten_wrists()
        start = self.r.configuration.q[self.r.qids].copy()
        reference = start.copy()
        axis = self.wrist_axis()
        commands, velocities = [], []
        for i in range(751):
            target = self.target(axis, .25 * math.sin(2 * math.pi * i * self.dt / 4.))
            self.r.step((self.initial[0], target), self.dt,
                        hand_enabled=(False, True), arm_reference=reference)
            reference = self.r.configuration.q[self.r.qids].copy()
            commands.append(reference)
            velocities.append(self.r.arm_continuity.velocity.copy())
        commands, velocities = np.array(commands), np.array(velocities)
        np.testing.assert_allclose(
            np.delete(commands - start, 11, axis=1), 0., atol=1e-10)
        self.assertGreater(np.ptp(commands[:, 11]), .4)
        acceleration = np.diff(velocities, axis=0) / self.dt
        self.assertLessEqual(np.max(np.abs(acceleration)), 4. + 1e-6)

    def bent_wrist_fk_target(self, angle):
        """Exact j5 hinge arc with the natural SDK Home wrist bends intact."""
        before = self.r.configuration.q.copy()
        changed = before.copy()
        changed[self.r.qids[11]] += angle
        try:
            self.r.configuration.update(changed)
            return self.r.poses()[1]
        finally:
            self.r.configuration.update(before)

    def test_bent_wrist_branch_accepts_necessary_braking_arc(self):
        # Home's tool point is offset from j5's axis. Its unavoidable braking
        # step moves the TCP slightly away as well as the orientation.
        dof = self.r._arm_dofs[1][4]
        jid = self.r.model.dof_jntid[dof]
        offset = self.initial[1].position - self.r.configuration.data.xanchor[jid]
        axis = self.r.configuration.data.xaxis[jid]
        radial = offset - np.dot(offset, axis) * axis
        self.assertGreater(np.linalg.norm(radial), .01)
        target = self.bent_wrist_fk_target(-.002)
        G, h = self.inequalities()
        row = np.eye(self.r.model.nv)[dof]
        G = np.vstack((G, row, -row))
        h = np.r_[h, .0003, -.0002]
        candidate = self.wrist_candidate(target, G, h)
        self.assertIsNotNone(candidate)
        self.assertAlmostEqual(candidate[dof], .0002, places=12)
        np.testing.assert_array_equal(np.delete(candidate, dof), 0.)
        self.assertLessEqual(np.max(G @ candidate - h), 1e-8)

    def test_bent_wrist_90_degree_arc_settles_and_reverses_on_j5_only(self):
        start = self.r.configuration.q[self.r.qids].copy()
        reference = start.copy()
        velocities, commands = [], []
        initial_q = self.r.configuration.q.copy()
        for frame in range(1250):
            t = frame * self.dt
            angle = (-math.pi / 2 * min(1., t) if t < 5.
                     else -math.pi / 2 * max(0., 1. - (t - 5.)))
            before = self.r.configuration.q.copy()
            target_q = initial_q.copy()
            target_q[self.r.qids[11]] += angle
            try:
                self.r.configuration.update(target_q)
                target = self.r.poses()[1]
            finally:
                self.r.configuration.update(before)
            self.r.step((self.initial[0], target), self.dt,
                        hand_enabled=(False, True), arm_reference=reference)
            reference = self.r.configuration.q[self.r.qids].copy()
            commands.append(reference.copy())
            velocities.append(self.r.arm_continuity.velocity.copy())
            self.assertFalse(self.r.arm_continuity.jerk_relaxed.any())
            self.assertFalse(self.r.arm_continuity.acceleration_relaxed.any())
        commands, velocities = np.array(commands), np.array(velocities)
        np.testing.assert_allclose(np.delete(commands - start, 11, axis=1), 0., atol=1e-10)
        self.assertAlmostEqual(commands[int(4.9 / self.dt), 11] - start[11],
                               -math.pi / 2, delta=math.radians(.1))
        self.assertAlmostEqual(commands[-1, 11], start[11], delta=math.radians(.1))
        acceleration = np.diff(velocities, axis=0) / self.dt
        jerk = np.diff(acceleration, axis=0) / self.dt
        self.assertLessEqual(np.max(np.abs(acceleration)), 4. + 1e-6)
        self.assertLessEqual(np.max(np.abs(jerk)), 80. + 1e-5)

    def test_noisy_off_axis_small_rotations_do_not_select_a_wrist_branch(self):
        dofs = self.r._arm_dofs[1]
        axes = self.r.configuration.data.xaxis[self.r.model.dof_jntid[dofs[-3:]]]
        for i in range(100):
            axis = axes[0] + (.8 + .05 * math.sin(i)) * axes[1]
            axis /= np.linalg.norm(axis)
            angle = math.radians(.04 + .01 * math.cos(i))
            self.assertIsNone(self.wrist_candidate(self.target(axis, angle)))


if __name__ == "__main__":
    unittest.main()
