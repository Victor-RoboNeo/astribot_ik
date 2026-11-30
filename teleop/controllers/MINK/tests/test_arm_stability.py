"""Direct dual-arm IK holds the last command through small EEF changes."""
import unittest
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.mink_player import MinkRobot
from teleop.controllers.MINK.sdk_ik import FeedbackIK
from teleop.trajectory import Pose


class ArmStabilityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = MinkRobot("t1", motion_profile="direct", max_velocity=.5)

    def setUp(self):
        self.robot.reset()
        self.ik = FeedbackIK(self.robot)
        left, right = np.split(self.robot.seed[self.robot.qids], 2)
        self.feedback = SimpleNamespace(position=[np.zeros(3), np.array([.26, -.52, .26, 0.]),
                                                  np.zeros(2), left.copy(), np.zeros(1),
                                                  right.copy(), np.zeros(1)])
        self.ik.update(self.feedback)
        self.reference = np.r_[left, right]
        self.targets = self.robot.poses()

    def solve(self, targets, enabled=(True, True), reference=None):
        self.ik.update(self.feedback)
        return self.ik.solve(targets, self.feedback, .02, enabled,
                             arm_reference=self.reference if reference is None else reference)

    def test_small_position_and_orientation_jitter_keeps_joint_commands_fixed(self):
        left, right = self.targets
        for sign in (1, -1, 1):
            self.feedback.position[3][5] = self.reference[5] + sign * .006
            noisy = Rotation.from_euler('z', sign * .3, degrees=True) * Rotation.from_quat(left.quaternion)
            jitter = Pose(left.position + [sign * .0008, 0., 0.], -noisy.as_quat())
            pos, vel, _ = self.solve((jitter, right))
            np.testing.assert_array_equal(np.concatenate(pos), self.reference)
            np.testing.assert_array_equal(np.concatenate(vel), np.zeros(14))

    def test_inactive_arm_stays_fixed_while_active_arm_reaches_a_stationary_target(self):
        left, right = self.targets
        next_q = self.robot.configuration.q.copy()
        next_q[self.robot.qids[7:]] += [.035, -.025, 0., .035, 0., .022, -.015]
        self.robot.configuration.update(next_q)
        target = self.robot.poses()[1]
        self.assertGreater(np.linalg.norm(target.position - right.position), .01)
        self.feedback.position[3][5] += .007
        reference = self.reference
        for _ in range(28):
            pos, vel, _ = self.solve((left, target), (False, True), reference)
            np.testing.assert_array_equal(pos[0], self.reference[:7])
            np.testing.assert_array_equal(vel[0], np.zeros(7))
            self.feedback.position[5] = pos[1].copy()
            reference = np.concatenate(pos)
        actual = self.robot.poses()[1]
        self.assertLessEqual(np.linalg.norm(target.position - actual.position), .001)
        angle = (Rotation.from_quat(actual.quaternion).inv() * Rotation.from_quat(target.quaternion)).magnitude()
        self.assertLessEqual(np.degrees(angle), .5)

    def test_reference_advances_at_joint_speed_then_waits_for_lagging_feedback(self):
        left, right = self.targets
        target = Pose(right.position + [.16, 0., 0.], right.quaternion)
        reference = self.reference.copy()
        dt = .02
        for _ in range(26):
            pos, vel, _ = self.solve((left, target), (False, True), reference)
            command = np.concatenate(pos)
            # No feedback update: simulate a servo that has not moved yet.
            np.testing.assert_array_equal(pos[0], self.reference[:7])
            np.testing.assert_allclose(command - reference, np.concatenate(vel) * dt, atol=1e-9)
            self.assertLessEqual(np.max(np.abs(command - reference)), .5 * dt + 1e-8)
            self.assertTrue(np.all(np.abs(command - self.reference) <=
                                   self.robot.arm_reference_limit.max_lead_rad + 1e-8))
            reference = command
        self.assertGreater(np.max(np.abs(reference[7:] - self.reference[7:])), .075)

    def test_feedback_outside_lead_envelope_does_not_snap_the_reference(self):
        left, _ = self.targets
        reference = self.reference.copy()
        joint = 12
        reference[joint] += .15  # An earlier command; feedback has since fallen behind.
        next_q = self.robot.configuration.q.copy()
        next_q[self.robot.qids] = reference
        next_q[self.robot.qids[joint]] += .1
        self.robot.configuration.update(next_q)
        _, target = self.robot.poses()
        pos, _, _ = self.solve((left, target), (False, True), reference)
        command = np.concatenate(pos)
        self.assertLessEqual(command[joint], reference[joint] + 1e-8)
        self.assertLessEqual(np.max(np.abs(command - reference)), .5 * .02 + 1e-8)

    def test_subthreshold_motion_accumulates_and_rotation_can_wake_the_arm(self):
        left, right = self.targets
        for displacement in (.0003, .0006, .0009, .0012):
            pos, _, _ = self.solve((left, Pose(right.position + [0., 0., displacement], right.quaternion)))
            if displacement < .001:
                np.testing.assert_array_equal(pos[1], self.reference[7:])
            else:
                self.assertGreater(np.max(np.abs(pos[1] - self.reference[7:])), 1e-4)
        turn = Rotation.from_euler('x', .8, degrees=True) * Rotation.from_quat(right.quaternion)
        pos, _, _ = self.solve((left, Pose(right.position, turn.as_quat())))
        self.assertGreater(np.max(np.abs(pos[1] - self.reference[7:])), 1e-4)

    def set_straight_wrists(self):
        for side in (3, 5):
            self.feedback.position[side][5:] = 0.
        self.ik.update(self.feedback)
        self.reference = np.concatenate([self.feedback.position[i] for i in (3, 5)])
        self.targets = self.robot.poses()

    def wrist_target(self, side, joint, angle):
        # Rotate about the model's world-space joint axis while keeping the
        # tool point fixed. Joint 5 can do this with a straight wrist, joint 7 cannot.
        dof = self.robot._arm_dofs[side][joint]
        jid = self.robot.model.dof_jntid[dof]
        axis = self.robot.configuration.data.xaxis[jid]
        target = self.targets[side]
        rotation = Rotation.from_rotvec(angle * axis) * Rotation.from_quat(target.quaternion)
        return Pose(target.position, rotation.as_quat())

    def test_in_place_rotation_only_moves_the_aligned_wrist_joint(self):
        self.set_straight_wrists()
        targets = (self.wrist_target(0, 4, .24), self.wrist_target(1, 4, -.24))
        reference = self.reference
        still = np.arange(14) != 4
        still[11] = False
        for _ in range(32):
            pos, _, _ = self.solve(targets, reference=reference)
            reference = np.concatenate(pos)
            np.testing.assert_array_equal(reference[still], self.reference[still])
            self.feedback.position[3], self.feedback.position[5] = pos
        for target, actual in zip(targets, self.robot.poses()):
            self.assertLess(np.linalg.norm(target.position - actual.position), .0005)
            angle = (Rotation.from_quat(actual.quaternion).inv() * Rotation.from_quat(target.quaternion)).magnitude()
            self.assertLess(np.degrees(angle), .5)
        np.testing.assert_allclose((reference - self.reference)[[4, 11]], [.24, -.24], atol=.009)

    def test_aligned_wrist_still_waits_for_lagging_feedback(self):
        self.set_straight_wrists()
        targets = (self.targets[0], self.wrist_target(1, 4, .35))
        reference = self.reference
        for _ in range(22):
            pos, vel, _ = self.solve(targets, (False, True), reference)
            command = np.concatenate(pos)
            np.testing.assert_array_equal(np.delete(command, 11), np.delete(self.reference, 11))
            self.assertLessEqual(abs(vel[1][4]), .5 + 1e-8)
            reference = command
        # Stop before the hard lead boundary, leaving the predictive braking
        # reserve available for feedback jitter and a changing acceleration.
        from teleop.controllers.MINK.arm_continuity import ARM_LEAD_PLANNING_MARGIN
        planned_lead = self.robot.arm_reference_limit.max_lead_rad[11] - ARM_LEAD_PLANNING_MARGIN
        self.assertAlmostEqual(reference[11] - self.reference[11], planned_lead, places=3)
        self.assertLessEqual(reference[11] - self.reference[11], planned_lead + 1e-8)

    def test_offset_wrist_axis_uses_other_joints_to_keep_the_tool_point(self):
        self.set_straight_wrists()
        target = self.wrist_target(1, 6, .2)
        reference = self.reference
        for _ in range(60):
            pos, _, _ = self.solve((self.targets[0], target), (False, True), reference)
            np.testing.assert_array_equal(pos[0], self.reference[:7])
            self.feedback.position[5] = pos[1]
            reference = np.concatenate(pos)
            self.assertLess(np.linalg.norm(target.position - self.robot.poses()[1].position), .001)
        actual = self.robot.poses()[1]
        self.assertGreater(np.max(np.abs((reference - self.reference)[7:13])), .01)
        self.assertLess(np.linalg.norm(target.position - actual.position), .001)
        angle = (Rotation.from_quat(actual.quaternion).inv() * Rotation.from_quat(target.quaternion)).magnitude()
        self.assertLess(np.degrees(angle), .5)


if __name__ == '__main__':
    unittest.main()
