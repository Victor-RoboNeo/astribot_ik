"""Coordinated MINK must obey command history while planning from physical feedback."""
import unittest

import numpy as np

from ..mink_player import MinkRobot
from ..arm_continuity import ARM_COMMAND_ACCELERATION, ARM_COMMAND_JERK


class CoordinatedCommandContinuityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # SDK Home's forearm hinge is offset from the TCP; the test includes
        # both the rotation and its natural translational arc.
        joints = {f'astribot_torso_joint_{i}': x for i, x in enumerate((.26, -.52, .26, 0.), 1)}
        for side, values in (
            ('left', (.133,-.566,-1.523,1.822,-.556,-.084,.113)),
            ('right', (-.133,-.566,1.523,1.822,.556,-.084,-.113)),
        ):
            joints.update({f'astribot_arm_{side}_joint_{i}': x for i,x in enumerate(values,1)})
        cls.robot = MinkRobot('t1', joints, with_base=True, with_torso=True,
                              limit_policy='urdf', continuous_whole_body=True)

    def setUp(self):
        self.r = self.robot
        self.r.reset()
        self.initial = self.r.configuration.q.copy()
        self.targets = self.r.poses()
        self.reference = self.initial[self.r.reference_qids].copy()

    def check_step(self, targets, dt, enabled, measured):
        r = self.r
        r.configuration.update(measured)
        r.step(targets, dt, enabled, joint_reference=self.reference)
        new = r.configuration.q[r.reference_qids].copy()
        np.testing.assert_allclose(new - self.reference, r.arm_continuity.velocity * dt, atol=2e-12)
        self.reference = new
        self.assertFalse(r.arm_continuity.acceleration_relaxed.any())
        self.assertFalse(r.arm_continuity.jerk_relaxed.any())
        np.testing.assert_array_equal(r.arm_reference_limit.measured, measured[r.reference_qids])

    def test_whole_body_keeps_native_speeds_without_feedback_lead_cap(self):
        r = self.r
        for name in r.reference_joint_names:
            self.assertEqual(r.joint_velocity_limits[name], r.native_joint_limits[name]['velocity'])
        self.assertFalse(r.arm_reference_limit.enforced)
        self.assertFalse(r.arm_continuity.enforced)
        r.arm_reference_limit.update(self.initial)
        self.assertIsNone(r.arm_reference_limit.compute_qp_inequalities(r.configuration, 1/30).G)
        self.assertGreater(r.joint_velocity_limits[r.joint_names[0]], .5)
        self.assertGreater(r.joint_velocity_limits[r.joint_names[4]], 1.5)
        self.assertGreater(r.joint_velocity_limits[r.torso_joint_names[0]], .25)

    def test_native_joint_box_has_no_guarded_acceleration_cap(self):
        r = self.r
        h = r.arm_continuity
        r.arm_reference_limit.update(self.initial)
        h.velocity[4] = 1.5
        limits = [*r.limits, r.arm_position_limit, r.arm_reference_limit]
        h.prepare(r.configuration, 1/30, limits, (False, False))
        self.assertGreater(h.upper[4], 1.5+ARM_COMMAND_ACCELERATION/30)
        self.assertLess(h.lower[4], 1.5-ARM_COMMAND_ACCELERATION/30)
        self.assertFalse(h.enforced)

    def test_waist_yaw_command_keeps_startup_angle_despite_feedback_deflection(self):
        from types import SimpleNamespace
        from ..sdk_ik import FeedbackIK
        r = self.r
        q = self.initial
        feedback = SimpleNamespace(position=[np.zeros(3), q[r.torso_qids].copy(), np.zeros(2),
            q[r.qids[:7]].copy(), np.zeros(1), q[r.qids[7:]].copy(), np.zeros(1)])
        ik = FeedbackIK(r)
        ik.update(feedback, initialize=True)
        expected = feedback.position[1][-1]
        feedback.position[1][-1] += .002
        measured = ik.update(feedback)
        position, velocity, _ = ik.solve(self.targets, feedback, 1/30,
                                         joint_reference=self.reference)
        self.assertEqual(position[2][-1], expected)
        self.assertEqual(velocity[2][-1], 0.)
        self.assertAlmostEqual(measured[r.torso_qids[-1]], expected+.002)

    def test_native_wheel_limits_replace_old_guarded_base_caps(self):
        r = self.r
        native = r.native_chassis_speed
        self.assertIsNotNone(native)
        self.assertIn(native, r.limits)
        self.assertAlmostEqual(r.motion_policy.cfg['base_assist_speed_m_s'], min(native.axis_limits[:2]))
        self.assertAlmostEqual(r.motion_policy.cfg['orbit_max_rate_rad_s'], native.axis_limits[2])
        self.assertGreater(native.axis_limits[0], .6)
        self.assertGreater(native.axis_limits[2], 1.5)

    def test_axis_tracking_survives_small_physical_chassis_deflection(self):
        r = self.r
        target_q = self.initial.copy()
        target_q[r.qids[11]] += .45
        r.configuration.update(target_q)
        goals = self.targets[0], r.poses()[1]
        measured = self.initial.copy()
        # The chassis has no command velocity but its physics FK can drift.
        measured[r.base_qadr] += .0009
        start = self.reference.copy()
        for i in range(110):
            period = (.031,.034,.032)[i % 3]
            measured[r.reference_qids] += .5 * (self.reference - measured[r.reference_qids])
            self.check_step(goals, period, (False, True), measured)
        np.testing.assert_allclose(np.delete(self.reference, 11), np.delete(start, 11), atol=3e-9)
        self.assertAlmostEqual(self.reference[11], target_q[r.qids[11]], delta=.01)
        np.testing.assert_allclose(r.chassis_ramp.velocity, 0., atol=1e-10)

    def test_guarded_waist_brakes_without_a_velocity_jump_when_assist_ends(self):
        # Guarded mode retains its explicit hard A/J contract. Native mode
        # uses a soft temporal objective and only model speed boundaries.
        self.r = MinkRobot('t1', dict(zip(self.r.controlled_joint_names,
            self.initial[np.r_[self.r.qids, self.r.torso_qids]])),
            with_base=True, with_torso=True, limit_policy='guarded', continuous_whole_body=True)
        r = self.r
        self.initial = r.configuration.q.copy()
        self.targets = r.poses()
        self.reference = self.initial[r.reference_qids].copy()
        self.assertTrue(r.arm_continuity.enforced)
        measured = self.initial.copy()
        h = r.arm_continuity
        h.velocity[-3:] = [.12, -.10, .08]
        h.acceleration[-3:] = [.35, -.24, .0]
        previous_a = h.acceleration.copy()
        for i in range(35):
            measured[r.reference_qids] += .4 * (self.reference - measured[r.reference_qids])
            self.check_step(self.targets, 1/30, (False, True), measured)
            self.assertLessEqual(np.max(np.abs(h.acceleration)), ARM_COMMAND_ACCELERATION + 1e-8)
            self.assertLessEqual(np.max(np.abs(h.acceleration - previous_a)) * 30, ARM_COMMAND_JERK + 1e-7)
            if i == 0:
                self.assertGreater(h.velocity[-3], 0.)
            previous_a = h.acceleration.copy()
        np.testing.assert_allclose(h.velocity[-3:], 0., atol=1e-7)
        np.testing.assert_allclose(h.acceleration[-3:], 0., atol=1e-7)
        self.assertGreater(self.reference[-3], self.initial[r.torso_qids[0]])
