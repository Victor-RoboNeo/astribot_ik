"""Regression checks for direct-arm control continuity and target integration."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.arm_continuity import ArmCommandContinuity, arm_control_timestep
from teleop.controllers.MINK.arm_targets import ArmOrientationReference
from teleop.sdk_collect import prepare_tracking_sample
from teleop.sdk_inputs import InputSample, EVENT_B
from teleop.trajectory import Pose


class ArmTargetIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.actual = (Pose(np.zeros(3), np.array([0., 0., 0., 1.])),) * 2

    def test_large_rotation_is_continuous_and_requested_amplitude_is_retained(self):
        target = Pose(np.zeros(3), Rotation.from_euler('x', 150, degrees=True).as_quat())
        sample = InputSample((self.actual[0], target), np.zeros((2, 7)), True,
                             hand_enabled=(False, True))
        governor = ArmOrientationReference()
        result, requested = prepare_tracking_sample(
            sample, self.actual, .008, governor, guarded=True, max_distance=.15)
        self.assertIs(requested[1], target)
        self.assertIs(sample.targets[1], target)
        angle = Rotation.from_quat(result.targets[1].quaternion).magnitude()
        self.assertLessEqual(angle, 1.5 * .008 + 1e-10)
        self.assertTrue(governor.limited[1])

    def test_translation_protection_still_rejects_distant_target(self):
        target = Pose(np.array([.16, 0., 0.]), self.actual[0].quaternion)
        sample = InputSample((target, self.actual[1]), np.zeros((2, 7)), True)
        with self.assertRaisesRegex(ValueError, 'translation'):
            prepare_tracking_sample(sample, self.actual, .008, ArmOrientationReference(),
                                    guarded=True, max_distance=.15)

    def test_other_controller_rotation_protection_is_preserved(self):
        target = Pose(np.zeros(3), Rotation.from_euler('x', 1.).as_quat())
        sample = InputSample((target, self.actual[1]), np.zeros((2, 7)), True)
        with self.assertRaisesRegex(ValueError, 'EEF target'):
            prepare_tracking_sample(sample, self.actual, .008, None,
                                    guarded=True, max_distance=.15)

    def test_b_clears_reference_without_inventing_rotation(self):
        gov = ArmOrientationReference()
        target = Pose(np.zeros(3), Rotation.from_euler('y', 1.).as_quat())
        sample = InputSample((target, target), np.zeros((2, 7)), True)
        prepare_tracking_sample(sample, self.actual, .008, gov, guarded=True, max_distance=.15)
        stopped = InputSample(self.actual, np.zeros((2, 7)), False, events=EVENT_B, calibrated=False)
        result, _ = prepare_tracking_sample(stopped, self.actual, .008, gov,
                                            guarded=True, max_distance=.15)
        np.testing.assert_array_equal(result.targets[0].quaternion, self.actual[0].quaternion)
        self.assertEqual(gov.limited, (False, False))


class ArmDynamicBoundTests(unittest.TestCase):
    def setUp(self):
        import mink
        self.mink = mink
        self.limit = ArmCommandContinuity(mink, 14, np.arange(14))

    def test_acceleration_and_jerk_bound_command_reversals(self):
        dt = .008
        prior_a = np.zeros(14)
        for desired in [np.full(14, .5)] * 100 + [np.full(14, -.5)] * 100:
            self.limit.prepare(None, dt, [], (False, False))
            velocity = np.clip(desired, self.limit.lower, self.limit.upper)
            accel = (velocity - self.limit.velocity) / dt
            self.assertLessEqual(np.max(np.abs(accel)), 4. + 1e-8)
            self.assertLessEqual(np.max(np.abs(accel-prior_a))/dt, 80. + 1e-6)
            self.limit.accept(velocity, dt)
            prior_a = accel

    def test_velocity_saturation_brakes_acceleration_before_cap(self):
        limit, dt = self.limit, .008
        class VelocityLimit:
            def compute_qp_inequalities(inner, configuration, dt):
                return self.mink.Constraint(G=np.vstack((np.eye(14), -np.eye(14))),
                                            h=np.full(28, .5 * dt))
        for desired in [.5] * 150 + [-.5] * 150:
            limit.prepare(None, dt, [VelocityLimit()], (False, False))
            velocity = np.clip(np.full(14, desired), limit.lower, limit.upper)
            self.assertLessEqual(np.max(np.abs(velocity)), .5 + 1e-10)
            self.assertFalse(limit.jerk_relaxed.any())
            self.assertFalse(limit.acceleration_relaxed.any())
            limit.accept(velocity, dt)

    def test_position_boundary_is_reached_without_a_hard_stop(self):
        for sign in (-1., 1.):
            limit, dt = self.limit, .008
            limit.reset()
            position = np.zeros(14)
            lower = np.full(14, -.12 if sign < 0 else -1.)
            upper = np.full(14, .12 if sign > 0 else 1.)
            class PositionLimit:
                def compute_qp_inequalities(inner, configuration, dt):
                    return self.mink.Constraint(G=np.vstack((np.eye(14), -np.eye(14))),
                                                h=np.r_[upper-position, position-lower])
            for _ in range(160):
                limit.prepare(None, dt, [PositionLimit()], (False, False))
                velocity = np.clip(np.full(14, sign * .5), limit.lower, limit.upper)
                self.assertFalse(limit.acceleration_relaxed.any())
                self.assertFalse(limit.jerk_relaxed.any())
                position += velocity * dt
                self.assertTrue(np.all(position <= upper + 1e-10))
                self.assertTrue(np.all(position >= lower - 1e-10))
                limit.accept(velocity, dt)
            self.assertGreater(float(np.min(sign * position)), .119)
            self.assertLess(float(np.max(np.abs(limit.velocity))), 1e-3)

    def test_inward_feedback_bound_has_safe_feasible_degradation(self):
        limit = self.limit
        limit.velocity[:] = .5
        class FeedbackBound:
            def compute_qp_inequalities(inner, configuration, dt):
                return self.mink.Constraint(G=np.vstack((np.eye(14), -np.eye(14))),
                                            h=np.r_[np.zeros(14), np.ones(14)])
        limit.prepare(None, .008, [FeedbackBound()], (False, False))
        self.assertTrue(limit.acceleration_relaxed.all())
        self.assertTrue(np.all(limit.lower <= limit.upper))
        self.assertTrue(np.all(limit.upper <= 0.))
        self.assertTrue(np.all(limit.lower >= -1e-10))

    def test_released_arm_zero_is_compatible_with_freezing(self):
        limit = self.limit
        limit.velocity[:] = .4
        limit.stop_side(0)
        limit.prepare(None, .008, [], (True, False))
        np.testing.assert_array_equal(limit.lower[:7], np.zeros(7))
        np.testing.assert_array_equal(limit.upper[:7], np.zeros(7))
        self.assertFalse(limit.acceleration_relaxed[:7].any())


class ArmElapsedTimeTests(unittest.TestCase):
    def test_slow_loop_uses_elapsed_time_and_does_not_scale_motion_down(self):
        # Equal wall time at 125 and 62.5 Hz integrates the same bounded speed.
        for cycle in (.008, .016):
            steps = round(1. / cycle)
            distance = sum(.5 * arm_control_timestep(.008, cycle) for _ in range(steps))
            self.assertAlmostEqual(distance, .5 * steps * cycle, places=12)

    def test_stall_cannot_create_a_large_catchup_step(self):
        self.assertEqual(arm_control_timestep(.008, .2), .04)
        self.assertEqual(arm_control_timestep(.05, .2), .05)
        for invalid in (0., -.01, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                arm_control_timestep(.008, invalid)


class ArmWristSpeedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from teleop.controllers.MINK.mink_player import MinkRobot
        cls.robot = MinkRobot("t1", motion_profile="direct", max_velocity=.5, max_wrist_velocity=1.5)

    def test_wrist_cap_is_separate_and_feedback_lead_stays_bounded(self):
        r = self.robot
        expected = np.tile([.5, .5, .5, .5, 1.5, 1.5, 1.5], 2)
        np.testing.assert_array_equal([r.joint_velocity_limits[n] for n in r.joint_names], expected)
        np.testing.assert_allclose(r.arm_reference_limit.max_lead_rad,
                                   np.minimum(.12, .2 * expected))

    def test_variable_period_continues_from_accepted_command_with_lagging_feedback(self):
        r = self.robot
        r.reset()
        initial = r.configuration.q.copy()
        initial[r.qids[[5, 6, 12, 13]]] = 0.
        r.configuration.update(initial)
        poses = r.poses()
        reference = initial[r.qids].copy()
        axis = r.configuration.data.xaxis[r.model.dof_jntid[r._arm_dofs[1][4]]].copy()
        target = Pose(poses[1].position.copy(),
                      (Rotation.from_rotvec(-.6 * axis) * Rotation.from_quat(poses[1].quaternion)).as_quat())
        measured = initial.copy()
        old_velocity = np.zeros(14)
        old_acceleration = np.zeros(14)
        caps = np.array([r.joint_velocity_limits[n] for n in r.joint_names])
        for i in range(260):
            dt = arm_control_timestep(.008, (.008, .012, .016)[i % 3])
            r.configuration.update(measured)
            previous = reference.copy()
            r.step((poses[0], target), dt, hand_enabled=(False, True), arm_reference=previous)
            reference = r.configuration.q[r.qids].copy()
            velocity = (reference - previous) / dt
            acceleration = (velocity - old_velocity) / dt
            jerk = (acceleration - old_acceleration) / dt
            np.testing.assert_array_equal(reference[:7], initial[r.qids[:7]])
            np.testing.assert_allclose(velocity, r.data.qvel[r.dids], atol=1e-10)
            self.assertLessEqual(np.max(np.abs(velocity) - caps), 1e-8)
            self.assertLessEqual(np.max(np.abs(acceleration)), 4. + 1e-6)
            self.assertLessEqual(np.max(np.abs(jerk)), 80. + 1e-4)
            self.assertFalse(r.arm_continuity.acceleration_relaxed.any())
            self.assertFalse(r.arm_continuity.jerk_relaxed.any())
            self.assertTrue(np.all(np.abs(reference - measured[r.qids]) <=
                                   r.arm_reference_limit.max_lead_rad + 1e-8))
            measured[r.qids] += (1. - np.exp(-dt/.04)) * (reference - measured[r.qids])
            old_velocity, old_acceleration = velocity, acceleration
        np.testing.assert_allclose(np.delete(reference - initial[r.qids], 11), 0., atol=1e-10)
        self.assertAlmostEqual(reference[11] - initial[r.qids[11]], -.6, delta=.009)


if __name__ == '__main__':
    unittest.main()
