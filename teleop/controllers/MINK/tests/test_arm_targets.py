"""Orientation reference tests; no SDK, ROS or robot connection is used."""
import math
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.arm_targets import ArmOrientationReference
from teleop.trajectory import Pose


def pose(angle=0.0, axis=(1.0, 0.0, 0.0), position=None):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    return Pose(
        np.zeros(3) if position is None else position,
        Rotation.from_rotvec(angle * axis).as_quat(),
    )


def distance(first, second):
    return float((
        Rotation.from_quat(first.quaternion).inv()
        * Rotation.from_quat(second.quaternion)
    ).magnitude())


class ArmOrientationReferenceTests(unittest.TestCase):
    def setUp(self):
        self.governor = ArmOrientationReference()
        self.home = (pose(), pose())

    def test_large_request_is_bounded_and_preserved(self):
        for angle in (math.pi / 2.0, math.pi):
            with self.subTest(angle=angle):
                self.governor.reset()
                targets = (pose(angle), pose(-angle, (0.0, 1.0, 0.0)))
                requested = [target.quaternion.copy() for target in targets]
                previous = self.home
                for _ in range(100):
                    result = self.governor.update(targets, self.home, .008)
                    for side in range(2):
                        self.assertLessEqual(distance(previous[side], result[side]), .012 + 1e-12)
                        self.assertLessEqual(distance(result[side], self.home[side]), .35 + 1e-12)
                        np.testing.assert_array_equal(targets[side].quaternion, requested[side])
                    previous = result
                np.testing.assert_allclose(self.governor.rotation_lag, [.35, .35], atol=1e-11)
                np.testing.assert_allclose(self.governor.requested_rotation_lag, [angle, angle], atol=1e-12)
                self.assertEqual(self.governor.limited, (True, True))
                self.assertEqual(self.governor.recovering, (False, False))

    def test_following_feedback_reaches_full_absolute_request(self):
        for angle in (math.pi / 2.0, math.pi):
            with self.subTest(angle=angle):
                self.governor.reset()
                targets = (pose(angle), pose(-angle, (0.0, 1.0, 0.0)))
                actual = self.home
                for _ in range(300):
                    result = self.governor.update(targets, actual, .01)
                    self.assertLessEqual(np.max(self.governor.rotation_lag), .35 + 1e-12)
                    actual = result
                for target, effective in zip(targets, result):
                    self.assertLess(distance(target, effective), 1e-12)
                self.assertEqual(self.governor.limited, (False, False))

    def test_variable_dt_obeys_angular_speed(self):
        targets = (pose(2.6, (1.0, 2.0, 3.0)), pose(-2.8))
        actual = self.home
        for dt in (.001, .02, .004, .08, .003, .045) * 20:
            result = self.governor.update(targets, actual, dt)
            for old, new in zip(actual, result):
                self.assertLessEqual(distance(old, new), 1.5 * dt + 1e-12)
            actual = result

    def test_reached_target_holds_exactly_without_recomputation_drift(self):
        targets = (pose(.12, (1.0, 2.0, 3.0)), pose(.17))
        result = self.governor.update(targets, self.home, .2)
        held = [item.quaternion.copy() for item in result]
        for _ in range(150):
            result = self.governor.update(targets, result, .008)
            for side in range(2):
                np.testing.assert_array_equal(result[side].quaternion, held[side])
        self.assertEqual(self.governor.limited, (False, False))

    def test_quaternion_sign_is_irrelevant_at_and_near_pi(self):
        for angle in (math.pi - 1e-10, math.pi):
            a, b = ArmOrientationReference(), ArmOrientationReference()
            first = pose(angle, (1.0, -2.0, 3.0))
            second = Pose(first.position, -first.quaternion)
            actual_a = self.home
            actual_b = tuple(Pose(p.position, -p.quaternion) for p in self.home)
            for _ in range(300):
                out_a = a.update((first, first), actual_a, .01)
                out_b = b.update((second, second), actual_b, .01)
                for side in range(2):
                    np.testing.assert_array_equal(out_a[side].quaternion, out_b[side].quaternion)
                actual_a, actual_b = out_a, out_b
        # The exact w=0 representation has two equivalent signs as well.
        first = Pose(np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]))
        a, b = ArmOrientationReference(), ArmOrientationReference()
        out_a = a.update((first, first), self.home, .008)
        out_b = b.update((Pose(first.position, -first.quaternion), first), self.home, .008)
        np.testing.assert_array_equal(out_a[0].quaternion, out_b[0].quaternion)

    def test_disabled_arm_is_passed_through_and_independent(self):
        targets = (pose(.8), pose(-1.2))
        result = self.governor.update(targets, self.home, .008, (False, True))
        self.assertIs(result[0], targets[0])
        self.assertEqual(self.governor.limited, (False, True))
        self.assertEqual(self.governor.recovering, (False, False))
        expected = ArmOrientationReference().update(targets, self.home, .008)
        np.testing.assert_array_equal(result[1].quaternion, expected[1].quaternion)
        np.testing.assert_allclose(self.governor.requested_rotation_lag, [.8, 1.2], atol=1e-12)

    def test_translation_and_input_arrays_are_untouched(self):
        positions = [np.array([8.0, -4.0, 3.0]), np.array([-9.0, 5.0, 7.0])]
        targets = (pose(2.0, position=positions[0]), pose(-2.0, position=positions[1]))
        original = [p.as_list() for p in targets]
        result = self.governor.update(targets, self.home, .008)
        for side in range(2):
            self.assertIs(result[side].position, positions[side])
            self.assertEqual(targets[side].as_list(), original[side])
        positions[0][:] += 100.0
        result = self.governor.update(targets, self.home, .008)
        self.assertIs(result[0].position, positions[0])
        np.testing.assert_array_equal(result[0].position, positions[0])

    def test_reset_starts_at_new_measurement(self):
        targets = (pose(2.0), pose(2.0))
        for _ in range(50):
            self.governor.update(targets, self.home, .008)
        self.governor.reset()
        self.assertEqual(self.governor.limited, (False, False))
        self.assertEqual(self.governor.recovering, (False, False))
        np.testing.assert_array_equal(self.governor.rotation_lag, np.zeros(2))
        actual = (pose(-1.0), pose(-.7))
        result = self.governor.update(targets, actual, .008)
        for new, measured in zip(result, actual):
            self.assertLessEqual(distance(new, measured), .012 + 1e-12)

    def test_release_and_reclutch_forget_old_reference(self):
        targets = (pose(2.0), pose(2.0))
        for _ in range(50):
            self.governor.update(targets, self.home, .008)
        result = self.governor.update(targets, self.home, .008, (False, True))
        self.assertIs(result[0], targets[0])
        actual = (pose(-1.0), pose())
        result = self.governor.update(targets, actual, .008)
        self.assertLessEqual(distance(result[0], actual[0]), .012 + 1e-12)
        self.assertLessEqual(distance(result[1], actual[1]), .35 + 1e-12)
        self.assertEqual(self.governor.recovering, (False, False))

    def test_feedback_outside_envelope_recovers_without_snap(self):
        targets = (pose(2.0), pose(2.0))
        previous = self.home
        for _ in range(50):
            previous = self.governor.update(targets, self.home, .008)
        actual = (pose(-1.2), pose(-1.2))
        old_lag = distance(previous[0], actual[0])
        recovery_frames = 0
        for _ in range(150):
            result = self.governor.update(targets, actual, .008)
            for old, new in zip(previous, result):
                self.assertLessEqual(distance(old, new), .012 + 1e-12)
            lag = distance(result[0], actual[0])
            if old_lag > .35 + 1e-12:
                self.assertEqual(self.governor.recovering, (True, True))
                self.assertLess(lag, old_lag)
                recovery_frames += 1
            else:
                self.assertLessEqual(lag, .35 + 1e-12)
            old_lag, previous = lag, result
        self.assertGreater(recovery_frames, 50)
        self.assertLessEqual(old_lag, .35 + 1e-12)
        self.assertEqual(self.governor.recovering, (False, False))
        np.testing.assert_allclose(self.governor.requested_rotation_lag, [2 * math.pi - 3.2] * 2, atol=1e-12)

    def test_target_reversals_and_repeated_large_rotations_are_continuous(self):
        previous = self.home
        for angle in np.r_[np.linspace(0.0, 4 * math.pi, 450),
                           np.linspace(4 * math.pi, -2 * math.pi, 600)]:
            target = pose(angle, (1.0, 2.0, -1.0))
            # Alternate the equivalent quaternion representation every frame.
            if int(angle * 100) % 2:
                target = Pose(target.position, -target.quaternion)
            result = self.governor.update((target, target), previous, .008)
            for old, new in zip(previous, result):
                self.assertLessEqual(distance(old, new), .012 + 1e-12)
            previous = result

    def test_large_dt_cannot_cross_lag_envelope(self):
        governor = ArmOrientationReference(max_lag=2.7)
        actual = (pose(), pose())
        first = (pose(2.69), pose(2.69))
        governor.update(first, actual, 10.0)
        # A shortest rotation from +2.69 to -2.69 crosses the forbidden
        # neighbourhood of pi, despite its end point being inside the ball.
        result = governor.update((pose(-2.69), pose(-2.69)), actual, 10.0)
        for item in result:
            self.assertLessEqual(distance(item, pose()), 2.7 + 1e-11)
            self.assertGreater(Rotation.from_quat(item.quaternion).as_rotvec()[0], 2.69)

    def test_invalid_configuration_and_inputs(self):
        for kwargs in ({"max_lag": 0.0}, {"max_lag": math.pi},
                       {"max_lag": math.nan}, {"max_velocity": 0.0},
                       {"max_velocity": math.inf}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                ArmOrientationReference(**kwargs)
        for dt in (0.0, -1.0, math.nan, math.inf):
            with self.subTest(dt=dt), self.assertRaisesRegex(ValueError, "dt"):
                self.governor.update(self.home, self.home, dt)
        for quaternion in ([0.0] * 4, [1.0] * 3, [math.nan, 0.0, 0.0, 1.0]):
            invalid = Pose(np.zeros(3), np.asarray(quaternion))
            with self.subTest(quaternion=quaternion), self.assertRaisesRegex(ValueError, "quaternion"):
                self.governor.update((invalid, pose()), self.home, .008)
        with self.assertRaisesRegex(ValueError, "two arms"):
            self.governor.update((pose(),), self.home, .008)


class JointConstrainedPoseReferenceTests(unittest.TestCase):
    def setUp(self):
        self.reference = ArmOrientationReference(joint_constrained=True)
        self.actual = (pose(), pose())

    def test_complete_pose_is_preserved_without_separate_rotation_filter(self):
        positions = (np.array([.34, -.27, 1.2]), np.array([-.11, .48, .92]))
        targets = (pose(1.7, (1., 2., -1.), positions[0]),
                   pose(-2.1, (2., -1., 3.), positions[1]))
        before = [p.as_list() for p in targets]
        result = self.reference.update(targets, self.actual, .008)
        for side in range(2):
            self.assertIs(result[side].position, positions[side])
            np.testing.assert_allclose(result[side].quaternion, targets[side].quaternion, atol=1e-15)
            self.assertLess(distance(result[side], targets[side]), 1e-15)
            self.assertEqual(targets[side].as_list(), before[side])
        self.assertEqual(self.reference.limited, (False, False))
        self.assertEqual(self.reference.recovering, (False, False))
        np.testing.assert_allclose(self.reference.rotation_lag,
                                   self.reference.requested_rotation_lag, atol=0.)

    def test_large_rotations_are_not_rate_filtered(self):
        for angle in (math.pi / 2., math.pi - 1e-8, math.pi):
            target = pose(angle, (1., -2., 3.))
            result = self.reference.update((target, target), self.actual, .001)
            self.assertAlmostEqual(distance(result[0], self.actual[0]), angle, places=12)
            self.assertLess(distance(result[0], target), 1e-15)
            self.assertEqual(self.reference.limited, (False, False))
            self.assertEqual(self.reference.recovering, (False, False))

    def test_disabled_and_reset_states_keep_no_old_pose_reference(self):
        targets = (pose(2.4), pose(-2.7))
        for enabled in ((True, True), (False, True), (False, False), (True, False)):
            result = self.reference.update(targets, self.actual, .008, enabled)
            self.assertEqual(self.reference._reference, [None, None])
            for side in range(2):
                self.assertLess(distance(result[side], targets[side]), 1e-15)
        self.reference.reset()
        self.assertEqual(self.reference._reference, [None, None])
        np.testing.assert_array_equal(self.reference.rotation_lag, np.zeros(2))
        np.testing.assert_array_equal(self.reference.requested_rotation_lag, np.zeros(2))
        self.assertEqual(self.reference.limited, (False, False))
        self.assertEqual(self.reference.recovering, (False, False))
        # The new request is independent of earlier rotation and measurement.
        target = pose(-1.1)
        result = self.reference.update((target, target), (pose(.6), pose(.9)), .008)
        self.assertLess(distance(result[0], target), 1e-15)

    def test_quaternion_sign_is_irrelevant_without_mutating_input(self):
        for angle in (2.8, math.pi):
            positive = pose(angle, (1., -2., 3.))
            negative = Pose(positive.position, -positive.quaternion)
            before = negative.quaternion.copy()
            result = self.reference.update((positive, negative), self.actual, .008)
            np.testing.assert_array_equal(result[0].quaternion, result[1].quaternion)
            np.testing.assert_array_equal(negative.quaternion, before)


if __name__ == "__main__":
    unittest.main()
