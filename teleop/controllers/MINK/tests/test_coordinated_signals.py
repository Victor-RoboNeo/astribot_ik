"""Intent measurements are tested without Mink, a robot model, or an SDK."""
import math
from types import SimpleNamespace
import unittest

import numpy as np

from teleop.controllers.MINK.coordinated_signals import CommonMotionAnalyzer, DEFAULT_SIGNAL_CONFIG


def yaw_quaternion(angle):
    return np.array([0., 0., math.sin(angle / 2), math.cos(angle / 2)])


def multiply_quaternions(left, right):
    return np.r_[left[3] * right[:3] + right[3] * left[:3]
                 + np.cross(left[:3], right[:3]),
                 left[3] * right[3] - np.dot(left[:3], right[:3])]


def poses(positions=None, yaws=(0., 0.), quaternions=None):
    if positions is None:
        positions = [[0., .3, 1.], [0., -.3, 1.]]
    if quaternions is None:
        quaternions = [yaw_quaternion(yaw) for yaw in yaws]
    return tuple(SimpleNamespace(position=np.asarray(position, dtype=float),
                                 quaternion=np.asarray(quaternion, dtype=float))
                 for position, quaternion in zip(positions, quaternions))


def shift(targets, offsets):
    return poses([p.position + offset for p, offset in zip(targets, offsets)],
                 quaternions=[p.quaternion.copy() for p in targets])


def orbit(targets, center, angle):
    cosine, sine = math.cos(angle), math.sin(angle)
    rotation = np.array([[cosine, -sine], [sine, cosine]])
    return poses([np.r_[center + rotation @ (target.position[:2] - center), target.position[2]]
                  for target in targets], quaternions=[p.quaternion for p in targets])


def unfiltered():
    return CommonMotionAnalyzer({key: 0. for key in (
        'signal_velocity_tau_s', 'signal_acceleration_tau_s', 'signal_jerk_tau_s',
        'signal_direction_tau_s')})


class CommonTranslationTests(unittest.TestCase):
    def test_same_trend_uses_slower_vector_without_inventing_baseline_yaw(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        result = analyzer.update(shift(start, [[.01, 0, 0], [.005, 0, 0]]), .05, base_xy=(0., 0.))
        np.testing.assert_allclose(result.common_velocity, [.1, 0, 0], atol=1e-12)
        self.assertTrue(result.aligned)
        self.assertTrue(result.both_moving)
        self.assertFalse(result.rotation_active)
        self.assertAlmostEqual(result.common_distance, .005)

    def test_nearby_directions_follow_slower_hand_direction(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        fast = np.array([math.cos(math.radians(20)), math.sin(math.radians(20)), 0]) * .01
        result = analyzer.update(shift(start, [fast, [.005, 0, 0]]), .05)
        np.testing.assert_allclose(result.common_velocity, [.1, 0, 0], atol=1e-12)
        self.assertTrue(result.aligned)

    def test_divergent_hands_keep_only_shared_axis_components(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        result = analyzer.update(shift(start, [[.005, .005, .002], [.0075, -.005, .004]]), .05)
        np.testing.assert_allclose(result.common_velocity, [.1, 0, .04], atol=1e-12)
        self.assertFalse(result.aligned)
        self.assertFalse(result.rotation_active)

    def test_single_moving_hand_has_no_common_translation_or_rotation(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        result = analyzer.update(shift(start, [[.01, 0, 0], [0, 0, 0]]), .05)
        np.testing.assert_array_equal(result.common_velocity, np.zeros(3))
        self.assertEqual(result.moving, (True, False))
        self.assertFalse(result.both_moving)
        self.assertFalse(result.rotation_active)

    def test_disabled_or_just_reenabled_hand_cannot_create_shared_intent(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        moved = shift(start, [[.01, 0, 0], [.01, 0, 0]])
        result = analyzer.update(moved, .05, (True, False))
        self.assertEqual(result.moving, (True, False))
        self.assertEqual(result.common_distance, 0.)
        jumped = shift(moved, [[.01, 0, 0], [.1, 0, 0]])
        result = analyzer.update(jumped, .05, (True, True))
        self.assertFalse(result.both_moving)
        np.testing.assert_array_equal(result.common_velocity, np.zeros(3))

    def test_reversal_starts_new_translation_episode(self):
        analyzer = unfiltered(); current = poses(); analyzer.reset(current)
        for _ in range(20):
            current = shift(current, [[.005, 0, 0], [.005, 0, 0]])
            result = analyzer.update(current, .05)
        self.assertAlmostEqual(result.common_distance, .1)
        current = shift(current, [[-.002, 0, 0], [-.002, 0, 0]])
        result = analyzer.update(current, .05)
        self.assertAlmostEqual(result.common_distance, .002)
        self.assertLess(result.common_displacement[0], 0)

    def test_episode_clears_after_idle_timeout(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        current = shift(start, [[.01, 0, 0], [.01, 0, 0]])
        analyzer.update(current, .05)
        for _ in range(11):
            result = analyzer.update(current, .05)
        self.assertAlmostEqual(result.common_distance, .01)
        self.assertFalse(result.both_moving)
        result = analyzer.update(current, .05)
        self.assertEqual(result.common_distance, 0.)


class CommonRotationTests(unittest.TestCase):
    def test_base_centered_orbit_with_fixed_wrist_orientation(self):
        center = (2., -1.)
        start = poses([[2.45, -.7, 1.], [2.4, -1.25, 1.]])
        analyzer = unfiltered(); analyzer.reset(start)
        result = analyzer.update(orbit(start, center, .025), .05, base_xy=center)
        self.assertTrue(result.rotation_active)
        self.assertEqual(result.yaw_source, 'base_orbit')
        self.assertAlmostEqual(result.common_yaw_velocity, .5)
        np.testing.assert_allclose(result.common_velocity, np.zeros(3), atol=1e-12)

    def test_base_orbit_and_small_translation_are_separated(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        current = shift(orbit(start, (0., 0.), .02), [[.001, .0005, 0.]] * 2)
        result = analyzer.update(current, .05, base_xy=(0., 0.))
        self.assertTrue(result.rotation_active)
        self.assertAlmostEqual(result.common_yaw_velocity, .4)
        np.testing.assert_allclose(result.common_velocity, [.02, .01, 0.], atol=1e-12)

    def test_wrist_rotation_counts_as_hand_motion_but_never_as_chassis_yaw(self):
        analyzer = unfiltered()
        roll = np.array([math.sin(.7), 0, 0, math.cos(.7)])
        analyzer.reset(poses(quaternions=[roll, roll]))
        rotated = multiply_quaternions(yaw_quaternion(.015), roll)
        result = analyzer.update(poses(quaternions=[rotated, rotated]), .05, base_xy=(0., 0.))
        self.assertEqual(result.moving, (True, True))
        self.assertEqual(result.yaw_source, 'none')
        self.assertFalse(result.rotation_active)
        self.assertEqual(result.common_yaw_distance, 0.)
        np.testing.assert_array_equal(result.common_velocity, np.zeros(3))

    def test_opposite_or_single_wrist_rotation_has_no_shared_yaw(self):
        for yaws in ((.02, -.02), (.02, 0)):
            with self.subTest(yaws=yaws):
                analyzer = unfiltered(); analyzer.reset(poses())
                result = analyzer.update(poses(yaws=yaws), .05, base_xy=(0., 0.))
                self.assertFalse(result.rotation_active)
                self.assertEqual(result.common_yaw_velocity, 0.)

    def test_quaternion_sign_flip_is_not_motion(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        current = poses(quaternions=[-target.quaternion for target in start])
        result = analyzer.update(current, .05)
        self.assertEqual(result.moving, (False, False))
        self.assertFalse(result.rotation_active)

    def test_pair_rotation_about_offset_hand_midpoint_does_not_turn_base(self):
        start = poses([[.45, .3, 1.], [.45, -.3, 1.]])
        moved = orbit(start, (.45, 0.), .03)
        analyzer = unfiltered(); analyzer.reset(start)
        result = analyzer.update(poses([p.position for p in moved], yaws=(.03, .03)),
                                 .05, base_xy=(0., 0.))
        self.assertTrue(result.both_moving)
        self.assertFalse(result.rotation_active)

    def test_straight_translation_with_wrist_twist_uses_slower_hand(self):
        start = poses([[.3, 0., 1.], [.5, 0., 1.]])
        for faster in (.006, .01):
            with self.subTest(faster=faster):
                analyzer = unfiltered(); analyzer.reset(start)
                current = poses([start[0].position + [0., .006, 0.],
                                 start[1].position + [0., faster, 0.]], yaws=(.02, .02))
                result = analyzer.update(current, .05, base_xy=(0., 0.))
                self.assertTrue(result.aligned)
                self.assertFalse(result.rotation_active)
                np.testing.assert_allclose(result.common_velocity, [0., .12, 0.], atol=1e-12)

    def test_hand_too_close_to_pivot_cannot_confirm_orbit(self):
        start = poses([[.05, 0., 1.], [.4, -.3, 1.]])
        analyzer = unfiltered(); analyzer.reset(start)
        result = analyzer.update(orbit(start, (0., 0.), .05), .05, base_xy=(0., 0.))
        self.assertTrue(result.both_moving)
        self.assertFalse(result.rotation_active)

    def test_orbit_angle_wrap_does_not_produce_a_full_turn_jump(self):
        def pair(angle):
            offset = np.array([math.cos(angle), math.sin(angle), 0]) * .3
            return poses([-offset + [0, 0, 1], offset + [0, 0, 1]])
        analyzer = unfiltered(); analyzer.reset(pair(math.pi - .01))
        result = analyzer.update(pair(-math.pi + .02), .05, base_xy=(0., 0.))
        self.assertAlmostEqual(result.common_yaw_velocity, .6)

    def test_reversed_orbit_starts_new_rotation_episode(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        center = (0., 0.)
        analyzer.update(orbit(start, center, .1), .05, base_xy=center)
        result = analyzer.update(orbit(start, center, .09), .05, base_xy=center)
        self.assertAlmostEqual(result.common_yaw_distance, .01)
        self.assertLess(result.common_yaw_displacement, 0)


class SignalFilteringTests(unittest.TestCase):
    def test_lowpass_has_consistent_response_at_different_frame_rates(self):
        results = []
        for dt in (.01, .02, .05):
            analyzer = CommonMotionAnalyzer(); start = poses(); analyzer.reset(start)
            for index in range(round(.3 / dt)):
                current = shift(start, [[.1 * (index + 1) * dt, 0, 0]] * 2)
                result = analyzer.update(current, dt)
            results.append(result)
        expected = .1 * (1 - math.exp(-.3 / DEFAULT_SIGNAL_CONFIG['signal_velocity_tau_s']))
        for result in results:
            self.assertAlmostEqual(result.common_velocity[0], expected, places=12)
            self.assertAlmostEqual(result.common_distance, .03, places=12)
            self.assertTrue(np.isfinite(result.common_acceleration).all())
            self.assertTrue(math.isfinite(result.common_jerk))

    def test_small_shared_alternating_noise_never_builds_an_episode(self):
        analyzer = CommonMotionAnalyzer(); start = poses(); analyzer.reset(start)
        for index in range(500):
            current = shift(start, [[.0001 * (-1) ** index, 0, 0]] * 2)
            result = analyzer.update(current, .02)
            self.assertEqual(result.common_distance, 0.)
            self.assertFalse(result.rotation_active)

    def test_jerk_detects_change_and_decays_during_steady_motion(self):
        analyzer = CommonMotionAnalyzer(); start = poses(); analyzer.reset(start)
        peak = 0.
        for index in range(200):
            current = shift(start, [[.1 * (index + 1) * .02, 0, 0]] * 2)
            result = analyzer.update(current, .02)
            peak = max(peak, result.common_jerk)
        self.assertGreater(peak, 1.)
        self.assertLess(result.common_jerk, .001)

    def test_first_update_anchors_and_reset_drops_episode_and_derivatives(self):
        analyzer = unfiltered(); start = poses()
        first = analyzer.update(start, .05)
        self.assertFalse(first.both_moving)
        moved = shift(start, [[.01, 0, 0]] * 2)
        analyzer.update(moved, .05)
        analyzer.reset(moved)
        result = analyzer.update(moved, .05)
        self.assertEqual(result.common_distance, 0.)
        self.assertEqual(result.common_jerk, 0.)
        np.testing.assert_array_equal(result.common_acceleration, np.zeros(3))


class SignalValidationTests(unittest.TestCase):
    def test_invalid_dt_raises_value_error(self):
        analyzer = CommonMotionAnalyzer()
        for dt in (0, -1, math.nan, math.inf, 'invalid', None, True):
            with self.subTest(dt=dt), self.assertRaises(ValueError):
                analyzer.update(poses(), dt)

    def test_invalid_target_does_not_consume_previous_anchor(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        invalid = poses([[math.nan, .3, 1], [0, -.3, 1]])
        with self.assertRaises(ValueError):
            analyzer.update(invalid, .05)
        result = analyzer.update(shift(start, [[.005, 0, 0]] * 2), .05)
        np.testing.assert_allclose(result.common_velocity, [.1, 0, 0])
        with self.assertRaises(ValueError):
            analyzer.reset(poses(quaternions=[[0, 0, 0, 0]] * 2))

    def test_config_supports_partial_parent_config_and_checks_ranges(self):
        analyzer = CommonMotionAnalyzer({'unrelated_policy_cost': 3,
                                         'signal_velocity_tau_s': .1})
        self.assertEqual(analyzer.cfg['signal_velocity_tau_s'], .1)
        for cfg in ({'signal_velocity_tau_s': -1}, {'signal_episode_idle_s': 0},
                    {'signal_alignment_angle_deg': 180}, {'signal_reverse_cosine': 1},
                    {'signal_min_baseline_m': math.nan}):
            with self.subTest(cfg=cfg), self.assertRaises(ValueError):
                CommonMotionAnalyzer(cfg)

    def test_inputs_and_results_do_not_share_mutable_internal_arrays(self):
        analyzer = unfiltered(); start = poses(); analyzer.reset(start)
        current = shift(start, [[.005, 0, 0]] * 2)
        originals = [(target.position.copy(), target.quaternion.copy()) for target in current]
        result = analyzer.update(current, .05)
        result.common_displacement[:] = 100
        for target, (position, quaternion) in zip(current, originals):
            np.testing.assert_array_equal(target.position, position)
            np.testing.assert_array_equal(target.quaternion, quaternion)
        subsequent = analyzer.update(current, .05)
        self.assertAlmostEqual(subsequent.common_distance, .005)


if __name__ == '__main__':
    unittest.main()
