"""Shared body allocation with the real T1 QP and accepted-command history."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from .fixtures import torso_position
from .test_coordinated_height import make_continuous_robot
from .test_coordinated_motion import translate, twist_wrists


DT = 1 / 30


def run_stroke(builder, enabled=(True, True)):
    robot = make_continuous_robot()
    start = robot.poses()
    initial_height = torso_position(robot)
    initial_base = robot.configuration.q[robot.base_qadr:robot.base_qadr+3].copy()
    base_peak = chest_xy_peak = 0.
    first_base_fraction = None
    columns = robot.motion_policy.diagnostic_columns
    for frame in range(180):
        u = min(frame / 90., 1.)
        fraction = u**3 * (10. - 15.*u + 6.*u*u)
        targets = builder(start, fraction)
        reference = robot.configuration.q[robot.reference_qids].copy()
        robot.step(targets, DT, enabled, joint_reference=reference)
        base = robot.configuration.q[robot.base_qadr:robot.base_qadr+3] - initial_base
        base_peak = max(base_peak, float(np.linalg.norm(base)))
        chest_xy_peak = max(chest_xy_peak, float(np.linalg.norm(
            torso_position(robot)[:2] - initial_height[:2])))
        active = robot.motion_policy.diagnostics[columns.index('base_active')]
        if active and first_base_fraction is None:
            first_base_fraction = fraction
    return dict(base=base.copy(), base_peak=base_peak,
                height=float(torso_position(robot)[2] - initial_height[2]),
                chest_xy_peak=chest_xy_peak, first_base_fraction=first_base_fraction,
                position_error=max(float(np.linalg.norm(actual.position-target.position))
                                   for actual, target in zip(robot.poses(), targets)),
                orientation_error=max(float((Rotation.from_quat(target.quaternion)
                    * Rotation.from_quat(actual.quaternion).inv()).magnitude())
                    for actual, target in zip(robot.poses(), targets)))


class SharedBodyPriorityTests(unittest.TestCase):
    def assert_tracks(self, result):
        self.assertLess(result['position_error'], .003)
        self.assertLess(result['orientation_error'], .02)
        self.assertLess(result['chest_xy_peak'], .002)

    def test_eight_cm_common_translation_prefers_base_but_single_stays_in_arm(self):
        shared = run_stroke(lambda start, s: translate(start, [[.08, 0., 0.]]*2, s))
        single = run_stroke(lambda start, s: translate(start,
                            [[.08, 0., 0.], [0., 0., 0.]], s))
        # More than half the complete stroke reaches the base, even though
        # the initial small displacement remains an arm operation.
        self.assertGreater(shared['base'][0], .04)
        self.assertLess(shared['base'][0], .08)
        self.assertLess(.08*shared['first_base_fraction'], .035)
        self.assertLess(single['base_peak'], 1e-8)
        self.assert_tracks(shared)
        self.assert_tracks(single)

    def test_common_descent_prefers_height_only_waist_and_single_stays_in_arm(self):
        shared = run_stroke(lambda start, s: translate(start, [[0., 0., -.10]]*2, s))
        single = run_stroke(lambda start, s: translate(start,
                            [[0., 0., -.10], [0., 0., 0.]], s), (True, False))
        self.assertLess(shared['height'], -.085)
        self.assertGreater(shared['height'], -.10)
        self.assertLess(shared['base_peak'], 1e-8)
        self.assertLess(abs(single['height']), .001)
        self.assertLess(single['base_peak'], 1e-8)
        self.assert_tracks(shared)
        self.assert_tracks(single)

    def test_diagonal_shared_descent_does_not_compete_with_base_stop(self):
        # This slope belongs to both the planar and vertical intent bands.
        # Height priority must not add a conflicting base XY equality.
        result = run_stroke(lambda start, s: translate(start, [[.06, 0., -.10]]*2, s))
        self.assertLess(result['height'], -.08)
        self.assertLess(result['base_peak'], 1e-8)
        self.assert_tracks(result)

    def test_rate_limited_waist_stops_requesting_descent_after_hands_reverse(self):
        # Model a waist unable to execute the preceding descent. Feed the
        # allocation layer moving targets while keeping the chest at its
        # initial height, then reverse both hands before they reach Home.
        robot = make_continuous_robot()
        policy = robot.motion_policy
        start = robot.poses()
        actual = np.stack([pose.position for pose in start])
        enabled = np.ones(2, dtype=bool)
        downward = []
        upward = []
        stationary = []
        for frame in range(105):
            offset = -.10*min(frame/45., 1.) if frame < 55 else -.10+.002*min(frame-55, 19)
            targets = translate(start, [[0., 0., offset]]*2, 1.)
            positions = np.stack([pose.position for pose in targets])
            policy.history.update(targets, actual, enabled, DT)
            common = np.mean(policy.history.linear, axis=0)
            velocity = policy._vertical_velocity(positions, actual, common, enabled,
                                                  False, positions-actual)
            if velocity is not None:
                if 30 <= frame < 45:
                    downward.append(float(velocity[2]))
                if 65 <= frame < 75:
                    upward.append(float(velocity[2]))
                if frame >= 95:
                    stationary.append(float(velocity[2]))
        self.assertTrue(downward)
        self.assertLess(max(downward), 0.)
        self.assertTrue(upward)
        self.assertGreaterEqual(min(upward), 0.)
        # Once the hands stop, the remaining final height is still pursued.
        self.assertTrue(stationary)
        self.assertLess(max(stationary), 0.)

    def test_small_common_wrist_arcs_do_not_inherit_translation_priority(self):
        result = run_stroke(lambda start, s: twist_wrists(start, (1., 1.), s, forward=.03))
        self.assertLess(result['base_peak'], 1e-8)
        self.assertLess(abs(result['height']), .001)
        self.assert_tracks(result)

    def test_three_cm_common_translation_without_wrist_turn_engages_base(self):
        result = run_stroke(lambda start, s: translate(start, [[.03, 0., 0.]]*2, s))
        self.assertGreater(result['base'][0], .001)
        self.assertLess(result['base'][0], .03)
        self.assertIsNotNone(result['first_base_fraction'])
        self.assertLess(.03*result['first_base_fraction'], .03)
        self.assert_tracks(result)

    def test_two_cm_common_translation_remains_a_local_arm_operation(self):
        result = run_stroke(lambda start, s: translate(start, [[.02, 0., 0.]]*2, s))
        self.assertLess(result['base_peak'], 1e-8)
        self.assertLess(abs(result['height']), .001)
        self.assert_tracks(result)


if __name__ == '__main__':
    unittest.main()
