"""Verify workspace allocation with the real T1 model, without SDK clients."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from .test_coordinated_height import make_continuous_robot
from .test_coordinated_motion import DT, track, twist_wrists
from teleop.trajectory import Pose


def rear_trend(start, u, angle=np.deg2rad(110.)):
    turned = twist_wrists(start, (angle,)*2, u)
    return tuple(Pose(p.position + np.array([-.30, .65, 0.])*u,
                      p.quaternion.copy()) for p in turned)


class FacingIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.large = track(rear_trend,
                          ramp_steps=180, settle_steps=210)

    def test_shared_rearward_position_trend_requests_body_facing(self):
        result = self.large
        policy = result['robot'].motion_policy
        columns = policy.diagnostic_columns
        rows = np.asarray([row['diagnostics'] for row in result['records']])
        self.assertTrue(rows[:, columns.index('facing_assist')].any())
        self.assertGreater(result['base'][2], np.deg2rad(25.))
        self.assertLess(result['target_mutation'], 1e-12)
        self.assertLess(result['violation'], 1e-7)
        # This assistance is not an input circle and cannot feed the orbit fit.
        self.assertFalse(rows[:, columns.index('orbit_detected')].any())
        self.assertLess(np.max(abs(result['records'][-1]['torso_joints'])), 1e-7)

    def test_a_and_b_lifecycle_clear_confirmed_facing(self):
        policy = self.large['robot'].motion_policy
        for reset in (policy.cancel_elastic,
                      lambda: policy.sync_targets(self.large['targets'])):
            policy.facing.active = True
            policy.facing.yaw_goal = 1.
            policy.facing_follow = True
            policy.facing_follow_targets = tuple(
                (p.position.copy(), p.quaternion.copy()) for p in self.large['targets'])
            reset()
            self.assertFalse(policy.facing.active)
            self.assertIsNone(policy.facing.yaw_goal)
            self.assertFalse(policy.facing_follow)
            self.assertIsNone(policy.facing_follow_targets)

    def test_releasing_one_grip_cancels_new_assist_and_retains_world_targets(self):
        r = make_continuous_robot()
        start = r.poses()
        active_steps = 0
        for i in range(100):
            target = rear_trend(start, min(i/90., 1.), angle=np.deg2rad(100.))
            r.step(target, DT, (True, True),
                   joint_reference=r.configuration.q[r.reference_qids].copy())
            if r.motion_policy.facing.active:
                active_steps += 1
                # The primary solve must retain the ramp's yaw plan. A soft
                # yaw cost let wrist competition reverse it in physics tests.
                task = r.motion_policy.handoff_base_yaw
                np.testing.assert_allclose(r.data.qvel[task.ids], -task.error/DT,
                                           atol=1e-7)
        self.assertGreater(active_steps, 10)
        self.assertTrue(r.motion_policy.facing.active)
        snapshots = [np.asarray(p.as_list()).copy() for p in target]
        r.step(target, DT, (True, False),
               joint_reference=r.configuration.q[r.reference_qids].copy())
        self.assertFalse(r.motion_policy.facing.active)
        self.assertEqual(r.motion_policy.diagnostics[
            r.motion_policy.diagnostic_columns.index('facing_assist')], 0.)
        np.testing.assert_allclose([p.as_list() for p in target], snapshots)

    @staticmethod
    def _step_with_servo_lag(r, targets):
        """Keep the accepted reference and give measured FK a fresh servo lag."""
        reference = r.configuration.q[r.reference_qids].copy()
        measured = r.configuration.q.copy()
        # Recreate a small physical shoulder tracking error from this frame's
        # accepted pose. It must not accumulate into the command reference.
        measured[r.qids[0]] -= .04
        r.configuration.update(measured)
        actual = r.poses()
        r.step(targets, DT, (True, True), joint_reference=reference)
        return actual

    def _enter_confirmed_catchup(self):
        """Establish facing, then retain a real measured EEF tracking gap."""
        r = make_continuous_robot()
        policy, start = r.motion_policy, r.poses()
        observed_facing = False
        catchup_column = policy.diagnostic_columns.index('facing_position_catchup')
        for i in range(500):
            u = min(i / 180., 1.)
            fraction = u ** 3 * (10. - 15. * u + 6. * u * u)
            targets = rear_trend(start, fraction)
            if i < 180:
                r.step(targets, DT, (True, True),
                       joint_reference=r.configuration.q[r.reference_qids].copy())
                actual = r.poses()
            else:
                # With ideal servos the faster solver now reaches the target
                # before facing finishes, so no position catch-up is needed.
                actual = self._step_with_servo_lag(r, targets)
            observed_facing |= policy.facing.active
            if policy.diagnostics[catchup_column]:
                self.assertTrue(observed_facing)
                self.assertFalse(policy.facing.active)
                self.assertIsNotNone(policy.facing_follow_targets)
                actual_gap = np.linalg.norm(np.stack([
                    position-pose.position for (position, _), pose in
                    zip(policy.facing_follow_targets, actual)])[:, :2], axis=1)
                self.assertGreater(actual_gap.max(),
                                   policy.cfg['facing_finish_translation_m'])
                cached = tuple((position.copy(), quaternion.copy())
                               for position, quaternion in policy.facing_follow_targets)
                return r, cached
        self.fail('real rearward targets never reached confirmed position catch-up')

    def test_confirmed_catchup_ignores_noise_and_cancels_for_a_new_hand_request(self):
        r, cached = self._enter_confirmed_catchup()
        policy = r.motion_policy
        noise = tuple(Pose(p + np.array([0., .0002, 0.]), q.copy())
                      for p, q in cached)
        self._step_with_servo_lag(r, noise)
        self.assertTrue(policy.facing_follow)
        for actual, original in zip(policy.facing_follow_targets, cached):
            np.testing.assert_array_equal(actual[0], original[0])
            np.testing.assert_array_equal(actual[1], original[1])
        changed = (Pose(cached[0][0] + np.array([0., .02, 0.]), cached[0][1].copy()),
                   Pose(cached[1][0].copy(), cached[1][1].copy()))
        self._step_with_servo_lag(r, changed)
        self.assertFalse(policy.facing_follow)
        self.assertIsNone(policy.facing_follow_targets)
        self.assertEqual(policy.diagnostics[
            policy.diagnostic_columns.index('facing_position_catchup')], 0.)

    def test_new_wrist_rotation_cancels_confirmed_position_catchup(self):
        r, cached = self._enter_confirmed_catchup()
        policy = r.motion_policy
        rotated = (Rotation.from_rotvec([0., 0., np.deg2rad(2.)]) *
                   Rotation.from_quat(cached[0][1])).as_quat()
        targets = (Pose(cached[0][0].copy(), rotated),
                   Pose(cached[1][0].copy(), cached[1][1].copy()))
        self._step_with_servo_lag(r, targets)
        self.assertFalse(policy.facing_follow)
        self.assertIsNone(policy.facing_follow_targets)
        self.assertFalse(policy.facing.active)
        self.assertEqual(policy.diagnostics[
            policy.diagnostic_columns.index('facing_position_catchup')], 0.)

    def test_large_common_wrist_yaw_in_place_also_keeps_base_still(self):
        result = track(lambda start, u: twist_wrists(start, (np.deg2rad(110.),)*2, u))
        self.assertLess(np.max(abs(np.asarray([row['base'] for row in result['records']]))), 1e-8)

    def test_ordinary_sixty_degree_common_wrist_yaw_keeps_base_still(self):
        result = track(lambda start, u: twist_wrists(start, (np.pi/3,)*2, u))
        self.assertLess(np.max(abs(np.asarray([row['base'] for row in result['records']]))), 1e-8)

    def test_single_wrist_with_both_grips_held_cannot_establish_common_facing(self):
        result = track(lambda start, u: twist_wrists(start, (np.deg2rad(110.), 0.), u))
        self.assertLess(np.max(abs(np.asarray([row['base'] for row in result['records']]))), 1e-8)

    def test_door_handle_roll_about_each_physical_forward_axis_keeps_base_still(self):
        def turn(start, u):
            output = []
            for p in start:
                rotation = Rotation.from_quat(p.quaternion)
                axis = -rotation.as_matrix()[:, 1]
                output.append(Pose(p.position.copy(),
                    (Rotation.from_rotvec(axis*np.pi/2*u)*rotation).as_quat()))
            return tuple(output)
        result = track(turn)
        self.assertLess(np.max(abs(np.asarray([row['base'] for row in result['records']]))), 1e-8)


if __name__ == '__main__':
    unittest.main()
