"""Geometric reach checks; these run headless against the real Astribot model."""
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.coordinated_reach import DirectionalReachProbe
from teleop.controllers.MINK.mink_player import pose_to_se3
from teleop.controllers.MINK.tests.fixtures import make_robot
from teleop.trajectory import Pose


class DirectionalReachTests(unittest.TestCase):
    def test_measured_ratio_distinguishes_large_target_from_actual_arm_motion(self):
        r = make_robot(); p = DirectionalReachProbe(r)
        start = r.poses(); q0 = r.configuration.q.copy()
        q = q0.copy(); q[r.qids[0]] += .04
        r.configuration.update(q)
        actual = r.poses()[0]
        angular = (Rotation.from_quat(actual.quaternion)
                   * Rotation.from_quat(start[0].quaternion).inv()).as_rotvec()
        target = Pose(start[0].position+2.*(actual.position-start[0].position),
            (Rotation.from_rotvec(2.*angular)
             * Rotation.from_quat(start[0].quaternion)).as_quat())
        requested = p.evaluate((target, start[1]), sides=(0,))[0]
        self.assertGreater(requested, 0.)
        self.assertAlmostEqual(p.current_ratios[0], requested/2., places=8)
        self.assertAlmostEqual(float(np.linalg.norm(p.directions[0])), 1.)
        self.assertEqual(p.current_ratios[1], 0.)
        calls = p.solve_calls
        r.configuration.update(q0)
        p.evaluate((target, start[1]), sides=(0,))
        self.assertEqual(p.solve_calls, calls)
        self.assertAlmostEqual(p.current_ratios[0], 0., places=10)
        p.evaluate((target, start[1]), sides=())
        np.testing.assert_array_equal(p.current_ratios, [0., 0.])
        np.testing.assert_array_equal(p.directions, np.zeros((2, 6)))
        p.reset(q0)
        np.testing.assert_array_equal(p.current_ratios, [0., 0.])

    def test_zero_and_single_side_probe_preserve_robot_state_and_targets(self):
        r = make_robot()
        start = r.poses()
        for task, pose in zip(r.tasks, start):
            task.set_target(pose_to_se3(pose, r.mink))
        before_q = r.configuration.q.copy()
        before_errors = [task.compute_error(r.configuration).copy() for task in r.tasks]
        p = DirectionalReachProbe(r)
        np.testing.assert_array_equal(p.evaluate(start), [0., 0.])
        self.assertEqual(p.solve_calls, 0)
        targets = (Pose(start[0].position+[.04, 0., 0.], start[0].quaternion), start[1])
        ratios = p.evaluate(targets, sides=(0,))
        self.assertGreater(ratios[0], 0.)
        self.assertEqual(ratios[1], 0.)
        self.assertEqual(p.statuses[1], 'at-reference')
        self.assertTrue(np.isfinite(p.residuals).all())
        self.assertGreater(p.boundaries[0], .04)
        np.testing.assert_array_equal(r.configuration.q, before_q)
        for task, error in zip(r.tasks, before_errors):
            np.testing.assert_array_equal(task.compute_error(r.configuration), error)

    def test_cache_is_rigid_body_invariant_and_direction_sensitive(self):
        r = make_robot(); p = DirectionalReachProbe(r)
        start = r.poses()
        torso = r.configuration.get_transform_frame_to_world(
            'astribot_torso_link_4', 'body').rotation().as_matrix()
        targets = tuple(Pose(x.position+torso@np.array([.04, 0., 0.]), x.quaternion) for x in start)
        ratios = p.evaluate(targets); calls = p.solve_calls
        q = r.configuration.q.copy()
        q[r.base_qadr:r.base_qadr+2] += [.2, -.1]
        quat = q[r.base_qadr+3:r.base_qadr+7]
        rotated = (Rotation.from_rotvec([0., 0., .4])
                   * Rotation.from_quat(quat[[1, 2, 3, 0]])).as_quat()
        q[r.base_qadr+3:r.base_qadr+7] = rotated[[3, 0, 1, 2]]
        r.configuration.update(q)
        moved = r.poses()
        torso = r.configuration.get_transform_frame_to_world(
            'astribot_torso_link_4', 'body').rotation().as_matrix()
        targets = tuple(Pose(x.position+torso@np.array([.04, 0., 0.]), x.quaternion) for x in moved)
        np.testing.assert_allclose(p.evaluate(targets), ratios, atol=1e-9)
        self.assertEqual(p.solve_calls, calls)
        sideways = tuple(Pose(x.position+torso@np.array([0., .04, 0.]), x.quaternion) for x in moved)
        p.evaluate(sideways)
        self.assertGreater(p.solve_calls, calls)

    def test_unresolved_boundary_cannot_allocate_body_and_is_retried(self):
        r = make_robot()
        p = r.motion_policy.reach
        start = r.poses()
        distance = r.motion_policy.cfg['base_translation_min_m'] + .015
        targets = (Pose(start[0].position+[0., distance, 0.], start[0].quaternion), start[1])
        real_boundary = p._boundary
        bad = (p.cfg['reach_position_tolerance_m'], .023, 'unresolved-at-reference')
        with patch.object(p, '_boundary', side_effect=[bad, real_boundary(
                0, r.configuration.q, p._pose(r.configuration.get_transform_frame_to_world('arm_left_tool', 'site')),
                r.configuration.get_transform_frame_to_world('astribot_torso_link_4', 'body').rotation().as_matrix(),
                np.array([0., 1., 0., 0., 0., 0.]))]):
            for _ in range(6):
                r.step(targets, 1/30, (True, False))
                self.assertEqual(p.ratios[0], 0.)
                self.assertFalse(p.reliable[0])
                self.assertFalse(r.motion_policy.held[0])
                self.assertLess(np.max(np.abs(r.data.qvel[r.base_dids])), 1e-8)
                self.assertLess(np.max(np.abs(r.data.qvel[r.torso_dids])), 1e-8)
            r.step(targets, 1/30, (True, False))
            self.assertEqual(p.statuses[0], 'local-ik-boundary')
            self.assertTrue(p.reliable[0])

    def test_boundary_matches_independent_arm_only_tracking(self):
        r = make_robot(); p = DirectionalReachProbe(r)
        start = r.poses()
        targets = (Pose(start[0].position+[.04, 0., 0.], start[0].quaternion), start[1])
        p.evaluate(targets, sides=(0,))
        boundary = p.boundaries[0]
        self.assertIn(p.statuses[0], ('local-ik-boundary', 'numerical-failure'))
        # Independent standard Mink tracking with the body frozen checks that
        # the measured ray boundary distinguishes an interior/exterior target.
        def track(distance):
            configuration = r.mink.Configuration(r.model, r.configuration.q.copy())
            task = r.mink.FrameTask('arm_left_tool', 'site', position_cost=1.,
                                    orientation_cost=.15, lm_damping=1e-5)
            task.set_target(pose_to_se3(Pose(start[0].position+[distance, 0., 0.],
                                           start[0].quaternion), r.mink))
            freeze = r.mink.DofFreezingTask(r.model, dof_indices=sorted(
                set(range(r.model.nv))-set(r.dids[:7])))
            limit = r.mink.ConfigurationLimit(r.model, gain=1.)
            for _ in range(100):
                v = r.mink.solve_ik(configuration, [task], 1., 'daqp',
                                     limits=[limit], constraints=[freeze])
                largest = float(np.max(np.abs(v[r.dids[:7]])))
                q = configuration.q.copy()
                r.mj.mj_integratePos(r.model, q, v*min(1., .1/max(largest, 1e-12)), 1.)
                configuration.update(q)
            error = task.compute_error(configuration)
            return float(np.hypot(np.linalg.norm(error[:3]), .15*np.linalg.norm(error[3:])))
        self.assertLess(track(.75*boundary), .003)
        self.assertGreater(track(1.2*boundary), .003)
        # Pure orientation remains a well-defined finite ray rather than a
        # divide-by-zero special case.
        rotated = (Rotation.from_rotvec([0., 0., .1])
                   * Rotation.from_quat(start[0].quaternion)).as_quat()
        ratio = p.evaluate((Pose(start[0].position, rotated), start[1]), sides=(0,))[0]
        self.assertTrue(np.isfinite(ratio))
        self.assertGreater(ratio, 0.)


if __name__ == '__main__':
    unittest.main()
