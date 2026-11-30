"""Body-facing intentions: genuine history, circular headings and XY feasibility."""
import math
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.coordinated_facing import (
    FacingAssist, SOURCE_NONE, SOURCE_ORIENTATION, SOURCE_POSITION,
    project_working_cone,
)
from teleop.controllers.MINK.tests.fixtures import make_robot
from teleop.trajectory import Pose


DT = .03


def poses(forward=(0., 0.), bearings=(34., -34.), positions=None):
    if positions is None:
        a = np.radians(bearings)
        positions = np.c_[.5*np.cos(a), .5*np.sin(a), np.ones(2)]
    return tuple(Pose(np.asarray(p, dtype=float),
        Rotation.from_euler('z', float(yaw)+90., degrees=True).as_quat())
        for p, yaw in zip(positions, forward))


class FacingAssistTests(unittest.TestCase):
    def setUp(self):
        self.facing = FacingAssist()

    def update(self, target, *, xy=(0., 0.), yaw=0., enabled=(True, True),
               dt=DT, intent=None):
        return self.facing.update(target, xy, yaw, enabled, dt,
                                  position_intent=intent)

    def hold(self, target, frames=6, **kwargs):
        out = None
        for _ in range(frames):
            out = self.update(target, **kwargs)
        return out

    def shared_target(self, forward=(100., 100.)):
        return poses(forward=forward,
                     positions=[p.position+[0., .08, 0.] for p in poses()])

    def establish(self, target=None):
        self.update(poses())
        return self.hold(self.shared_target() if target is None else target)

    def test_actual_home_uses_physical_minus_y_axis_and_stays_still(self):
        actual = make_robot().poses()
        out = self.hold(actual)
        self.assertFalse(out.active)
        np.testing.assert_allclose(out.position_angles_deg, [33.642, -33.642], atol=.01)
        np.testing.assert_allclose(out.forward_angles_deg, [-3.48, 3.48], atol=.02)
        self.assertEqual(out.source, SOURCE_NONE)

    def test_static_abnormal_forward_and_position_never_establish_history(self):
        out = self.hold(poses(forward=(130., 140.), bearings=(100., 120.)), frames=20)
        self.assertFalse(out.active)
        self.assertEqual(out.yaw_velocity, 0.)
        np.testing.assert_array_equal(out.translation_velocity, [0., 0.])

    def test_common_sixty_degree_wrist_yaw_is_local(self):
        self.update(poses())
        out = self.hold(poses(forward=(60., 60.)))
        self.assertFalse(out.active)

    def test_common_in_place_large_wrist_yaw_is_local(self):
        self.update(poses())
        out = self.hold(poses(forward=(110., 110.)))
        self.assertFalse(out.active)
        self.assertEqual(out.yaw_velocity, 0.)

    def test_shared_large_yaw_needs_position_history_and_confirmation(self):
        self.update(poses())
        target = self.shared_target()
        for _ in range(3):
            self.assertFalse(self.update(target).active)
        out = self.update(target)
        self.assertTrue(out.active)
        self.assertEqual(out.source, SOURCE_ORIENTATION)
        self.assertGreater(out.yaw_velocity, 0.)
        self.assertAlmostEqual(self.facing.yaw_goal, math.radians(45.))

    def test_small_net_history_cannot_use_static_bad_pose(self):
        self.update(poses(forward=(100., 100.)))
        out = self.hold(poses(forward=(110., 110.)))
        self.assertFalse(out.active)

    def test_reversing_toward_front_does_not_claim_outward_turn(self):
        self.update(poses(forward=(130., 130.)))
        out = self.hold(poses(forward=(100., 100.)))
        self.assertFalse(out.active)

    def test_single_wrist_or_single_grip_never_establishes_orientation(self):
        self.update(poses())
        self.assertFalse(self.hold(poses(forward=(110., 0.))).active)
        self.facing.reset()
        self.update(poses(), enabled=(True, False))
        self.assertFalse(self.hold(poses(forward=(110., 110.)), enabled=(True, False)).active)

    def test_forward_axis_roll_preserves_actual_t1_forward_heading(self):
        actual = make_robot().poses()
        self.update(actual)
        rolled = []
        for p in actual:
            rotation = Rotation.from_quat(p.quaternion)
            physical_forward = -rotation.as_matrix()[:, 1]
            rolled.append(Pose(p.position.copy(),
                (Rotation.from_rotvec(physical_forward*math.radians(130.))*rotation).as_quat()))
        out = self.hold(rolled)
        self.assertFalse(out.active)
        np.testing.assert_allclose(out.forward_angles_deg, [-3.48, 3.48], atol=.02)

    def test_near_vertical_forward_cannot_create_artificial_yaw_history(self):
        self.update(poses())
        vertical = tuple(Pose(p.position.copy(),
            Rotation.from_euler('xz', [90., 150.], degrees=True).as_quat()) for p in poses())
        out = self.hold(vertical)
        self.assertFalse(out.active)
        self.assertTrue(np.isnan(out.forward_angles_deg).all())
        out = self.hold(poses(forward=(120., 120.)))
        self.assertFalse(out.active)

    def test_soft_orientation_needs_real_intended_position_stroke(self):
        self.update(poses())
        shifted = [p.position+[0., .08, 0.] for p in poses()]
        target = poses(forward=(65., 65.), positions=shifted)
        self.assertFalse(self.hold(target).active)
        out = self.hold(target, intent=(True, True))
        self.assertTrue(out.active)
        self.assertEqual(out.source, SOURCE_ORIENTATION)

    def test_position_seventy_six_and_forty_uses_common_displacement_history(self):
        self.update(poses())
        out = self.hold(poses(bearings=(76., 40.)))
        self.assertTrue(out.active)
        self.assertEqual(out.source, SOURCE_POSITION)
        self.assertGreater(out.yaw_velocity, 0.)

    def test_position_soft_boundary_requires_intent_and_common_net_displacement(self):
        self.update(poses())
        target = poses(bearings=(65., 40.))
        self.assertFalse(self.hold(target).active)
        out = self.hold(target, intent=(True, True))
        self.assertTrue(out.active)
        self.assertEqual(out.source, SOURCE_POSITION)

    def test_single_moving_position_cannot_establish_shared_history(self):
        self.update(poses())
        out = self.hold(poses(bearings=(110., -34.)), intent=(True, True))
        self.assertFalse(out.active)

    def test_position_span_above_one_hundred_fifty_is_diagnostic_conflict(self):
        self.update(poses())
        out = self.hold(poses(bearings=(80., -80.)), intent=(True, True))
        self.assertTrue(out.conflict)
        self.assertFalse(out.active)
        self.assertEqual(out.source, SOURCE_NONE)

    def test_actual_bad_pose_conflicting_wrist_yaw_cannot_override_position_direction(self):
        matrices = np.array([
            [[-.77135, .47014, -.42894], [-.63535, -.60781, .47634], [-.03677, .63995, .76754]],
            [[-.59905, .68480, -.41496], [-.80070, -.50906, .31582], [.00503, .52145, .85327]],
        ])
        points = np.array([[.08916, .01987, .88721], [-.16181, -.49444, .80103]])
        target = tuple(Pose(p, Rotation.from_matrix(m).as_quat()) for p, m in zip(points, matrices))
        self.update(poses())
        out = self.hold(target)
        self.assertTrue(out.active)
        self.assertEqual(out.source, SOURCE_POSITION)
        self.assertLess(out.yaw_velocity, 0.)
        self.assertGreater(np.linalg.norm(out.translation_velocity), .01)
        goal = self.facing.xy_goal
        heading = self.facing.yaw_goal
        forward = np.array([math.cos(heading), math.sin(heading)])
        left = np.array([-forward[1], forward[0]])
        delta = points[:, :2]-goal
        self.assertGreaterEqual(float(np.min(delta@forward)), .12-1e-9)
        self.assertTrue(np.all(abs(delta@left) <= math.tan(math.radians(75.))*(delta@forward)+1e-9))

    def test_static_confirmed_goal_does_not_accumulate_and_finishes(self):
        target = self.shared_target()
        self.establish(target)
        initial_goal = self.facing.yaw_goal
        yaw = 0.
        xy = np.zeros(2)
        active = True
        for _ in range(220):
            out = self.update(target, xy=xy, yaw=yaw)
            yaw += out.yaw_velocity*DT
            xy += out.translation_velocity*DT
            if out.active:
                self.assertAlmostEqual(self.facing.yaw_goal, initial_goal)
            active = out.active
        self.assertFalse(active)
        self.assertAlmostEqual(yaw, initial_goal, delta=math.radians(.51))

    def test_two_opposite_principal_yaw_signs_can_share_one_rear_sector(self):
        self.update(poses())
        for angle in np.linspace(0., 120., 20):
            out = self.update(poses(forward=(angle, -angle)))
        # Opposite motions are not common turn history, even though a geometric
        # 120-degree circular arc exists around the rear heading.
        self.assertFalse(out.active)
        self.facing.reset()
        self.update(poses(forward=(80., 120.)))
        out = self.hold(self.shared_target(forward=(120., -120.)))
        self.assertTrue(out.active)
        self.assertGreater(out.yaw_velocity, 0.)

    def test_blocked_base_does_not_flip_yaw_at_pi(self):
        self.update(poses())
        for angle in range(5, 191, 5):
            target = poses(forward=(angle-10., angle+10.),
                positions=[p.position+[0., .08+.002*angle, 0.] for p in poses()])
            out = self.hold(target, frames=4)
            if angle >= 90:
                self.assertTrue(out.active)
                self.assertGreater(out.yaw_velocity, 0.)
        self.assertGreater(self.facing.yaw_goal, math.radians(120.))

    def test_base_yaw_unwrap_and_stationary_input_finish_past_pi(self):
        self.update(poses(forward=(170., 170.), bearings=(170., 170.)), yaw=math.radians(170.))
        target = poses(forward=(-90., -90.), bearings=(-160., -160.))
        self.hold(target, yaw=math.radians(170.))
        self.assertTrue(self.facing.active)
        goal = self.facing.yaw_goal
        out = self.update(target, yaw=math.radians(-179.))
        self.assertTrue(out.active)
        self.assertAlmostEqual(self.facing.base_unwrapped, math.radians(181.))
        self.assertAlmostEqual(self.facing.yaw_goal, goal)
        self.assertGreater(out.yaw_velocity, 0.)

    def test_release_and_gap_clear_pending_and_active_history(self):
        target = self.shared_target()
        self.assertTrue(self.establish(target).active)
        self.assertFalse(self.update(target, enabled=(True, False)).active)
        self.assertFalse(self.hold(target).active)
        self.facing.reset()
        self.assertTrue(self.establish(target).active)
        self.assertFalse(self.update(target, dt=.19).active)
        self.assertFalse(self.hold(target).active)

    def test_explicit_reset_clears_pre_confirmation_history(self):
        self.update(poses())
        self.update(self.shared_target())
        self.facing.reset()
        self.assertFalse(self.hold(self.shared_target()).active)

    def test_old_translation_cannot_authorize_later_in_place_wrist_yaw(self):
        self.update(poses())
        translated = self.shared_target(forward=(0., 0.))
        self.assertFalse(self.hold(translated, frames=20).active)
        self.assertFalse(self.hold(self.shared_target(forward=(110., 110.))).active)

    def test_correlated_idle_noise_cannot_refresh_old_translation_for_pure_wrist_yaw(self):
        self.update(poses())
        translated = self.shared_target(forward=(0., 0.))
        self.update(translated)
        progress_time = self.facing.last_common_position_motion
        for i in range(50):
            # Both hands share this submillimetre tracking noise. Its total
            # travelled distance is large, but its net excursion stays small.
            noise = .0006*np.array([math.sin(i*.7), math.cos(i*.9), 0.])
            target = poses(forward=(110., 110.) if i >= 20 else (0., 0.),
                           positions=[p.position+noise for p in translated])
            self.assertFalse(self.update(target).active)
        self.assertEqual(self.facing.last_common_position_motion, progress_time)

    def test_slow_subthreshold_steps_establish_real_net_progress(self):
        self.update(poses())
        last_progress = -math.inf
        for i in range(1, 60):
            target = poses(forward=(110., 110.),
                           positions=[p.position+[0., .001*i, 0.] for p in poses()])
            out = self.update(target)
            if i > 3:
                self.assertGreaterEqual(self.facing.last_common_position_motion, last_progress)
            last_progress = self.facing.last_common_position_motion
        self.assertTrue(out.active)
        self.assertEqual(out.source, SOURCE_ORIENTATION)
        self.assertLessEqual(self.facing.elapsed-last_progress, .09)

    def test_front_translation_cannot_authorize_unrelated_shared_wrist_yaw(self):
        self.update(poses())
        target = poses(forward=(110., 110.),
                       positions=[p.position+[.08, 0., 0.] for p in poses()])
        self.assertFalse(self.hold(target).active)

    def test_side_translation_must_agree_with_wrist_yaw_direction(self):
        self.update(poses())
        target = poses(forward=(110., 110.),
                       positions=[p.position+[0., -.08, 0.] for p in poses()])
        self.assertFalse(self.hold(target).active)

    def test_fresh_side_motion_with_front_eef_positions_can_corroborate_turn(self):
        self.update(poses())
        out = self.hold(self.shared_target(forward=(110., 110.)))
        self.assertTrue(out.active)
        self.assertEqual(out.source, SOURCE_ORIENTATION)
        self.assertLess(float(np.max(abs(out.position_angles_deg))), 60.)
        self.assertGreater(out.yaw_velocity, 0.)

    def test_agreeing_position_and_orientation_keep_xy_assistance(self):
        self.update(poses())
        angles = np.radians([100., 120.])
        positions = np.c_[.14*np.cos(angles), .14*np.sin(angles), np.ones(2)]
        out = self.hold(poses(forward=(130., 140.), positions=positions))
        self.assertTrue(out.active)
        self.assertEqual(out.source, SOURCE_ORIENTATION)
        self.assertTrue(out.conflict)
        self.assertGreater(np.linalg.norm(out.translation_velocity), .001)

    def test_projection_is_nearest_on_simple_forward_boundary(self):
        points = np.array([[.4, .2], [.5, -.2]])
        projected = project_working_cone(points, 0., [.35, 0.])
        np.testing.assert_allclose(projected, [.28, 0.], atol=1e-10)
        np.testing.assert_allclose(project_working_cone(points, 0., [.1, 0.]), [.1, 0.])


if __name__ == '__main__':
    unittest.main()
