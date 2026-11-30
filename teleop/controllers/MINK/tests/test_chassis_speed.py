"""Native omni speed bounds use actual T1 wheel servos and world/body frames."""
from contextlib import contextmanager
import unittest

import numpy as np

from teleop.controllers.MINK.chassis_rate import ChassisRateLimit
from teleop.controllers.MINK.chassis_speed import NativeChassisSpeedLimit
from teleop.controllers.MINK.mink_player import MinkRobot


OMNI = {'wheel_radius': .078, 'half_wheelbase': .216, 'half_track': .214}


@contextmanager
def changed_row(model, name, index, value):
    array = getattr(model, name)
    previous = array[index].copy()
    array[index] = value
    try:
        yield
    finally:
        array[index] = previous


class NativeChassisSpeedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = MinkRobot('t1', with_base=True, with_torso=True,
                              motion_profile='direct', limit_policy='urdf')
        cls.robot.chassis_ramp = ChassisRateLimit(cls.robot)

    def setUp(self):
        self.robot.configuration.update(self.robot.seed.copy())
        self.robot.chassis_ramp.reset(self.robot.seed.copy())
        self.limit = NativeChassisSpeedLimit(self.robot, OMNI)

    def assert_inside(self, velocity):
        controls = self.limit.control_matrix@velocity
        self.assertTrue(np.all(controls <= self.limit.control_bounds[:, 1]+1e-10))
        self.assertTrue(np.all(controls >= self.limit.control_bounds[:, 0]-1e-10))

    def test_matches_official_omni_mapping_and_actual_mjcf_servo_ranges(self):
        from simu_utils.chassis_kinematics import OmniChassisKinematics
        official = OmniChassisKinematics(**OMNI)
        np.testing.assert_allclose(self.limit.wheel_matrix, official._A, atol=1e-12)
        np.testing.assert_allclose(self.limit.control_bounds,
                                   np.tile([-6.2831, 6.2831], (4, 1)), atol=1e-12)
        np.testing.assert_allclose(self.limit.axis_limits,
                                   [.6930803282322187, .6930803282322187, 1.6118147168191133])
        self.assertEqual(self.limit.provenance['urdf_wheel_velocity_rad_s'], [20.]*4)

    def test_each_pure_axis_uses_the_native_limit_in_both_directions(self):
        for axis in range(3):
            for sign in (-1., 1.):
                request = np.eye(3)[axis]*self.limit.axis_limits[axis]*2.*sign
                result = self.limit.project_velocity(request)
                np.testing.assert_allclose(result, request/2.)
                self.assert_inside(result)
        np.testing.assert_array_equal(self.limit.project_velocity(np.zeros(3)), np.zeros(3))

    def test_mixed_twist_scales_all_components_together(self):
        request = self.limit.axis_limits.copy()
        result = self.limit.project_velocity(request)
        np.testing.assert_allclose(result, request/3.)
        self.assert_inside(result)
        other = np.array([-.9, .5, 2.])
        result = self.limit.project_velocity(other)
        np.testing.assert_allclose(result/other, np.full(3, result[0]/other[0]))
        self.assert_inside(result)

    def test_qp_uses_displacement_bounds_and_sdk_body_mapping(self):
        dt = .008
        configuration = self.robot.configuration
        J = self.robot.chassis_ramp.sdk_jacobian(configuration)
        body = self.limit.project_velocity([.8, .5, 1.7])
        velocity = J.T@body
        constraint = self.limit.compute_qp_inequalities(configuration, dt)
        np.testing.assert_allclose(constraint.G[:8]@velocity,
            np.r_[self.limit.control_matrix@body, -self.limit.control_matrix@body])
        self.assertTrue(np.all(constraint.G[:8]@(velocity*dt) <= constraint.h[:8]+1e-12))
        self.assertTrue(np.any(constraint.G[:8]@(velocity*dt*1.01) > constraint.h[:8]+1e-12))

    def test_world_yaw_ninety_degrees_rotates_xy_before_wheel_mapping(self):
        r = self.robot
        q = r.seed.copy()
        q[r.base_qadr+3:r.base_qadr+7] = [np.sqrt(.5), 0., 0., np.sqrt(.5)]
        r.configuration.update(q)
        world_y = np.zeros(r.model.nv)
        world_y[r.base_dids[1]] = .2
        constraint = self.limit.compute_qp_inequalities(r.configuration, .02)
        expected = self.limit.control_matrix@np.array([.2, 0., 0.])
        np.testing.assert_allclose(constraint.G[:8]@world_y, np.r_[expected, -expected], atol=1e-12)

    def test_asymmetric_native_controls_remain_asymmetric_in_projection(self):
        aid = self.limit.provenance['actuator_ids'][0]
        with changed_row(self.robot.model, 'actuator_ctrlrange', aid, [-2., 4.]):
            self.limit = NativeChassisSpeedLimit(self.robot, OMNI)
            positive = self.limit.project_velocity([1., 0., 0.])
            negative = self.limit.project_velocity([-1., 0., 0.])
            kt = self.limit.wheel_matrix[0, 0]
            self.assertAlmostEqual(positive[0], 4./kt)
            self.assertAlmostEqual(negative[0], -2./kt)
            self.assertAlmostEqual(self.limit.axis_limits[0], 2./kt)
            self.assert_inside(positive)
            self.assert_inside(negative)

    def test_transmission_gear_is_part_of_the_control_envelope(self):
        aid = self.limit.provenance['actuator_ids'][0]
        with changed_row(self.robot.model, 'actuator_gear', aid, [-2., 0., 0., 0., 0., 0.]):
            limit = NativeChassisSpeedLimit(self.robot, OMNI)
            np.testing.assert_allclose(limit.control_matrix[0], -2.*limit.wheel_matrix[0])
            np.testing.assert_allclose(limit.axis_limits, self.limit.axis_limits/2.)
            result = limit.project_velocity([1., .5, .8])
            self.assertTrue(np.all(np.abs(limit.control_matrix@result) <= 6.2831+1e-12))

    def test_rejects_non_velocity_or_unbounded_actuators(self):
        r = self.robot
        aid = self.limit.provenance['actuator_ids'][0]
        for field, value in [('actuator_biasprm', np.zeros(10)),
                             ('actuator_ctrllimited', 0),
                             ('actuator_ctrlrange', [1., 2.]),
                             ('actuator_gear', np.zeros(6))]:
            with self.subTest(field=field), changed_row(r.model, field, aid, value):
                with self.assertRaises(ValueError):
                    NativeChassisSpeedLimit(r, OMNI)

    def test_plan_stays_recursively_feasible_at_saturation_and_large_reversals(self):
        r, rate = self.robot, self.robot.chassis_ramp
        dt = .02
        # Begin exactly at a pure-X native speed boundary. A separate-axis
        # ramp would combine residual X with newly accelerating yaw outside it.
        rate.velocity[:] = [self.limit.axis_limits[0], 0., 0.]
        references = ([0., 0., self.limit.axis_limits[2]],
                      [-2., 1.5, -3.], [2., -1.5, 3.], [0., 0., 0.])
        for reference in references:
            for _ in range(180):
                previous, acceleration = rate.velocity.copy(), rate.last_acceleration.copy()
                body = self.limit.plan_velocity(r.configuration, dt, reference)
                self.assert_inside(body)
                new_acceleration = (body-previous)/dt
                self.assertTrue(np.all(np.abs(new_acceleration) <= rate.acceleration+1e-7))
                self.assertTrue(np.all(np.abs(new_acceleration-acceleration) <= rate.jerk*dt+1e-6))
                world_velocity = rate.sdk_jacobian(r.configuration).T@body
                constraint = self.limit.compute_qp_inequalities(r.configuration, dt)
                self.assertTrue(np.all(constraint.G@(world_velocity*dt) <= constraint.h+1e-8))
                rate.accept(r.configuration, world_velocity, dt)
        self.assertLess(np.max(np.abs(rate.velocity)), 1e-5)

    def test_partial_stops_share_the_global_stop_during_xy_yaw_switches(self):
        r, rate = self.robot, self.robot.chassis_ramp
        dt = .02
        rate.velocity[:] = [self.limit.axis_limits[0], 0., 0.]
        phases = (([1.5, -1., 2.], ()), ([1., .8, 0.], (2,)),
                  ([0., 0., -3.], (0, 1)), ([-1., 1., 0.], (2,)),
                  ([0., 0., 0.], ()))
        for reference, stopped in phases:
            for _ in range(140):
                previous, acceleration = rate.velocity.copy(), rate.last_acceleration.copy()
                stop = self.limit.plan_velocity(r.configuration, dt, np.zeros(3))
                body = self.limit.plan_velocity(r.configuration, dt, reference, stopped_axes=stopped)
                if stopped:
                    np.testing.assert_allclose(body[list(stopped)], stop[list(stopped)], atol=1e-9)
                self.assert_inside(body)
                new_acceleration = (body-previous)/dt
                self.assertTrue(np.all(np.abs(new_acceleration) <= rate.acceleration+1e-7))
                self.assertTrue(np.all(np.abs(new_acceleration-acceleration) <= rate.jerk*dt+1e-6))
                world = rate.sdk_jacobian(r.configuration).T@body
                bound = self.limit.compute_qp_inequalities(r.configuration, dt)
                self.assertTrue(np.all(bound.G@(world*dt) <= bound.h+1e-8))
                rate.accept(r.configuration, world, dt)
        self.assertLess(np.max(np.abs(rate.velocity)), 1e-5)

    def test_plan_does_not_silently_ignore_an_infeasible_history(self):
        self.robot.chassis_ramp.velocity[:] = [5., 0., 0.]
        with self.assertRaisesRegex(RuntimeError, 'no feasible velocity'):
            self.limit.plan_velocity(self.robot.configuration, .02, [0., 0., 0.])

    def test_rejects_invalid_geometry_twists_and_timesteps(self):
        for key in OMNI:
            with self.assertRaises(ValueError):
                NativeChassisSpeedLimit(self.robot, {**OMNI, key: 0.})
        for request in ([0., 1.], [0., float('nan'), 0.]):
            with self.assertRaises(ValueError):
                self.limit.project_velocity(request)
        for dt in (0., -1., float('nan')):
            with self.assertRaises(ValueError):
                self.limit.compute_qp_inequalities(self.robot.configuration, dt)


if __name__ == '__main__':
    unittest.main()
