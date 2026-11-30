"""Model-only checks for optional direct-arm soft temporal continuity."""
import gc
import inspect
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.arm_continuity import ArmCommandContinuity
from teleop.controllers.MINK.mink_player import MinkRobot, _arm_velocity_task
from teleop.trajectory import Pose


class SoftDynamicsUnitTests(unittest.TestCase):
    def test_default_profile_and_dynamic_bounds_are_unchanged(self):
        import mink
        self.assertEqual(inspect.signature(MinkRobot).parameters[
            "arm_dynamics_profile"].default, "bounded")
        history = ArmCommandContinuity(mink, 14, np.arange(14))
        self.assertTrue(history.enforced)
        dt = .008
        previous_acceleration = np.zeros(14)
        for desired in [.5] * 100 + [-.5] * 100:
            history.prepare(None, dt, [], (False, False))
            velocity = np.clip(np.full(14, desired), history.lower, history.upper)
            acceleration = (velocity - history.velocity) / dt
            self.assertLessEqual(np.max(np.abs(acceleration)), 4. + 1e-8)
            self.assertLessEqual(np.max(np.abs(acceleration - previous_acceleration)) / dt,
                                 80. + 1e-6)
            history.accept(velocity, dt)
            previous_acceleration = acceleration

    def test_invalid_and_nondirect_soft_profiles_fail_before_model_load(self):
        with self.assertRaisesRegex(ValueError, "unknown arm dynamics profile"):
            MinkRobot("not-a-robot", arm_dynamics_profile="invalid")
        for options in ({"with_base": True}, {"with_torso": True},
                        {"with_base": True, "with_torso": True,
                         "motion_profile": "coordinated"},
                        {"ik_backend": "other:solver"}):
            with self.subTest(options=options), self.assertRaisesRegex(
                    ValueError, "soft arm dynamics requires direct dual-arm MINK"):
                MinkRobot("not-a-robot", arm_dynamics_profile="soft", **options)

    def test_temporal_task_uses_previous_accepted_velocity_and_cost(self):
        import mink
        dofs = np.array([1, 3])
        task = _arm_velocity_task(mink, 5, dofs)
        previous = np.array([.8, -.6])
        task.prepare(previous, .008)
        previous[:] = 10.
        np.testing.assert_array_equal(task.previous_velocity, [.8, -.6])
        np.testing.assert_array_equal(task.cost, [.05, .05])
        np.testing.assert_allclose(task.compute_error(None), [-.0064, .0048])
        np.testing.assert_array_equal(task.compute_jacobian(None), np.eye(5)[dofs])
        task.prepare(np.array([-.2, .4]), .016)
        np.testing.assert_allclose(task.compute_error(None), [.0032, -.0064])



class BoundedDynamicsModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = MinkRobot("t1", motion_profile="direct", max_velocity=.5)

    @classmethod
    def tearDownClass(cls):
        del cls.robot
        gc.collect()

    def test_constructor_preserves_default_bounded_and_lead(self):
        r = self.robot
        self.assertEqual(r.arm_dynamics_profile, "bounded")
        self.assertTrue(r.arm_continuity.enforced)
        self.assertTrue(r.arm_reference_limit.enforced)
        self.assertIsNone(r.arm_temporal)
        self.assertIsNotNone(r.arm_position_limit)
        self.assertTrue(any(type(x).__name__ == "ConfigurationLimit" for x in r.limits))
        self.assertTrue(any(type(x).__name__ == "VelocityLimit" for x in r.limits))


class SoftDynamicsModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = MinkRobot("t1", motion_profile="direct", max_velocity=.5,
                              arm_velocity_profile="model", arm_dynamics_profile="soft")
        cls.home = cls.robot.configuration.q.copy()
        cls.home[cls.robot.qids] = [
            .133, -.566, -1.523, 1.822, -.556, 0., 0.,
            -.133, -.566, 1.523, 1.822, .556, 0., 0.,
        ]
        for i, value in enumerate([.26, -.52, .26, 0.], 1):
            cls.home[cls.robot.model.joint(f"astribot_torso_joint_{i}").qposadr[0]] = value

    @classmethod
    def tearDownClass(cls):
        del cls.robot
        gc.collect()

    def setUp(self):
        self.r = self.robot
        self.r.reset_arm_tracking()
        self.r.configuration.update(self.home)
        self.initial = self.r.poses()

    def limits(self):
        r = self.r
        r.arm_reference_limit.update(r.configuration.q)
        return [*r.limits, r.arm_reference_limit, r.arm_position_limit]

    def test_soft_retains_native_velocity_position_and_feedback_lead(self):
        r = self.r
        self.assertEqual(r.arm_dynamics_profile, "soft")
        self.assertFalse(r.arm_continuity.enforced)
        self.assertTrue(r.arm_reference_limit.enforced)
        self.assertIsNotNone(r.arm_position_limit)
        self.assertEqual(r.arm_velocity_profile, "model")
        np.testing.assert_allclose([r.joint_velocity_limits[n] for n in r.joint_names],
                                   np.tile([3., 3., 3., 5., 10., 5., 5.], 2))
        np.testing.assert_allclose(r.arm_reference_limit.max_lead_rad, .12)
        r.arm_continuity.prepare(r.configuration, .008, self.limits(), (False, False))
        caps = np.array([r.joint_velocity_limits[n] for n in r.joint_names])
        self.assertTrue(np.all(r.arm_continuity.upper <= caps + 1e-10))
        self.assertTrue(np.all(r.arm_continuity.lower >= -caps - 1e-10))

    def test_soft_reversal_is_not_trapped_in_the_four_eighty_box(self):
        r, dt = self.r, .008
        r.arm_continuity.velocity[:] = .8
        r.arm_continuity.acceleration[:] = 4.
        r.arm_continuity.prepare(r.configuration, dt, self.limits(), (False, False))
        reversal = np.full(14, -.8)
        self.assertTrue(np.all(reversal >= r.arm_continuity.lower))
        self.assertTrue(np.all(reversal <= r.arm_continuity.upper))
        self.assertGreater(np.max(np.abs((reversal - r.arm_continuity.velocity) / dt)), 4.)
        self.assertFalse(r.arm_continuity.acceleration_relaxed.any())
        self.assertFalse(r.arm_continuity.jerk_relaxed.any())

    def test_soft_position_boundary_and_held_side_still_apply(self):
        r, dt = self.r, .008
        q = r.configuration.q.copy()
        q[r.qids[7]] = r.arm_position_limit.upper[7] - .0004
        r.configuration.update(q)
        r.arm_continuity.prepare(r.configuration, dt, self.limits(), (True, False))
        np.testing.assert_array_equal(r.arm_continuity.lower[:7], 0.)
        np.testing.assert_array_equal(r.arm_continuity.upper[:7], 0.)
        self.assertLessEqual(r.arm_continuity.upper[7], .0004 / dt + 1e-10)

    def test_exact_wrist_rotation_does_not_recruit_shoulder_or_elbow(self):
        r, dt = self.r, .008
        reference = self.home[r.qids].copy()
        start = reference.copy()
        axis = r.configuration.data.xaxis[r.model.dof_jntid[r._arm_dofs[1][4]]].copy()
        pose = self.initial[1]
        target = Pose(pose.position.copy(),
                      (Rotation.from_rotvec(-.5 * axis) *
                       Rotation.from_quat(pose.quaternion)).as_quat())
        for _ in range(100):
            r.step((self.initial[0], target), dt, hand_enabled=(False, True),
                   arm_reference=reference)
            reference = r.configuration.q[r.qids].copy()
            # The main QP may spread the angular motion, but the exact wrist
            # branch has priority over its optional temporal soft cost.
            np.testing.assert_allclose(np.delete(reference - start, 11), 0., atol=1e-10)
            np.testing.assert_allclose(np.delete(r.data.qvel[r.dids], 11), 0., atol=1e-8)
            self.assertLessEqual(r.data.qvel[r.dids[11]], 1e-8)
        self.assertAlmostEqual(reference[11] - start[11], -.5, delta=.009)

    def test_soft_tracking_freezes_released_arm_and_limits_lagging_feedback(self):
        r, dt = self.r, .008
        reference = self.home[r.qids].copy()
        measured = self.home.copy()
        axis = r.configuration.data.xaxis[r.model.dof_jntid[r._arm_dofs[1][4]]].copy()
        pose = self.initial[1]
        target = Pose(pose.position.copy(),
                      (Rotation.from_rotvec(-.5 * axis) *
                       Rotation.from_quat(pose.quaternion)).as_quat())
        caps = np.array([r.joint_velocity_limits[n] for n in r.joint_names])
        previous_velocity = np.zeros(14)
        for _ in range(100):
            r.configuration.update(measured)
            before = reference.copy()
            r.step((self.initial[0], target), dt, hand_enabled=(False, True),
                   arm_reference=before)
            reference = r.configuration.q[r.qids].copy()
            velocity = (reference - before) / dt
            np.testing.assert_array_equal(reference[:7], self.home[r.qids[:7]])
            np.testing.assert_allclose(velocity, r.data.qvel[r.dids], atol=1e-10)
            np.testing.assert_allclose(r.arm_temporal.previous_velocity, previous_velocity,
                                       atol=1e-10)
            np.testing.assert_allclose(r.arm_continuity.velocity, velocity, atol=1e-10)
            self.assertTrue(np.all(np.abs(velocity) <= caps + 1e-8))
            self.assertTrue(np.all(np.abs(reference - measured[r.qids]) <=
                                   r.arm_reference_limit.max_lead_rad + 1e-8))
            self.assertTrue(np.all(reference <= r.arm_position_limit.upper + 1e-8))
            self.assertTrue(np.all(reference >= r.arm_position_limit.lower - 1e-8))
            previous_velocity = velocity
        self.assertGreater(np.max(np.abs(reference[7:] - self.home[r.qids[7:]])), .10)


if __name__ == "__main__":
    unittest.main()
