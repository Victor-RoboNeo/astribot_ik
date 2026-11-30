from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.model_limits import load_urdf_limits
from teleop.controllers.MINK.mink_player import MinkRobot
from teleop.controllers.MINK.sdk_ik import FeedbackIK
from teleop.sdk_backend import BodyOdometry
from teleop.trajectory import Pose


class URDFReaderTests(unittest.TestCase):
    def test_native_values_missing_velocity_and_continuous_joint(self):
        xml = '''<robot name="test">
          <joint name="a" type="revolute"><limit lower="-0.4" upper="0.8" velocity="2.5"/></joint>
          <joint name="b" type="continuous"><limit velocity="4"/></joint>
          <joint name="c" type="prismatic"><limit lower="0" upper="1"/></joint>
        </robot>'''
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'robot.urdf'; path.write_text(xml)
            bounds, provenance = load_urdf_limits(['a', 'b', 'c'], path)
            self.assertEqual(bounds['a'], {'lower': -.4, 'upper': .8, 'velocity': 2.5})
            self.assertEqual(bounds['b'], {'velocity': 4.})
            self.assertEqual(bounds['c'], {'lower': 0., 'upper': 1.})
            self.assertIsNone(provenance['planar_base_limits'])
            with self.assertRaisesRegex(ValueError, 'missing'):
                load_urdf_limits(['missing'], path)

    def test_odometry_has_no_added_displacement_cap_in_urdf_mode(self):
        odom = BodyOdometry(check_jumps=False)
        odom.update([0, 0, 0])
        np.testing.assert_allclose(odom.update([.4, 0, 0]), [.4, 0, 0])


class NativeLimitIKTests(unittest.TestCase):
    def setUp(self):
        self.home = {'astribot_torso': [.26, -.52, .26, 0],
                     'astribot_arm_left': [.133, -.566, -1.523, 1.822, -.556, -.084, .113],
                     'astribot_arm_right': [-.133, -.566, 1.523, 1.822, .556, -.084, -.113]}
        initial = {f'{part}_joint_{i}': value for part, values in self.home.items()
                   for i, value in enumerate(values, 1)}
        # Check native joint limits separately from the coordinated chassis ramp.
        self.robot = MinkRobot('t1', initial, with_base=True, with_torso=True,
                               max_velocity=.001, max_torso_velocity=.001,
                               max_base_velocity=.001, max_base_yaw_velocity=.001,
                               limit_policy='urdf', motion_profile='direct')
        self.ik = FeedbackIK(self.robot)
        self.feedback = SimpleNamespace(position=[np.zeros(3), np.array(self.home['astribot_torso']),
            np.zeros(2), np.array(self.home['astribot_arm_left']), np.zeros(1),
            np.array(self.home['astribot_arm_right']), np.zeros(1)])
        self.ik.update(self.feedback, initialize=True)

    def assert_native_bounds(self, pos, vel):
        names = self.robot.controlled_joint_names
        q = np.concatenate(pos[:3]); dq = np.concatenate(vel[:3])
        for n, value, speed in zip(names, q, dq):
            bounds = self.robot.native_joint_limits[n]
            self.assertGreaterEqual(value, bounds['lower'] - 1e-8)
            self.assertLessEqual(value, bounds['upper'] + 1e-8)
            self.assertLessEqual(abs(speed), bounds['velocity'] + 1e-8)

    def test_reported_wrist_violation_preserves_measured_state_and_recovers(self):
        self.feedback.position[3][5] = -.7560550307703281
        measured = self.ik.update(self.feedback).copy()
        adr = self.robot.model.joint('astribot_arm_left_joint_6').qposadr[0]
        self.assertEqual(measured[adr], -.7560550307703281)
        self.assertEqual(self.robot.data.qpos[adr], -.7560550307703281)
        pos, vel, _ = self.ik.solve(self.robot.poses(), self.feedback, 1/30)
        self.assert_native_bounds(pos, vel)
        self.assertEqual(measured[adr], -.7560550307703281)

    def test_large_targets_use_native_speeds_and_no_added_base_cap(self):
        start = self.robot.poses()
        targets = tuple(Pose(p.position + [.3, .1, .03],
                        (Rotation.from_rotvec([0, 0, 1.0]) * Rotation.from_quat(p.quaternion)).as_quat())
                        for p in start)
        pos, vel, _ = self.ik.solve(targets, self.feedback, 1/30)
        self.assert_native_bounds(pos, vel)
        self.assertGreater(np.max(np.abs(np.concatenate(vel[:3]))), .5)
        self.assertGreater(np.max(np.abs(vel[-1][:2])), .15)
        self.assertEqual([type(limit).__name__ for limit in self.robot.limits],
                         ['ConfigurationLimit', 'VelocityLimit'])


class ArmVelocityProfileTests(unittest.TestCase):
    def test_model_profile_matches_simulation_speeds_without_changing_guarded_positions(self):
        import gc
        expected = [3., 3., 3., 5., 10., 5., 5.] * 2
        guarded = MinkRobot('t1', max_velocity=.5, max_wrist_velocity=1.5,
                            limit_policy='guarded', motion_profile='direct')
        self.assertEqual(guarded.arm_velocity_profile, 'configured')
        self.assertEqual([guarded.joint_velocity_limits[n] for n in guarded.joint_names],
                         [.5] * 4 + [1.5] * 3 + [.5] * 4 + [1.5] * 3)
        ranges = guarded.model.jnt_range.copy()
        del guarded
        gc.collect()
        hardware_profile = MinkRobot('t1', max_velocity=.5, max_wrist_velocity=1.5,
                                     limit_policy='guarded', motion_profile='direct',
                                     arm_velocity_profile='model')
        self.assertEqual(hardware_profile.arm_velocity_profile, 'model')
        self.assertEqual(hardware_profile.limit_policy, 'guarded')
        self.assertEqual([hardware_profile.joint_velocity_limits[n]
                          for n in hardware_profile.joint_names], expected)
        np.testing.assert_array_equal(hardware_profile.model.jnt_range, ranges)
        self.assertEqual(hardware_profile.native_joint_limits, {})
        self.assertTrue(hardware_profile.arm_continuity.enforced)
        self.assertTrue(hardware_profile.arm_reference_limit.enforced)
        self.assertIsNotNone(hardware_profile.arm_velocity_provenance)
        del hardware_profile
        gc.collect()
        simulation = MinkRobot('t1', max_velocity=.5, max_wrist_velocity=1.5,
                               limit_policy='urdf', motion_profile='direct')
        self.assertEqual(simulation.arm_velocity_profile, 'model')
        self.assertEqual([simulation.joint_velocity_limits[n] for n in simulation.joint_names], expected)

    def test_unknown_speed_profile_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'unknown arm velocity profile'):
            MinkRobot('t1', arm_velocity_profile='unsupported')


if __name__ == '__main__':
    unittest.main()
