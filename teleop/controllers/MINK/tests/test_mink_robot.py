import sys
import unittest

import numpy as np

from teleop.controllers.MINK.mink_player import MinkRobot, make_demo, pose_to_se3, se3_to_pose


class MinkRobotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = MinkRobot("t1")

    def setUp(self):
        self.robot.reset()

    def test_tracks_both_position_and_orientation_without_moving_other_dofs(self):
        robot = self.robot
        q = robot.seed.copy()
        q[robot.qids] += np.tile([0.04, -0.03, 0.02, 0.04, -0.02, 0.03, -0.02], 2)
        robot.configuration.update(q)
        targets = robot.poses()
        robot.reset()
        speeds = []
        for _ in range(30):
            position, orientation, _, speed = robot.step(targets, 0.02)
            speeds.append(speed)
        self.assertLess(max(position), 1e-4)
        self.assertLess(max(orientation), 1e-3)
        self.assertLessEqual(max(speeds), 0.700001)
        delta = np.empty(robot.model.nv)
        robot.mj.mj_differentiatePos(robot.model, delta, 1.0, robot.seed, robot.configuration.q)
        np.testing.assert_allclose(delta[robot.frozen], 0, atol=1e-10)

    def test_chassis_and_world_targets_have_identical_pose(self):
        robot = self.robot
        world = robot.poses()
        relative = tuple(se3_to_pose(robot.chassis.inverse() @ pose_to_se3(p, robot.mink)) for p in world)
        restored = robot.to_world(relative, "chassis")
        for a, b in zip(world, restored):
            np.testing.assert_allclose(a.position, b.position, atol=1e-12)
            self.assertAlmostEqual(abs(np.dot(a.quaternion, b.quaternion)), 1.0, places=12)

    def test_robot_model_does_not_import_ros_or_sdk(self):
        self.assertFalse(set(["rclpy", "rospy", "astribot_sdk"]) & set(sys.modules))

    def test_demo_preserves_initial_joint_pose(self):
        trajectory = make_demo(self.robot, "t1")
        self.assertIn("astribot_arm_left_joint_1", trajectory.initial_joints)
        restored = MinkRobot("t1", trajectory.initial_joints)
        np.testing.assert_allclose(restored.seed, self.robot.seed, atol=1e-12)


class MobileBaseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = MinkRobot("t1", {"astribot_arm_left_joint_1": -1.0,
                                     "astribot_arm_right_joint_1": 1.0}, with_base=True)

    def setUp(self):
        self.robot.reset()

    def test_forward_hands_solve_one_metre_of_planar_base_motion(self):
        robot = self.robot
        trajectory = make_demo(robot, "t1", "forward")
        np.testing.assert_allclose(robot.seed[robot.qids[[0, 7]]], [-1, 1])
        start = robot.poses()
        relative = tuple(se3_to_pose(robot.chassis.inverse() @ pose_to_se3(p, robot.mink)) for p in start)
        for t in np.linspace(0, 12, 601):
            targets = trajectory.sample(t)
            position, orientation, _, speed = robot.step(targets, 0.02)
            self.assertLess(max(position), 1e-4)
            self.assertLess(max(orientation), 1e-3)
            self.assertLessEqual(speed, 0.700001)
            self.assertLessEqual(np.max(np.abs(robot.data.qvel[robot.base_dids[:2]])), 0.250001)
            self.assertLessEqual(abs(robot.data.qvel[robot.base_dids[2]]), 0.400001)
        delta = np.empty(robot.model.nv)
        robot.mj.mj_differentiatePos(robot.model, delta, 1.0, robot.seed, robot.configuration.q)
        np.testing.assert_allclose(delta[robot.base_dids], [1, 0, 0], atol=1e-4)
        np.testing.assert_allclose(delta[robot.frozen], 0, atol=1e-10)
        self.assertAlmostEqual(np.linalg.norm(robot.configuration.q[robot.base_qadr + 3:robot.base_qadr + 7]), 1)
        for original, restored in zip(start, robot.to_world(relative, "chassis")):
            # The trajectory frame stays anchored at the initial chassis pose.
            np.testing.assert_allclose(original.position, restored.position, atol=1e-12)
        self.assertGreater(len(robot.base_trail), 100)
        robot.reset()
        np.testing.assert_allclose(robot.configuration.q, robot.seed)
        self.assertEqual(len(robot.base_trail), 1)

    def test_base_speed_limits_bound_large_translation_and_yaw_requests(self):
        robot = self.robot
        yaw = robot.mink.SO3.from_z_radians(0.4)
        transform = robot.mink.SE3.from_rotation_and_translation(yaw, np.array([-1.0, 0.4, 0.0]))
        targets = tuple(se3_to_pose(transform @ pose_to_se3(p, robot.mink)) for p in robot.poses())
        robot.step(targets, 0.02)
        velocity = robot.data.qvel
        # solve_ik uses the pre-integration base frame, which is identity here.
        self.assertLessEqual(np.max(np.abs(velocity[robot.base_dids[:2]])), 0.250001)
        self.assertLessEqual(abs(velocity[robot.base_dids[2]]), 0.400001)
        self.assertGreater(np.max(np.abs(velocity[robot.base_dids[:2]])), 0.249)
        self.assertGreater(abs(velocity[robot.base_dids[2]]), 0.01)
        np.testing.assert_allclose(velocity[robot.frozen], 0, atol=1e-9)

    def test_small_helix_preserves_spacing_and_moves_base_and_arms(self):
        robot = self.robot
        trajectory = make_demo(robot, "t1", "helix", helix_radius=0.02, helix_turns=3)
        left = np.array([p.position for p in trajectory.left])
        right = np.array([p.position for p in trajectory.right])
        offsets = left - left[0]
        # Three constant-radius turns, with the original straight-path endpoints.
        np.testing.assert_allclose(np.linalg.norm(offsets[:, 1:] - [0, 0.02], axis=1), 0.02, atol=1e-12)
        phase = np.unwrap(np.arctan2(offsets[:, 1], 0.02 - offsets[:, 2]))
        self.assertAlmostEqual((phase[-1] - phase[0]) / (2 * np.pi), 3)
        np.testing.assert_allclose(offsets[-1], [1, 0, 0], atol=1e-12)
        self.assertTrue(np.all(np.diff(offsets[:, 0]) >= 0))
        np.testing.assert_allclose(right - left, np.broadcast_to(right[0] - left[0], right.shape), atol=1e-12)
        for poses in (trajectory.left, trajectory.right):
            np.testing.assert_allclose([p.quaternion for p in poses], np.broadcast_to(poses[0].quaternion, (601, 4)), atol=1e-12)
        arm_excursion = 0.0
        for t in trajectory.times:
            position, orientation, _, speed = robot.step(trajectory.sample(t), 0.02)
            self.assertLess(max(position), 0.002)
            self.assertLess(max(orientation), 0.001)
            self.assertLessEqual(speed, 0.700001)
            self.assertLessEqual(np.max(np.abs(robot.base_velocity_body[:2])), 0.250001)
            self.assertLessEqual(abs(robot.base_velocity_body[5]), 0.400001)
            arm_excursion = max(arm_excursion, float(np.max(np.abs(robot.configuration.q[robot.qids] - robot.seed[robot.qids]))))
        self.assertGreater(arm_excursion, 0.02)
        delta = np.empty(robot.model.nv)
        robot.mj.mj_differentiatePos(robot.model, delta, 1.0, robot.seed, robot.configuration.q)
        np.testing.assert_allclose(delta[robot.base_dids], [1, 0, 0], atol=1e-4)
        np.testing.assert_allclose(delta[robot.frozen], 0, atol=1e-10)


class TorsoIKTests(unittest.TestCase):
    def test_torso_moves_while_other_eef_target_stays_fixed(self):
        from types import SimpleNamespace
        from teleop.controllers.MINK.sdk_ik import FeedbackIK
        from teleop.trajectory import Pose
        home = {
            'astribot_torso': [.26, -.52, .26, 0],
            'astribot_arm_left': [.133, -.566, -1.523, 1.822, -.556, -.084, .113],
            'astribot_arm_right': [-.133, -.566, 1.523, 1.822, .556, -.084, -.113]}
        initial = {f'{part}_joint_{i}': value for part, values in home.items()
                   for i, value in enumerate(values, 1)}
        robot = MinkRobot('t1', initial, with_base=True, with_torso=True,
                          motion_profile='direct', max_torso_velocity=.12)
        ik = FeedbackIK(robot)
        feedback = SimpleNamespace(position=[np.zeros(3), np.array(home['astribot_torso']),
                                             np.zeros(2), np.array(home['astribot_arm_left']),
                                             np.zeros(1), np.array(home['astribot_arm_right']), np.zeros(1)])
        ik.update(feedback, initialize=True)
        before = robot.configuration.q.copy()
        left, right = robot.poses()
        targets = (Pose(left.position + [0, 0, .025], left.quaternion.copy()), right)
        pos, vel, _ = ik.solve(targets, feedback, .02)
        self.assertEqual([len(q) for q in pos], [7, 7, 4, 3])
        self.assertEqual([len(q) for q in vel], [7, 7, 4, 3])
        for _ in range(60):
            robot.step(targets, .02)
            self.assertLessEqual(np.max(np.abs(robot.data.qvel[robot.torso_dids])), .120001)
        self.assertGreater(np.max(np.abs(robot.configuration.q[robot.torso_qids]-before[robot.torso_qids])), 1e-5)
        # Frame tasks remain soft objectives with posture regularization.
        # Check both the commanded displacement and tighter inactive-hand hold.
        actual = robot.poses()
        self.assertLess(np.linalg.norm(targets[0].position-actual[0].position), .002)
        self.assertLess(np.linalg.norm(targets[1].position-actual[1].position), .0005)
        delta = np.empty(robot.model.nv)
        robot.mj.mj_differentiatePos(robot.model, delta, 1., before, robot.configuration.q)
        np.testing.assert_allclose(delta[robot.frozen], 0, atol=1e-9)


if __name__ == "__main__":
    unittest.main()
