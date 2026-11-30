import unittest
from types import SimpleNamespace

import numpy as np

from teleop.sdk_backend import ARMS
from teleop.sdk_home import SDKArmHomeReturn, SDKHomeReturn


class SDKArmHomeTests(unittest.TestCase):
    @staticmethod
    def planner(home=0., upper=1.):
        names = [f'{part}_joint_{i}' for part in ARMS for i in range(1, 8)]
        joints = {n: SimpleNamespace(id=i, dofadr=[i], qposadr=[i], range=np.array([-1., 1.]))
                  for i, n in enumerate(names)}
        model = SimpleNamespace(joint=joints.__getitem__, jnt_limited=np.ones(14, dtype=bool))
        robot = SimpleNamespace(with_torso=False, with_base=False, model=model, frozen=[],
                                joint_names=names, controlled_joint_names=names,
                                joint_velocity_limits=dict.fromkeys(names, .5))
        return SDKArmHomeReturn(robot, dict.fromkeys(names, home),
                                np.full((2, 7), -1.), np.full((2, 7), upper), np.full((2, 7), .6))

    def test_repeated_b_does_not_adopt_tracking_bias(self):
        home = self.planner()
        starting_target = np.full(14, .18)
        measured = starting_target + .017
        self.assertTrue(home.request(starting_target))
        self.assertFalse(home.request(measured))
        q, _ = home.arm_target(measured, np.zeros(14), .02)
        np.testing.assert_array_equal(q, starting_target)
        for _ in range(250):
            q, _ = home.arm_target(q + .017, np.zeros(14), .02)
        self.assertEqual(home.phase, 'home')
        self.assertFalse(home.request(q + .017))
        q, _ = home.arm_target(q + .017, np.zeros(14), .02)
        np.testing.assert_array_equal(q, np.zeros(14))

    def test_stalled_return_keeps_last_bounded_target(self):
        home = self.planner()
        q = np.full(14, .2)
        self.assertTrue(home.request(q))
        for _ in range(75):
            q, _ = home.arm_target(q, np.zeros(14), .02)
        self.assertEqual(home.phase, 'returning')
        self.assertLess(q[0], .2)
        blocked_feedback = q + .09
        held = q.copy()
        for _ in range(110):
            q, v = home.arm_target(blocked_feedback, np.zeros(14), .02)
            np.testing.assert_array_equal(q, held)
            np.testing.assert_array_equal(v, np.zeros(14))
        self.assertEqual(home.phase, 'incomplete')
        self.assertTrue(home.request(held))

    def test_invalid_live_home_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'SDK Home outside live arm limits'):
            self.planner(home=.5, upper=.4)


class SDKWholeBodyHomeTests(unittest.TestCase):
    def test_continuous_return_reaches_home_with_lagged_feedback(self):
        names = ('arm', 'torso')
        joints = {n: SimpleNamespace(id=i, dofadr=[i], qposadr=[i], range=np.array([-1., 1.]))
                  for i, n in enumerate(names)}
        model = SimpleNamespace(joint=joints.__getitem__, jnt_limited=np.ones(2, dtype=bool))
        robot = SimpleNamespace(model=model, frozen=[], controlled_joint_names=names,
                                joint_velocity_limits={'arm': .5, 'torso': .25})
        home = SDKHomeReturn(robot, dict.fromkeys(names, 0.))
        command = np.array([.42, -.25])
        # The controller follows the command with lag and steady error.
        bias = np.array([.024, -.016])
        measured = command + bias
        velocity = np.zeros(2)
        dt = 1 / 30
        self.assertTrue(home.request(command))
        np.testing.assert_array_equal(home.target(measured, velocity, dt, False, command_q=command), command)
        np.testing.assert_array_equal(home.target(measured, velocity, dt, True, command_q=command), command)
        for _ in range(500):
            next_command = home.target(measured, velocity, dt, True, command_q=command)
            self.assertTrue(np.all(np.abs(next_command - command) <= home.speed * dt + 1e-12))
            next_measured = measured + .25 * (next_command + bias - measured)
            velocity = (next_measured - measured) / dt
            measured, command = next_measured, next_command
            if home.phase == 'home':
                break
        self.assertEqual(home.phase, 'home')
        self.assertLess(np.max(np.abs(command)), .01)
        self.assertLess(np.max(np.abs(measured)), .03)
