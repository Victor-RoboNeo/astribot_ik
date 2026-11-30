import unittest

import numpy as np

from teleop.controllers.MINK.ik_backend import IKInfeasible
from teleop.controllers.MINK.mink_player import MinkRobot
from teleop.controllers.MINK.sdk_ik import FeedbackIK
from teleop.trajectory import Pose


INITIAL = {"astribot_arm_left_joint_1": -1., "astribot_arm_right_joint_1": 1.}


class HoldBackend:
    def __init__(self):
        self.requests = []

    def solve(self, request):
        self.requests.append(request)
        return np.zeros(request.model.nv)


class RejectTrackingBackend(HoldBackend):
    def solve(self, request):
        velocity = super().solve(request)
        if request.phase == "track":
            # Using the request's arrays as workspace must not change validation.
            request.G.fill(0.)
            request.h.fill(0.)
            left = request.model.joint("astribot_arm_left_joint_1")
            velocity[left.dofadr[0]] = 10.  # violates the original joint velocity bound
        return velocity


class IKBackendTests(unittest.TestCase):
    def test_playback_uses_selected_backend_for_integration(self):
        robot = MinkRobot("t1", INITIAL, ik_backend=f"{__name__}:HoldBackend")
        before = robot.configuration.q.copy()
        left, right = robot.poses()
        target = Pose(left.position + [.01, 0., 0.], left.quaternion)
        err, *_ = robot.step((target, right), .02, (True, False))

        np.testing.assert_allclose(robot.configuration.q, before, atol=1e-12)
        self.assertGreater(err[0], .009)
        request, = robot._ik_solver.requests
        self.assertEqual(request.phase, "track")
        self.assertEqual(request.hand_enabled, (True, False))
        np.testing.assert_allclose(request.targets[0], target.as_list())

    def test_mutating_request_workspace_cannot_relax_the_real_constraints(self):
        robot = MinkRobot("t1", INITIAL, ik_backend=f"{__name__}:RejectTrackingBackend")
        before = robot.configuration.q.copy()
        with self.assertRaisesRegex(IKInfeasible, "violated an IK inequality"):
            robot.step(robot.poses(), .02)
        np.testing.assert_array_equal(robot.configuration.q, before)

    def test_feedback_ik_rejects_external_velocity_and_verifies_brake(self):
        robot = MinkRobot("t1", INITIAL, balance=True,
                          ik_backend=f"{__name__}:RejectTrackingBackend")
        feedback_ik = FeedbackIK(robot)
        before = robot.configuration.q.copy()
        position, velocity, _ = feedback_ik.solve(robot.poses(), None, 1 / 30)

        self.assertEqual([p.shape for p in position], [(7,), (7,)])
        np.testing.assert_array_equal(np.concatenate(velocity), np.zeros(14))
        np.testing.assert_allclose(robot.configuration.q, before, atol=1e-12)
        self.assertEqual([req.phase for req in robot._ik_solver.requests], ["track", "brake"])
        self.assertIsNone(robot._ik_solver.requests[-1].targets)
        self.assertGreater(robot.balance.diagnostics["predicted_normal_force_n"], 0.)
