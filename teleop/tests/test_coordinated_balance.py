"""Headless checks that coordinated allocation preserves verified balance."""
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.balance import BalanceFault
from teleop.coordinated_motion import VelocityTask
from teleop.mink_player import MinkRobot
from teleop.sdk_backend import FeedbackIK
from teleop.tests.test_motion_priority import INITIAL
from teleop.trajectory import Pose


def make_robot(initial_joints=INITIAL):
    r = MinkRobot('t1', initial_joints, with_base=True, with_torso=True,
                  limit_policy='urdf', motion_profile='coordinated', balance=True)
    FeedbackIK(r)
    return r


class CoordinatedBalanceTests(unittest.TestCase):
    def setUp(self):
        self.r = make_robot()
        self.yaw = self.r.configuration.q[self.r.torso_qids[-1]]

    def assert_verified_step(self, targets, enabled=(True, True), **kwargs):
        r = self.r; dt = 1/30
        previous_velocity = r.balance.previous_velocity.copy()
        r.step(targets, dt, enabled, **kwargs)
        info = r.balance.diagnostics
        self.assertGreaterEqual(info['command_margin_m'], -1e-6)
        self.assertGreaterEqual(info['command_capture_margin_m'], -1e-6)
        self.assertGreaterEqual(info['predicted_zmp_margin_m'], -5e-6)
        self.assertLessEqual(info['wrench_violation'], .001)
        self.assertAlmostEqual(r.configuration.q[r.torso_qids[-1]], self.yaw, places=10)
        self.assertLessEqual(float(np.max(np.abs(r.data.qvel[r.frozen]))), 1e-8)
        for name, bounds in r.native_joint_limits.items():
            joint = r.model.joint(name)
            value = r.configuration.q[joint.qposadr[0]]
            if 'lower' in bounds:
                self.assertGreaterEqual(value, bounds['lower']-1e-7)
                self.assertLessEqual(value, bounds['upper']+1e-7)
            if 'velocity' in bounds:
                self.assertLessEqual(abs(r.data.qvel[joint.dofadr[0]]), bounds['velocity']+1e-7)
        # Recheck the accepted command using its actual prior measured velocity.
        # The normal solve has already advanced this history to the new command.
        with patch.object(r.balance, 'previous_velocity', previous_velocity):
            valid, checked = r.balance.validate(r.configuration.q, r.data.qvel, dt)
        self.assertTrue(valid, checked)
        self.assertLessEqual(checked['wrench_violation'], .001)

    def test_common_horizontal_motion_keeps_every_command_balanced(self):
        r = self.r; start = r.poses()
        base0 = r.configuration.q[r.base_qadr:r.base_qadr+2].copy()
        for frame in range(100):
            u = min((frame+1)/85., 1.)
            s = u*u*u*(10.-15.*u+6.*u*u)
            targets = tuple(Pose(p.position+[.15*s, 0., 0.], p.quaternion.copy())
                            for p in start)
            self.assert_verified_step(targets)
        self.assertGreater(np.linalg.norm(
            r.configuration.q[r.base_qadr:r.base_qadr+2]-base0), .05)
        self.assertLess(max(np.linalg.norm(p.position-t.position)
                            for p, t in zip(r.poses(), targets)), .005)

    def test_same_world_tool_poses_prefer_sdk_home_after_recalibration(self):
        joints = {**INITIAL, 'astribot_arm_left_joint_3': -1.023,
                  'astribot_arm_right_joint_3': 1.023}
        home = (INITIAL, {'name': 'sdk-home', 'source_sha256': 'test-profile'})
        distances = []
        for enabled in (False, True):
            with patch('teleop.sdk_simulation.sdk_home_initial_positions', return_value=home):
                self.r = r = make_robot(joints)
            q0 = r.configuration.q.copy()
            r.motion_policy.set_reference(q0)  # A sets a new tracking zero away from Home.
            targets = r.poses()
            if not enabled:
                r.motion_policy.refine_home = lambda *_: None
            for _ in range(90):
                self.assert_verified_step(targets, (True, False))
                for tool, target in zip(r.poses(), targets):
                    self.assertLess(np.linalg.norm(tool.position - target.position), .00015)
                    angle = (Rotation.from_quat(tool.quaternion) *
                             Rotation.from_quat(target.quaternion).inv()).magnitude()
                    self.assertLess(angle, .0015)
            q = r.configuration.q
            root = slice(r.base_qadr, r.base_qadr + 7)
            np.testing.assert_allclose(q[root], q0[root], atol=1e-8)
            np.testing.assert_allclose(q[r.torso_qids], q0[r.torso_qids], atol=1e-8)
            expected = np.array([INITIAL[name] for name in r.joint_names])
            distances.append(np.linalg.norm(q[r.qids] - expected))
        self.assertLess(distances[1], distances[0] - .04)

    def test_braking_respects_tiny_active_chassis_jerk_bound(self):
        r = self.r; guard = r.balance; ramp = r.chassis_ramp
        dt = 1 / 30
        # The smallest permissible lateral displacement is positive, but falls
        # below DAQP's default primal tolerance. A blind stop would miss it.
        ramp.velocity[1] = ramp.jerk[1]*dt**2 + 8e-7/dt
        low, high = ramp.bounds(dt)
        velocity = guard.solve([], dt, r.limits, [r.freeze], brake=True)
        achieved = ramp.sdk_jacobian(r.configuration) @ velocity
        np.testing.assert_array_less(low - 1e-8, achieved)
        np.testing.assert_array_less(achieved, high + 1e-8)
        self.assertGreater(guard.diagnostics['predicted_zmp_margin_m'], 0.)

    def test_single_hand_hold_and_b_braking_keep_yaw_and_balance(self):
        r = self.r; start = r.poses()
        for frame in range(60):
            u = min((frame+1)/45., 1.); s = u*u*(3.-2.*u)
            targets = (Pose(start[0].position+[.04*s, 0., 0.],
                            start[0].quaternion.copy()), start[1])
            self.assert_verified_step(targets, (True, False))
            self.assertLess(np.linalg.norm(r.poses()[1].position-start[1].position), .002)
        r.motion_policy.cancel_elastic()
        self.assertFalse(r.motion_policy.can_settle(True))
        hold_q = r.configuration.q.copy()
        with patch.object(r.motion_policy, 'prepare',
                          side_effect=AssertionError('braking must bypass allocation')):
            for _ in range(12):
                self.assert_verified_step(r.poses(), (False, False),
                                          brake=True, hold_q=hold_q)
                self.assertTrue(r.balance.diagnostics['braking'])
        self.assertIn(int(r.torso_dids[-1]), r.frozen)
        self.assertFalse(r.motion_policy.can_settle(True))

    def test_moving_base_brakes_within_acceleration_and_jerk_limits(self):
        r = self.r
        start = r.poses()
        dt = 1/30
        ramp = r.chassis_ramp
        commands = [np.zeros(3), np.zeros(3)]
        for frame in range(30):
            d = .0934*dt*(frame+1)
            targets = tuple(Pose(p.position+[0., d, 0.], p.quaternion.copy()) for p in start)
            self.assert_verified_step(targets)
            commands.append(ramp.velocity.copy())
        self.assertGreater(commands[-1][1], .06)
        r.motion_policy.cancel_elastic()  # B must not reset the accepted velocity history.
        hold = r.configuration.q.copy()
        for _ in range(55):
            self.assert_verified_step(r.poses(), (False, False), brake=True, hold_q=hold)
            commands.append(ramp.velocity.copy())
        a = np.diff(commands, axis=0)/dt
        j = np.diff(a, axis=0)/dt
        self.assertTrue(ramp.stopped())
        np.testing.assert_array_less(np.max(np.abs(a), axis=0), ramp.acceleration+1e-5)
        np.testing.assert_array_less(np.max(np.abs(j), axis=0), ramp.jerk+.001)
        self.assertGreater(commands[32][1], 0., 'B must brake, not abruptly zero a moving base')

    def test_wrist_only_tracking_fallback_cannot_turn_base(self):
        r = self.r
        start = r.poses()
        twist = Rotation.from_rotvec([0., 0., .04])
        targets = (Pose(start[0].position, (twist * Rotation.from_quat(start[0].quaternion)).as_quat()),
                   start[1])
        solve_ik = r.mink.solve_ik
        yaw = VelocityTask(r.model, r.base_dids[2:])
        yaw.prepare([.3], 1/30, 100.)

        def reject_tracking(configuration, tasks, *args, **kwargs):
            if r.balance.center_task in tasks:
                raise r.mink.NoSolutionFound('daqp')
            # Put pressure on the yaw channel in the verified fallback solve;
            # holding an already stationary base alone would not test the freeze.
            if r.balance.brake_base in tasks:
                tasks = [*tasks, yaw]
            return solve_ik(configuration, tasks, *args, **kwargs)

        with patch.object(r.mink, 'solve_ik', side_effect=reject_tracking):
            self.assert_verified_step(targets, (True, False))
        self.assertTrue(r.balance.diagnostics['braking'])
        self.assertLess(abs(r.data.qvel[r.base_dids[2]]), 1e-8)

    def test_failed_nonlinear_validation_never_integrates_a_fallback(self):
        r = self.r
        before_q = r.configuration.q.copy()
        before_data = r.data.qpos.copy()
        before_velocity = r.data.qvel.copy()
        before_history = r.motion_policy.previous_velocity.copy()
        targets = tuple(Pose(p.position+[.02, 0., 0.], p.quaternion.copy())
                        for p in r.poses())
        with patch.object(r.balance, 'validate', return_value=(False, {})) as validate:
            with self.assertRaises(BalanceFault):
                r.step(targets, 1/30)
        self.assertGreater(validate.call_count, 0)
        np.testing.assert_array_equal(r.configuration.q, before_q)
        np.testing.assert_array_equal(r.data.qpos, before_data)
        np.testing.assert_array_equal(r.data.qvel, before_velocity)
        np.testing.assert_array_equal(r.motion_policy.previous_velocity, before_history)


if __name__ == '__main__':
    unittest.main()
