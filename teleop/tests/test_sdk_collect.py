import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from collections import deque
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.sdk_backend import BodyOdometry, SDKBackend, StateWitness, PARTS, DOFS
from teleop.sdk_inputs import (ClutchMapper, IndependentClutchMapper, RelativeSource, XRSource, XRButtons,
                               EVENT_A, EVENT_B, EVENT_X, EVENT_Y)
from teleop.trajectory import Pose


class OdometryTests(unittest.TestCase):
    def test_body_integration_and_world_command(self):
        odom = BodyOdometry()
        np.testing.assert_allclose(odom.update([7, -3, 12]), [0, 0, 0])
        # Ten small yaw increments turn pi/2 without moving the origin.
        for yaw in np.linspace(12, 12+np.pi/2, 11)[1:]:
            odom.update([7, -3, yaw])
        pose = odom.update([7.1, -3, 12+np.pi/2])
        np.testing.assert_allclose(pose, [0, .1, np.pi/2], atol=1e-12)
        q, v = odom.command([7.1, -3, 12+np.pi/2], np.array([.1, 0, .2]), .02)
        np.testing.assert_allclose(v, [0, -.1, .2], atol=1e-12)
        np.testing.assert_allclose(q, [7.1, -3.002, 12+np.pi/2+.004])

    def test_reject_odometry_reset(self):
        odom = BodyOdometry()
        odom.update([100, 0, 0])
        with self.assertRaises(ValueError):
            odom.update([0, 0, 0])


class ClutchTests(unittest.TestCase):
    def setUp(self):
        self.actual = (Pose.parse([.3, .2, 1, 0, 0, 0, 1]), Pose.parse([.3, -.2, 1, 0, 0, 0, 1]))
        self.raw = np.array([[2, 3, 4, 0, 0, 0, 1], [2, -3, 4, 0, 0, 0, 1]], dtype=float)

    def test_reclutch_and_no_absolute_origin(self):
        mapper = ClutchMapper()
        first = mapper.map(self.raw, self.actual, True)
        np.testing.assert_allclose(first[0].as_list(), self.actual[0].as_list())
        moved = self.raw.copy()
        moved[:, 2] -= .1  # XR forward == -Z -> robot +X
        target = mapper.map(moved, self.actual, True)
        np.testing.assert_allclose(target[0].position, [.4, .2, 1])
        held = mapper.map(moved, self.actual, False)
        np.testing.assert_allclose(held[0].position, self.actual[0].position)
        again = mapper.map(moved, self.actual, True)
        np.testing.assert_allclose(again[0].position, self.actual[0].position)

    def test_rotations_are_relative_in_calibrated_axes(self):
        mapper = ClutchMapper(rotation=np.eye(3))
        mapper.map(self.raw, self.actual, True)
        moved = self.raw.copy()
        moved[:, 3:] = Rotation.from_euler('z', .2).as_quat()
        target = mapper.map(moved, self.actual, True)
        self.assertAlmostEqual(Rotation.from_quat(target[0].quaternion).as_euler('xyz')[2], .2)

    def test_bad_calibration_and_nonzero_start(self):
        with self.assertRaises(ValueError):
            ClutchMapper(rotation=-np.eye(3))
        with self.assertRaises(ValueError):
            RelativeSource([[1, 0, 0], [1.1, 0, 0]], [[0, 0, 0], [.1, 0, 0]], 50)

    def test_frozen_xr_timestamp_fails(self):
        source = XRSource.__new__(XRSource)
        source.client = Mock()
        source.client.get_timestamp_ns.return_value = 123
        source.last_stamp = 123
        source.changed_at = time.monotonic() - 1
        source.timeout = .25
        with self.assertRaises(TimeoutError):
            source.sample(0, self.actual)


class XRStartupTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.actual = (Pose.parse([0, 0, 0, 0, 0, 0, 1]),) * 2
        self.source = XRSource.__new__(XRSource)
        self.source.mapper = IndependentClutchMapper()
        self.source.controls = XRButtons()
        self.source.timeout = .25
        self.source.last_stamp = None
        self.source.changed_at = 0.0
        self.source.client = Mock()
        self.source.client.get_button_state_by_name.return_value = False
        self.source.client.get_pose_by_name.return_value = [0, 0, 0, 0, 0, 0, 1]
        self.source.client.get_key_value_by_name.return_value = 0.0

    def advance(self, duration):
        self.now += duration

    def wait(self, duration=.1):
        with patch('teleop.sdk_inputs.time.monotonic', side_effect=lambda: self.now), \
             patch('teleop.sdk_inputs.time.sleep', side_effect=self.advance):
            return self.source.wait_ready(self.actual, duration)

    def test_startup_recovers_when_packets_arrive(self):
        self.source.client.get_timestamp_ns.side_effect = [0, 0, 10, 11]
        sample = self.wait()
        self.assertEqual(sample.source_stamp_ns, 11)
        self.assertIsNone(self.source.mapper.reference)

    def test_cached_packet_is_not_startup_readiness(self):
        self.source.client.get_timestamp_ns.return_value = 10
        with self.assertRaisesRegex(TimeoutError, 'advancing'):
            self.wait()

    def test_held_a_prevents_startup_and_release_does_not_arm(self):
        self.source.client.get_timestamp_ns.side_effect = lambda: 100 + int(self.now * 1000)
        self.source.client.get_button_state_by_name.side_effect = lambda name: name == 'A'
        with self.assertRaisesRegex(TimeoutError, 'release A/B/X/Y'):
            self.wait()
        self.source.client.get_button_state_by_name.side_effect = None
        self.source.client.get_button_state_by_name.return_value = False
        self.assertFalse(self.wait().enabled)
        self.assertIsNone(self.source.mapper.reference)
        self.assertFalse(self.source.controls.armed)

    def test_invalid_pose_waits_but_does_not_become_ready(self):
        self.source.client.get_timestamp_ns.side_effect = lambda: 100 + int(self.now * 1000)
        self.source.client.get_pose_by_name.return_value = [0] * 7
        with self.assertRaises(TimeoutError):
            self.wait()

    def test_b_button_keeps_startup_disarmed(self):
        self.source.client.get_timestamp_ns.return_value = 10
        self.source.client.get_button_state_by_name.return_value = True
        with self.assertRaises(TimeoutError):
            self.wait()
        self.assertFalse(self.source.controls.armed)


class XRButtonTests(unittest.TestCase):
    def test_a_held_through_home_completion_does_not_arm(self):
        state = XRButtons()
        self.assertEqual(state.update([0, 1, 0, 0]), EVENT_B)
        self.assertEqual(state.update([1, 0, 0, 1], allow_arm=False), EVENT_Y)
        self.assertFalse(state.armed)
        self.assertEqual(state.update([1, 0, 0, 0], allow_arm=True), 0)
        self.assertFalse(state.armed)
        state.update([0, 0, 0, 0])
        self.assertEqual(state.update([1, 0, 0, 0]), EVENT_A)
        self.assertTrue(state.armed)

    def test_b_requires_fresh_a_edge_even_if_a_is_held(self):
        state = XRButtons()
        self.assertFalse(state.armed)
        self.assertEqual(state.update([1, 0, 0, 0]), EVENT_A)
        self.assertTrue(state.armed)
        self.assertEqual(state.update([1, 1, 0, 0]), EVENT_B)
        self.assertFalse(state.armed)
        self.assertEqual(state.update([1, 0, 0, 0]), 0)
        self.assertFalse(state.armed)
        state.update([0, 0, 0, 0])
        self.assertEqual(state.update([1, 0, 0, 0]), EVENT_A)
        self.assertTrue(state.armed)
        self.assertEqual(state.calibration_id, 2)

    def test_b_wins_over_simultaneous_a_and_long_press_does_not_repeat(self):
        state = XRButtons()
        self.assertEqual(state.update([1, 1, 0, 0]), EVENT_B)
        self.assertFalse(state.armed)
        self.assertEqual(state.update([1, 1, 0, 0]), 0)
        state.update([0, 0, 0, 0])
        self.assertEqual(state.update([0, 0, 0, 1]), EVENT_Y)
        self.assertEqual(state.update([0, 0, 0, 1]), 0)

    def test_x_wins_over_y_and_record_buttons_do_not_arm(self):
        state = XRButtons()
        self.assertEqual(state.update([0, 0, 1, 1]), EVENT_X)
        self.assertFalse(state.armed)
        self.assertEqual(state.update([0, 0, 0, 1]), 0)
        state.update([0, 0, 0, 0])
        self.assertEqual(state.update([0, 0, 0, 1]), EVENT_Y)

    def test_a_anchors_current_pose_b_holds_and_new_a_reanchors(self):
        source = XRSource.__new__(XRSource)
        source.mapper, source.controls = IndependentClutchMapper(), XRButtons()
        source.client = Mock()
        source.last_stamp, source.changed_at, source.timeout = None, time.monotonic(), .25
        source.client.get_timestamp_ns.side_effect = iter(range(1, 30))
        source.client.get_key_value_by_name.side_effect = lambda name: 1.0 if name.endswith('_grip') else 0.0
        buttons = set()
        raw = np.array([.1, .2, .3, 0, 0, 0, 1.])
        source.client.get_pose_by_name.side_effect = lambda name: raw.copy()
        source.client.get_button_state_by_name.side_effect = lambda name: name in buttons
        actual = (Pose.parse([.5, 0, 1, 0, 0, 0, 1]),) * 2
        self.assertFalse(source.sample(0, actual).enabled)
        buttons.add('A')
        first = source.sample(0, actual)
        np.testing.assert_allclose(first.targets[0].as_list(), actual[0].as_list())
        buttons.clear()
        raw[2] -= .05
        moved = source.sample(0, actual)
        self.assertTrue(moved.enabled)
        self.assertAlmostEqual(moved.targets[0].position[0], .55)
        buttons.add('B')
        self.assertFalse(source.sample(0, actual).enabled)
        buttons.clear()
        raw[2] -= .1
        held = source.sample(0, actual)
        self.assertFalse(held.enabled)
        np.testing.assert_allclose(held.targets[0].as_list(), actual[0].as_list())
        buttons.add('A')
        again = source.sample(0, actual)
        np.testing.assert_allclose(again.targets[0].as_list(), actual[0].as_list())


class IndependentGripTests(unittest.TestCase):
    def setUp(self):
        self.source = XRSource.__new__(XRSource)
        self.source.mapper, self.source.controls = IndependentClutchMapper(), XRButtons()
        self.source.client = Mock()
        self.source.last_stamp, self.source.changed_at, self.source.timeout = None, time.monotonic(), .25
        self.source.client.get_timestamp_ns.side_effect = iter(range(1, 100))
        self.buttons = set()
        self.grips = [0., 0.]
        self.raw = np.array([[0., .2, 0., 0, 0, 0, 1], [0., -.2, 0., 0, 0, 0, 1]])
        self.actual = (Pose.parse([.4, .2, 1, 0, 0, 0, 1]), Pose.parse([.4, -.2, 1, 0, 0, 0, 1]))
        self.source.client.get_pose_by_name.side_effect = lambda name: self.raw[0 if name.startswith('left') else 1].copy()
        self.source.client.get_button_state_by_name.side_effect = lambda name: name in self.buttons
        self.source.client.get_key_value_by_name.side_effect = lambda name: self.grips[0 if name.startswith('left') else 1] if name.endswith('_grip') else 1.0

    def sample(self):
        return self.source.sample(0, self.actual)

    def confirm(self):
        self.buttons.add('A'); sample = self.sample(); self.buttons.clear()
        return sample

    def test_a_alone_and_front_triggers_do_not_enable_motion(self):
        self.assertFalse(self.confirm().enabled)
        self.raw[:, :3] += .1
        sample = self.sample()
        self.assertTrue(sample.calibrated)
        self.assertEqual(sample.hand_enabled, (False, False))
        for target, actual in zip(sample.targets, self.actual):
            np.testing.assert_allclose(target.as_list(), actual.as_list())

    def test_one_grip_moves_only_its_target_and_other_target_is_world_fixed(self):
        self.confirm(); self.grips[0] = 1; self.sample()
        self.raw[0, 2] -= .03; self.raw[1, 2] -= .2
        # Simulate base/torso moving the measured inactive EEF: its target must
        # stay fixed, not follow that measurement on each iteration.
        self.actual = (self.actual[0], Pose.parse([.41, -.18, 1.02, 0, 0, 0, 1]))
        sample = self.sample()
        self.assertEqual(sample.hand_enabled, (True, False))
        np.testing.assert_allclose(sample.targets[0].position, [.43, .2, 1])
        np.testing.assert_allclose(sample.targets[1].position, [.4, -.2, 1])

    def test_release_latches_measured_pose_and_regrip_has_no_jump(self):
        self.confirm(); self.grips[:] = [1, 1]; self.sample()
        self.raw[0, 2] -= .1; self.sample()
        self.actual = (Pose.parse([.44, .2, 1, 0, 0, 0, 1]), self.actual[1])
        self.grips[0] = 0; released = self.sample()
        np.testing.assert_allclose(released.targets[0].position, [.44, .2, 1])
        self.raw[0, 2] -= .3
        self.actual = (Pose.parse([.45, .2, 1, 0, 0, 0, 1]), self.actual[1])
        np.testing.assert_allclose(self.sample().targets[0].position, [.44, .2, 1])
        self.grips[0] = 1
        np.testing.assert_allclose(self.sample().targets[0].position, [.45, .2, 1])

    def test_grips_cannot_bypass_b_reset(self):
        self.grips[:] = [1, 1]
        self.assertFalse(self.sample().enabled)
        self.assertTrue(self.confirm().enabled)
        self.buttons.add('B'); self.assertFalse(self.sample().enabled)
        self.buttons.clear(); self.assertFalse(self.sample().enabled)
        self.assertTrue(self.confirm().enabled)

    def test_only_controller_poses_are_read_no_head_tracking_input(self):
        self.sample()
        self.assertEqual([call.args[0] for call in self.source.client.get_pose_by_name.call_args_list],
                         ['left_controller', 'right_controller'])


class SDKContractTests(unittest.TestCase):
    def backend(self):
        b = SDKBackend.__new__(SDKBackend)
        b.acquired = True
        b.limit_policy = 'guarded'
        b.native_joint_limits = {}
        b.names = [PARTS[3], PARTS[5], PARTS[0]]
        b.bot = Mock()
        b.bot.session_state.return_value = 'ready'
        b.bot.is_robot_alive.return_value = True
        b.witness = Mock()
        b.lower = [np.full(n, -10.) for n in (7, 7, 3)]
        b.upper = [np.full(n, 10.) for n in (7, 7, 3)]
        b.velocity_limits = [np.ones(n) for n in (7, 7, 3)]
        return b

    def test_single_joint_command_disables_vendor_ik(self):
        b = self.backend()
        q = [np.zeros(n) for n in (7, 7, 3)]
        b.send(q, q, .02)
        b.bot.set_joints_position.assert_called_once()
        kwargs = b.bot.set_joints_position.call_args.kwargs
        self.assertEqual(kwargs['control_way'], 'direct')
        self.assertFalse(kwargs['use_wbc'])
        self.assertFalse(kwargs['add_default_torso'])
        self.assertNotIn('velocity', kwargs)
        b.bot.set_cartesian_pose.assert_not_called()
        b.bot.get_inverse_kinematics.assert_not_called()

    def test_explicit_torso_is_sent_with_arms_and_base(self):
        b = self.backend()
        b.names = [PARTS[3], PARTS[5], PARTS[1], PARTS[0]]
        b.lower = [np.full(n, -10.) for n in (7, 7, 4, 3)]
        b.upper = [np.full(n, 10.) for n in (7, 7, 4, 3)]
        b.velocity_limits = [np.ones(n) for n in (7, 7, 4, 3)]
        q = [np.ones(n)*.1 for n in (7, 7, 4, 3)]
        b.send(q, [np.zeros(n) for n in (7, 7, 4, 3)], .02)
        args, kwargs = b.bot.set_joints_position.call_args
        self.assertEqual(args[0], b.names)
        self.assertEqual([len(x) for x in args[1]], [7, 7, 4, 3])
        self.assertFalse(kwargs['use_wbc'])

    def test_lag_bypass_rejected_for_real_before_any_client(self):
        from teleop.sdk_collect import collect
        with patch('teleop.sdk_collect.load_toolkit') as load:
            with self.assertRaisesRegex(ValueError, 'only supported for simulation'):
                collect(SimpleNamespace(disable_base_lag_check=True, backend='real'))
            load.assert_not_called()

    def test_urdf_policy_rejected_for_real_before_any_client(self):
        from teleop.sdk_collect import collect
        with patch('teleop.sdk_collect.load_toolkit') as load:
            with self.assertRaisesRegex(ValueError, 'only supported for simulation'):
                collect(SimpleNamespace(disable_base_lag_check=False, backend='real', limit_policy='urdf'))
            load.assert_not_called()

    def test_coordinated_rejected_for_real_before_any_client(self):
        from teleop.sdk_collect import collect
        with patch('teleop.sdk_collect.load_toolkit') as load:
            with self.assertRaisesRegex(ValueError, 'only supported for Astribot simulation'):
                collect(SimpleNamespace(disable_base_lag_check=False, backend='real',
                                        with_base=True, with_torso=True, motion_profile='coordinated'))
            load.assert_not_called()

    def test_urdf_commands_and_exit_hold_use_only_native_position_range(self):
        b = self.backend()
        b.limit_policy = 'urdf'
        b.native_joint_limits = {'astribot_arm_left_joint_6': {'lower': -.755, 'upper': .744, 'velocity': 5.}}
        q = [np.zeros(n) for n in (7, 7, 3)]
        q[0][5] = -.7560550307703281
        velocity = [np.zeros(n) for n in (7, 7, 3)]
        velocity[0][5] = 2.0  # greater than the old wrapper's artificial 1 rad/s
        b.send(q, velocity, .02)
        self.assertEqual(b.bot.set_joints_position.call_args.args[1][0][5], -.755)
        self.assertEqual(q[0][5], -.7560550307703281)  # raw feedback stays unchanged
        b.read = Mock(return_value=SimpleNamespace(position=[np.zeros(n) for n in DOFS]))
        b.read.return_value.position[3][5] = -.7560550307703281
        self.assertTrue(b.hold())
        args, kwargs = b.bot.set_joints_position.call_args
        self.assertEqual(args[1][0][5], -.755)
        self.assertNotIn('velocity', kwargs)
        velocity[0][0] = np.nan
        with self.assertRaisesRegex(ValueError, 'nonfinite'):
            b.send(q, velocity, .02)

    def test_no_send_on_stale_feedback_bad_dimensions_or_missing_lease(self):
        b = self.backend()
        q = [np.zeros(n) for n in (7, 7, 3)]
        b.witness.snapshot.side_effect = TimeoutError('stale')
        with self.assertRaises(TimeoutError):b.send(q, q, .02)
        b.bot.set_joints_position.assert_not_called()
        b.witness.snapshot.side_effect = None
        with self.assertRaises(ValueError):b.send(q[:2], q[:2], .02)
        b.acquired = False
        with self.assertRaises(RuntimeError):b.send(q, q, .02)
        b.bot.set_joints_position.assert_not_called()

    def test_denied_lease_does_not_arm(self):
        b = self.backend()
        b.acquired = False
        b.bot.acquire_control.return_value = {'granted': False}
        with self.assertRaises(RuntimeError):b.acquire()
        self.assertFalse(b.acquired)

    def test_wrong_sdk_rejected_before_witness_or_client(self):
        with patch.dict('os.environ', {'ASTRIBOT_ON_SIMULATION_MODE': '0'}), \
             patch('teleop.sdk_backend.metadata.distribution', return_value=SimpleNamespace(version='0.0.0')), \
             patch('teleop.sdk_backend.StateWitness') as witness:
            with self.assertRaisesRegex(RuntimeError, 'SDK 3.1.3 required'):
                SDKBackend('real')
        witness.assert_not_called()

    def test_sdk_313_defers_startup_lease_until_explicit_acquire(self):
        requests = []

        class SDK313:
            def __init__(self, **kwargs):
                self.acquire_control()  # The real 3.1.3 constructor does this.

            def acquire_control(self, objects=None, **kwargs):
                requests.append(objects)
                return {'granted': True, 'lease_id': 'test-lease'}

            def get_control_rights_status(self):
                return {'has_control': bool(requests)}

            def get_dof(self, names):
                return DOFS

            def get_joints_position_limit(self, names):
                return ([[-1.] * 7] * len(names), [[1.] * 7] * len(names))

            def get_joints_velocity_limit(self, names):
                return [[1.] * 7] * len(names)

        with patch.dict('os.environ', {'ASTRIBOT_ON_SIMULATION_MODE': '0'}), \
             patch('teleop.sdk_backend.metadata.distribution', return_value=SimpleNamespace(version='3.1.3')), \
             patch.dict('sys.modules', {'astribot_sdk': SimpleNamespace(Astribot=SDK313)}), \
             patch('teleop.sdk_backend.StateWitness'):
            b = SDKBackend('real')
            self.assertEqual(requests, [])
            self.assertFalse(b.acquired)
            b.acquire()
            self.assertEqual(requests, [[PARTS[3], PARTS[5]]])
            self.assertTrue(b.acquired)

    def witness(self):
        w = StateWitness.__new__(StateWitness)
        w.lock = threading.Lock()
        w.samples = {n: deque(maxlen=30) for n in PARTS}
        w.fault = None
        w.mode, w.timeout = 'simulation', .3
        return w

    def test_source_mode_and_stale_stamp(self):
        w = self.witness()
        m = SimpleNamespace(header=SimpleNamespace(frame_id='simulation', stamp=SimpleNamespace(sec=1, nanosec=0)), position=[0]*3)
        w.receive(PARTS[0], m)
        before = w.samples[PARTS[0]][-1][0]
        w.receive(PARTS[0], m)
        self.assertEqual(before, w.samples[PARTS[0]][-1][0])
        m.header.frame_id = 'real'
        w.receive(PARTS[0], m)
        with self.assertRaises(RuntimeError):w.snapshot()


class EpisodeFailureTests(unittest.TestCase):
    def test_flush_failure_never_marks_episode_complete(self):
        from teleop.sdk_collect import EpisodeWriter
        with tempfile.TemporaryDirectory() as tmp:
            writer = EpisodeWriter(Path(tmp) / 'episode', {}, Mock())
            writer.xr.flush = Mock(side_effect=OSError('disk full'))
            with self.assertRaises(OSError):
                writer.close('complete')
            metadata = json.loads((writer.path / 'metadata.json').read_text())
            self.assertEqual(metadata['status'], 'failed')
            self.assertIn('disk full', metadata['error'])


if __name__ == '__main__':
    unittest.main()
