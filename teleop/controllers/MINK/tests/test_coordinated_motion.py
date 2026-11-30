"""Behavior checks against the real T1 kinematic model and Mink solver."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.coordinated_reach import DirectionalReachProbe
from teleop import ROOT
from teleop.controllers.MINK.tests.fixtures import HOME, INITIAL, make_robot as robot, torso_position
from teleop.trajectory import Pose


DT = 1 / 30


def translate(start, offsets, fraction):
    return tuple(Pose(p.position + np.asarray(offset) * fraction, p.quaternion.copy())
                 for p, offset in zip(start, offsets))


def rotate_positions(start, center, angle, fraction):
    rotation = Rotation.from_rotvec([0., 0., angle * fraction])
    return tuple(Pose(center + rotation.apply(p.position - center),
                      p.quaternion.copy())
                 for p in start)


def twist_wrists(start, angles, fraction, forward=0.):
    return tuple(Pose(p.position + [forward * fraction, 0., 0.],
                      (Rotation.from_rotvec([0., 0., angle * fraction]) *
                       Rotation.from_quat(p.quaternion)).as_quat())
                 for p, angle in zip(start, angles))


def track(target_builder, enabled=(True, True), ramp_steps=90, settle_steps=30,
          initial_joints=None, r=None):
    """Run smooth world targets and retain extrema, not only the final pose."""
    if r is None:
        r = robot(initial_joints)
    start = r.poses()
    initial_q = r.configuration.q.copy()
    initial_torso = torso_position(r)
    joint_ids = [r.model.joint(name).id for name in r.controlled_joint_names]
    qids = r.model.jnt_qposadr[joint_ids]
    dids = r.model.jnt_dofadr[joint_ids]
    bounds = r.model.jnt_range[joint_ids]
    speeds = np.asarray([r.native_joint_limits[name]['velocity']
                         for name in r.controlled_joint_names])
    records = []
    solve_ms = []
    violation = frozen_velocity = frozen_position = target_mutation = 0.
    max_position_error = np.zeros(2)
    for step in range(ramp_steps + settle_steps):
        u = min(step / ramp_steps, 1.)
        fraction = u ** 3 * (10 - 15 * u + 6 * u * u)
        targets = target_builder(start, fraction)
        snapshots = [np.asarray(p.as_list()) for p in targets]
        position_error, orientation_error, elapsed_ms, _ = r.step(targets, DT, enabled)
        solve_ms.append(float(elapsed_ms))
        max_position_error = np.maximum(max_position_error, position_error)
        q, velocity = r.configuration.q[qids], r.data.qvel[dids]
        violation = max(violation, float(np.max(bounds[:, 0] - q)),
                        float(np.max(q - bounds[:, 1])),
                        float(np.max(np.abs(velocity) - speeds)))
        frozen_velocity = max(frozen_velocity,
                              float(np.max(np.abs(r.data.qvel[r.frozen]))))
        delta = np.empty(r.model.nv)
        r.mj.mj_differentiatePos(r.model, delta, 1., initial_q, r.configuration.q)
        frozen_position = max(frozen_position, float(np.max(np.abs(delta[r.frozen]))))
        target_mutation = max(target_mutation, max(float(np.max(np.abs(
            np.asarray(p.as_list()) - saved))) for p, saved in zip(targets, snapshots)))
        records.append({
            'base': delta[r.base_dids].copy(),
            'torso': torso_position(r) - initial_torso,
            'torso_joints': r.configuration.q[r.torso_qids] - initial_q[r.torso_qids],
            'torso_angles': r.configuration.q[r.torso_qids[:3]].copy(),
            'diagnostics': r.motion_policy.diagnostics.copy(),
        })
    return {
        'robot': r, 'start': start, 'targets': targets, 'records': records,
        'base': records[-1]['base'], 'torso': records[-1]['torso'],
        'arm_change': float(np.max(np.abs(r.configuration.q[r.qids] - initial_q[r.qids]))),
        'max_position_error': max_position_error,
        'final_position_error': np.asarray([np.linalg.norm(p.position - target.position)
                                           for p, target in zip(r.poses(), targets)]),
        'final_orientation_error': orientation_error,
        'violation': violation, 'frozen_velocity': frozen_velocity,
        'frozen_position': frozen_position, 'target_mutation': target_mutation,
        'solve_ms': solve_ms,
    }


class CoordinatedMotionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.single = track(lambda start, s: translate(start, [[.04, 0., 0.], [0., 0., 0.]], s),
                           enabled=(True, False))
        cls.aligned = track(lambda start, s: translate(start, [[.18, 0., 0.], [.09, 0., 0.]], s))

        def pull_apart(start, fraction):
            # Opposite radial motion changes hand spacing without implying a
            # rigid yaw, unlike opposite tangential motion around their center.
            direction = start[0].position - start[1].position
            direction /= np.linalg.norm(direction)
            return translate(start, [.04 * direction, -.04 * direction], fraction)

        cls.opposite = track(pull_apart)
        r = robot()
        center = r.configuration.get_transform_frame_to_world('chassis_base', 'body').translation()
        cls.rotation = track(lambda start, s: rotate_positions(start, center, .2, s), r=r)

    def test_vertical_stroke_squats_and_rises_without_using_chassis(self):
        r = robot()
        start = r.poses()
        torso = r.model.body('astribot_torso_link_4').id
        initial_z = r.configuration.data.xpos[torso, 2]

        def smooth(u):
            u = np.clip(u, 0., 1.)
            return u**3 * (10. - 15.*u + 6.*u**2)

        torso_z, tilt, xy = [], [], []
        initial_xy = torso_position(r)[:2].copy()
        initial_torso = r.configuration.q[r.torso_qids[:3]].copy()
        for step in range(210):
            crouch = smooth(step/48.) - smooth((step-88)/48.)
            targets = translate(start, [[.025, 0., -.22]]*2, crouch)
            r.step(targets, DT)
            torso_z.append(r.configuration.data.xpos[torso, 2])
            xy.append(np.linalg.norm(torso_position(r)[:2]-initial_xy))
            chest_up = r.configuration.data.xmat[torso].reshape(3, 3)[:, 2]
            tilt.append(np.arctan2(np.linalg.norm(chest_up[:2]), chest_up[2]))
            if step == 87:
                fold = r.configuration.q[r.torso_qids[:3]] - initial_torso
            np.testing.assert_allclose(r.chassis_ramp.velocity, 0., atol=1e-8)
        self.assertLess(torso_z[87], initial_z - .035)
        self.assertGreater(torso_z[-1], torso_z[87] + .035)
        self.assertLess(abs(torso_z[-1] - initial_z), .025)
        self.assertLess(max(tilt), np.deg2rad(.1))
        self.assertLess(max(xy), .0005)
        self.assertGreater(fold[0], .10)
        self.assertLess(fold[1], -.20)
        self.assertGreater(fold[2], .10)
        for actual, target in zip(r.poses(), targets):
            self.assertLess(np.linalg.norm(actual.position - target.position), .006)

    def test_small_single_hand_motion_stays_in_arms_and_holds_inactive_eef(self):
        result = self.single
        self.assertLess(max(np.linalg.norm(row['base'][:2]) for row in result['records']), .0005)
        self.assertLess(max(np.linalg.norm(row['torso']) for row in result['records']), .003)
        self.assertGreater(result['arm_change'], .02)
        self.assertLess(result['max_position_error'][1], .001)
        self.assertLess(max(abs(row['base'][2]) for row in result['records']), 1e-8)
        self.assertLess(result['final_position_error'][0], .005)

    def test_paired_elbow_arcs_do_not_move_chassis(self):
        def wrist_arc(start, fraction):
            rotation = Rotation.from_rotvec([0., 0., .20 * fraction])
            lever = np.array([.145, 0., 0.])
            return tuple(Pose(p.position + rotation.apply(lever) - lever,
                              (rotation * Rotation.from_quat(p.quaternion)).as_quat())
                         for p in start)

        result = track(wrist_arc, ramp_steps=36, settle_steps=45)
        index = result['robot'].motion_policy.diagnostic_columns.index('base_active')
        self.assertFalse(any(row['diagnostics'][index] for row in result['records']))
        self.assertLess(max(np.linalg.norm(row['base']) for row in result['records']), 1e-8)
        self.assertLess(max(result['final_position_error']), .005)
        self.assertLess(max(result['final_orientation_error']), .02)

    def test_aligned_hands_assign_slower_common_motion_to_base(self):
        result = self.aligned
        forward = float(result['base'][0])
        # The faster hand's excess and the initial stroke below the planar
        # threshold stay in the arms. The rest follows the slower hand.
        remaining = .09 - result['robot'].motion_policy.cfg['base_translation_min_m']
        self.assertAlmostEqual(forward, remaining, delta=.02)
        self.assertLess(abs(result['base'][1]), .01)
        self.assertLess(abs(result['base'][2]), .02)
        self.assertLess(max(result['final_position_error']), .01)

    def test_opposite_radial_motion_has_no_common_body_translation(self):
        result = self.opposite
        self.assertLess(max(np.linalg.norm(row['base'][:2]) for row in result['records']), .0005)
        self.assertLess(max(abs(row['base'][2]) for row in result['records']), 1e-8)
        self.assertLess(max(np.linalg.norm(row['torso']) for row in result['records']), .003)
        self.assertLess(max(result['final_position_error']), .005)

    def test_base_centered_orbit_uses_yaw_with_wrist_orientation_fixed(self):
        result = self.rotation
        self.assertGreater(result['base'][2], .05)
        self.assertLess(result['base'][2], .3)
        self.assertLess(max(np.linalg.norm(row['base'][:2]) for row in result['records']), .0005)
        self.assertLess(max(abs(row['torso_joints'][3]) for row in result['records']), 1e-8)
        columns = result['robot'].motion_policy.diagnostic_columns
        rotation_index = columns.index('rotation_priority')
        self.assertTrue(any(row['diagnostics'][rotation_index] > .5 for row in result['records']))
        self.assertLess(max(result['final_position_error']), .02)
        self.assertLess(max(result['final_orientation_error']), .02)

    def test_small_fast_body_turn_keeps_chassis_still(self):
        def stroke(start, fraction):
            return rotate_positions(start, np.zeros(3), np.radians(6.), fraction)

        result = track(stroke, ramp_steps=12)
        records = result['records']
        policy = result['robot'].motion_policy
        detected = policy.diagnostic_columns.index('orbit_detected')
        self.assertTrue(any(row['diagnostics'][detected] for row in records))
        self.assertLess(max(np.linalg.norm(row['base']) for row in records), 1e-6)
        self.assertLess(max(np.linalg.norm(row['torso']) for row in records), .003)
        self.assertLess(max(result['final_position_error']), .01)

    def test_forward_translation_with_shared_wrist_twist_does_not_turn_base(self):
        result = track(lambda start, s: twist_wrists(start, (.2, .2), s, forward=.075))
        cols = result['robot'].motion_policy.diagnostic_columns
        diagnostics = np.asarray([row['diagnostics'] for row in result['records']])
        self.assertGreater(np.count_nonzero(diagnostics[:, cols.index('common_vx_m_s')] > .004), 10)
        self.assertFalse(diagnostics[:, cols.index('rotation_priority')].any())
        remaining = .075 - result['robot'].motion_policy.cfg['base_translation_min_m']
        self.assertAlmostEqual(result['base'][0], remaining, delta=.02)
        self.assertLess(max(abs(row['base'][2]) for row in result['records']), 1e-8)
        self.assertLess(max(result['final_position_error']), .01)
        self.assertLess(max(result['final_orientation_error']), .02)

    def test_two_wrists_turn_in_place_with_body_frozen(self):
        result = track(lambda start, s: twist_wrists(start, (.2, .2), s))
        np.testing.assert_allclose([row['base'] for row in result['records']], 0., atol=1e-8)
        np.testing.assert_allclose([row['torso_joints'] for row in result['records']], 0., atol=1e-8)
        self.assertGreater(result['arm_change'], .02)
        self.assertLess(max(result['final_orientation_error']), .02)

    def test_wrist_only_near_limit_does_not_recruit_body_even_when_target_stops(self):
        r = robot()
        def twist(start, fraction):
            return twist_wrists(start, (-np.pi/2, 0.), fraction)

        pose_reach = DirectionalReachProbe(r).evaluate(twist(r.poses(), 1.), sides=(0,))[0]
        policy = r.motion_policy
        self.assertGreater(pose_reach, .98)
        result = track(twist, r=r, enabled=(True, False), ramp_steps=120, settle_steps=45)
        cols = policy.diagnostic_columns
        diagnostics = np.asarray([row['diagnostics'] for row in result['records']])
        self.assertFalse(diagnostics[:, cols.index('left_reach_fraction')].any())
        self.assertFalse(diagnostics[:, cols.index('left_arm_shape_held')].any())
        self.assertFalse(diagnostics[:, cols.index('base_reach_rescue')].any())
        np.testing.assert_allclose([row['base'] for row in result['records']], 0., atol=1e-8)
        np.testing.assert_allclose([row['torso_joints'] for row in result['records']], 0., atol=1e-8)
        self.assertLess(result['max_position_error'][0], .003)
        self.assertLess(result['max_position_error'][1], .001)
        self.assertGreater(result['final_orientation_error'][0], .04)
        self.assertLessEqual(result['violation'], 1e-7)

    def test_all_scenarios_keep_native_limits_frozen_dofs_and_world_targets(self):
        for name in ('single', 'aligned', 'opposite', 'rotation'):
            with self.subTest(scenario=name):
                result = getattr(self, name)
                r = result['robot']
                self.assertLessEqual(result['violation'], 1e-7)
                self.assertLessEqual(result['frozen_velocity'], 1e-8)
                self.assertLessEqual(result['frozen_position'], 1e-8)
                self.assertEqual(result['target_mutation'], 0.)
                self.assertTrue(np.isfinite(r.configuration.q).all())
                self.assertTrue(np.isfinite(r.data.qvel).all())
                self.assertEqual([type(limit).__name__ for limit in r.limits],
                                 ['ConfigurationLimit', 'VelocityLimit', 'ChassisRateLimit', 'NativeChassisSpeedLimit'])
                self.assertEqual([task.frame_name for task in r.tasks],
                                 ['arm_left_tool', 'arm_right_tool'])
                self.assertFalse(r.motion_policy.provenance['head_task'])
                for index in (1, 2):
                    self.assertIn(int(r.model.joint(f'astribot_head_joint_{index}').dofadr[0]), r.frozen)
                self.assertIn(int(r.torso_dids[3]), r.frozen)

    def test_directional_reach_gate_recruits_body_above_ninety_percent(self):
        r = robot()
        start = r.poses()
        initial_q = r.configuration.q.copy()
        probe = DirectionalReachProbe(r)
        probe.evaluate(translate(start, [[.05, 0., 0.], [0., 0., 0.]], 1.), sides=(0,))
        boundary = float(probe.boundaries[0])
        self.assertGreater(boundary, .05)
        self.assertTrue(np.isfinite(boundary))
        np.testing.assert_array_equal(r.configuration.q, initial_q)
        self.assertEqual(probe.statuses[0], 'local-ik-boundary')

        columns = r.motion_policy.diagnostic_columns
        initial_torso = torso_position(r)
        observations = []
        inactive_error = 0.

        def advance(distance):
            nonlocal inactive_error
            targets = translate(start, [[distance, 0., 0.], [0., 0., 0.]], 1.)
            error, _, _, _ = r.step(targets, DT, (True, False))
            inactive_error = max(inactive_error, float(error[1]))
            observations.append({
                'diagnostic': dict(zip(columns, r.motion_policy.diagnostics)),
                'base_m': float(np.linalg.norm(r.configuration.q[
                    r.base_qadr:r.base_qadr + 2] - initial_q[r.base_qadr:r.base_qadr + 2])),
                'torso_m': float(np.linalg.norm(torso_position(r) - initial_torso)),
            })

        # Let the actual arm reach the first target, rather than interpreting
        # one large requested jump as proof that the arm has reached its limit.
        for step in range(121):
            u = min(step / 90, 1.)
            progress = u ** 3 * (10 - 15 * u + 6 * u * u)
            advance(.85 * boundary * progress)
        self.assertAlmostEqual(observations[-1]['diagnostic']['left_reach_fraction'], .85, delta=.03)
        self.assertTrue(all(row['diagnostic']['torso_active'] == 0. and
                            row['diagnostic']['base_active'] == 0. for row in observations))
        self.assertLess(max(row['base_m'] for row in observations), .0005)
        self.assertLess(max(row['torso_m'] for row in observations), .003)

        high_observations_start = len(observations)
        for step in range(91):
            u = min(step / 60, 1.)
            progress = u ** 3 * (10 - 15 * u + 6 * u * u)
            advance(boundary * (.85 + .2 * progress))
        active = [row for row in observations[high_observations_start:]
                  if row['diagnostic']['torso_active'] > .5 or
                  row['diagnostic']['base_active'] > .5]
        self.assertTrue(active, 'body never assisted the near-limit single-hand target')
        self.assertGreaterEqual(active[0]['diagnostic']['left_actual_reach_fraction'], .86)
        self.assertGreater(max(row['base_m'] for row in active) +
                           max(row['torso_m'] for row in active), .003)
        self.assertTrue(all(row['diagnostic']['torso_active'] == 0. for row in observations))
        self.assertLess(max(row['torso_m'] for row in observations), 1e-8)
        self.assertLess(inactive_error, .002)
        self.assertLess(abs(r.configuration.q[r.torso_qids[3]] - initial_q[r.torso_qids[3]]), 1e-8)

        # Compare the same target after chassis assistance changes the local
        # arm geometry, then after the operator actually retracts the target.
        policy = r.motion_policy
        self.assertTrue(policy.held[0])
        assisted = r.configuration.q.copy()
        assisted[r.base_qadr] += .3 * boundary
        r.configuration.update(assisted)
        policy.prepare(policy.previous_targets, DT, (True, False))
        self.assertLess(policy.reach.ratios[0], policy.cfg['arm_assist_release'])
        self.assertTrue(policy.held[0])
        policy.prepare(translate(start, [[.65*boundary, 0., 0.], [0., 0., 0.]], 1.),
                       DT, (True, False))
        self.assertFalse(policy.held[0])

    def test_far_single_hand_target_does_not_bypass_arm_first(self):
        r = robot()
        policy = r.motion_policy
        targets = translate(r.poses(), [[0., .32, 0.], [0., 0., 0.]], 1.)
        columns = policy.diagnostic_columns
        r.step(targets, DT, (True, False))
        first = dict(zip(columns, policy.diagnostics))
        self.assertGreater(first['left_reach_fraction'], .98)
        self.assertEqual(first['base_active'], 0.)
        self.assertEqual(first['torso_active'], 0.)
        for _ in range(25):
            r.step(targets, DT, (True, False))
            current = dict(zip(columns, policy.diagnostics))
            if current['base_active']:
                break
        else:
            self.fail('body never assisted after the arm extended')
        self.assertGreaterEqual(current['left_actual_reach_fraction'],
                                policy.cfg['arm_actual_activation_fraction'])
        self.assertTrue(policy.held[0])

    def test_mixed_small_motion_hands_off_directly_from_arm_to_base(self):
        # A small common forward component plus a large sideways difference.
        # Horizontal reach assistance uses the chassis; the waist stays fixed.
        result = track(lambda start, s: translate(start, [[.025, .32, 0.], [.025, -.09, 0.]], s),
                       ramp_steps=150, settle_steps=40)
        policy = result['robot'].motion_policy
        cols = policy.diagnostic_columns
        diagnostics = np.asarray([row['diagnostics'] for row in result['records']])
        modes = diagnostics[:, cols.index('mode')]
        rescue = np.flatnonzero(diagnostics[:, cols.index('base_reach_rescue')])
        self.assertGreater(len(rescue), 0, 'verified reach never handed off to the base')
        first = int(rescue[0])
        self.assertGreater(first, 0)
        self.assertEqual(modes[first - 1], policy.MODE['arms'])
        self.assertFalse(diagnostics[:, cols.index('torso_active')].any())
        self.assertEqual(modes[first], policy.MODE['reach-base'])
        self.assertGreaterEqual(diagnostics[first, cols.index('left_reach_fraction')],
                                policy.cfg['arm_assist_start'])
        self.assertLess(diagnostics[first, cols.index('left_actual_reach_fraction')],
                        .98)
        self.assertGreater(diagnostics[first, cols.index('common_vx_m_s')], .004)
        self.assertLess(max(diagnostics[:, cols.index('common_distance_m')]),
                        policy.cfg['common_distance_threshold_m'])
        self.assertLess(max(diagnostics[:, cols.index('common_jerk_m_s3')]),
                        policy.cfg['common_jerk_threshold_m_s3'])
        self.assertGreater(result['base'][1], .05)
        self.assertLess(max(result['final_position_error']), .005)
        self.assertLessEqual(result['violation'], 1e-7)
        self.assertLessEqual(result['frozen_position'], 1e-8)

    def test_mixed_motion_uses_distance_or_jerk_before_recruiting_base(self):
        def mixed_target(common_distance, radial_distance):
            def target(start, fraction):
                radial = start[0].position - start[1].position
                radial /= np.linalg.norm(radial)
                common = np.array([common_distance, 0., 0.])
                return translate(start, [common + radial_distance * radial,
                                         common - radial_distance * radial], fraction)
            return target

        small = track(mixed_target(.02, .03))
        columns = small['robot'].motion_policy.diagnostic_columns
        small_diagnostics = [dict(zip(columns, row['diagnostics'])) for row in small['records']]
        self.assertTrue(all(row['base_active'] == 0. for row in small_diagnostics))
        self.assertLess(max(np.linalg.norm(row['base'][:2]) for row in small['records']), .0005)
        self.assertLess(max(np.linalg.norm(row['torso']) for row in small['records']), .003)

        large = track(mixed_target(.16, .15))
        policy = large['robot'].motion_policy
        large_diagnostics = [dict(zip(policy.diagnostic_columns, row['diagnostics']))
                             for row in large['records']]
        distance_activations = [row for row in large_diagnostics
                               if row['mode'] == policy.MODE['mixed-base'] and
                               row['common_distance_m'] >= policy.cfg['common_distance_threshold_m']]
        self.assertTrue(distance_activations, 'large divergent motion never used the common-distance branch')
        self.assertGreater(large['base'][0], .01)

        # Short duration raises common jerk while keeping the total common
        # displacement safely below the separate distance threshold.
        quick = track(mixed_target(.065, .065), ramp_steps=18, settle_steps=30)
        policy = quick['robot'].motion_policy
        quick_diagnostics = [dict(zip(policy.diagnostic_columns, row['diagnostics']))
                             for row in quick['records']]
        jerk_activations = [row for row in quick_diagnostics
                            if row['mode'] == policy.MODE['mixed-base'] and
                            policy.cfg['jerk_min_distance_m'] <= row['common_distance_m'] <
                            policy.cfg['common_distance_threshold_m'] and
                            row['common_jerk_m_s3'] >= policy.cfg['common_jerk_threshold_m_s3']]
        self.assertTrue(jerk_activations, 'quick divergent motion never used the jerk branch')
        self.assertGreater(max(np.linalg.norm(row['base'][:2]) for row in quick['records']), .001)
        for name, result in [('small', small), ('large', large), ('quick', quick)]:
            with self.subTest(scenario=name):
                self.assertLessEqual(result['violation'], 1e-7)
                self.assertLessEqual(result['frozen_position'], 1e-8)
                self.assertEqual(result['target_mutation'], 0.)
                self.assertLess(max(result['final_position_error']), .015)

    def test_common_body_motion_preserves_selected_torso_pose_and_height(self):
        initial = dict(INITIAL)
        initial['astribot_torso_joint_1'] += .1
        nominal = np.asarray(HOME['astribot_torso'][:3])
        initial_error = np.linalg.norm(np.asarray([
            initial[f'astribot_torso_joint_{i}'] for i in range(1, 4)]) - nominal)
        result = track(lambda start, s: translate(start, [[.12, 0., 0.], [.12, 0., 0.]], s),
                       ramp_steps=90, settle_steps=120, initial_joints=initial)
        final_error = np.linalg.norm(result['records'][-1]['torso_angles'] - nominal)
        self.assertAlmostEqual(final_error, initial_error, delta=1e-8)
        np.testing.assert_allclose([row['torso_joints'] for row in result['records']], 0., atol=1e-8)
        self.assertGreater(result['base'][0], .05)
        self.assertLess(max(result['final_position_error']), .01)
        self.assertLess(max(abs(row['torso_joints'][3]) for row in result['records']), 1e-8)
        self.assertLessEqual(result['violation'], 1e-7)

    def test_same_single_hand_stroke_uses_body_only_at_speed(self):
        def stroke(start, amount):
            return translate(start, [[.09, .02, 0.], [0., 0., 0.]], amount)

        slow = track(stroke, ramp_steps=90, settle_steps=60, enabled=(True, False))
        quick = track(stroke, ramp_steps=17, settle_steps=60, enabled=(True, False))
        self.assertLess(max(np.linalg.norm(x['base'][:2]) for x in slow['records']), 1e-6)
        self.assertGreater(max(np.linalg.norm(x['base'][:2]) for x in quick['records']), .004)
        self.assertLess(max(np.linalg.norm(x['torso_joints'][:3]) for x in quick['records']), 1e-8)
        self.assertLess(quick['max_position_error'][1], .002)
        self.assertLessEqual(quick['violation'], 1e-7)

    def test_stalled_side_reach_hands_off_and_releases_on_retreat(self):
        r = robot()
        left, right = r.poses()
        policy = r.motion_policy
        cols = policy.diagnostic_columns
        d = np.array([.18, .98, 0.]); d *= .23/np.linalg.norm(d)
        rotation = Rotation.from_quat(left.quaternion)
        modes = []
        for step in range(420):
            t = step*DT
            def smooth(u):
                u = np.clip(u, 0., 1.)
                return u**3*(10.-15.*u+6.*u*u)
            retreat = smooth((t-8.8)/3.)
            shift = d*(smooth(t/5.)-retreat)
            turn = Rotation.from_rotvec([0.,0.,-.6*(smooth(t/3.7)-retreat)])
            target = Pose(left.position+shift, (turn*rotation).as_quat())
            r.step((target, right), DT, (True, False))
            diag = dict(zip(cols, policy.diagnostics))
            modes.append(int(diag['mode']))
            if diag['left_reach_stalled']:
                self.assertLess(diag['left_actual_reach_fraction'], policy.cfg['arm_actual_activation_fraction'])
            if step == 260:
                self.assertTrue(policy.held[0], 'stopping the input must not cancel reach assistance')
                self.assertLess(np.linalg.norm(r.poses()[0].position-target.position), .012)
                self.assertLess(np.linalg.norm(r.poses()[1].position-right.position), .002)
        self.assertIn(policy.MODE['reach-base'], modes)
        self.assertNotIn(policy.MODE['torso'], modes)
        self.assertFalse(policy.held.any())
        self.assertTrue(r.chassis_ramp.stopped())

    def test_headless_full_body_cli_uses_coordinated_by_default(self):
        with tempfile.TemporaryDirectory(prefix='coordinated-cli-') as temporary:
            stats_path = Path(temporary) / 'stats.json'
            completed = subprocess.run([
                sys.executable, '-m', 'teleop.controllers.MINK.mink_player', '--robot', 't1',
                '--with-base', '--with-torso', '--limit-policy', 'urdf',
                '--headless', '--hz', '30',
                '--duration', '.2', '--stats', str(stats_path),
            ], cwd=ROOT, capture_output=True, text=True, timeout=120)
            self.assertEqual(completed.returncode, 0, completed.stdout + completed.stderr)
            stats = json.loads(stats_path.read_text())
            self.assertEqual(stats['motion_profile'], 'coordinated')
            self.assertTrue(stats['base_enabled'])
            self.assertTrue(stats['torso_enabled'])
            self.assertGreater(stats['steps'], 0)
            self.assertLess(stats['max_frozen_dof_change'], 1e-8)


if __name__ == '__main__':
    unittest.main()
