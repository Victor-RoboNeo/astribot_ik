import unittest
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.mink_player import MinkRobot
from teleop.sdk_backend import FeedbackIK
from teleop.trajectory import Pose


HOME = {'astribot_torso': [.26, -.52, .26, 0.],
        'astribot_arm_left': [.133, -.566, -1.523, 1.822, -.556, -.084, .113],
        'astribot_arm_right': [-.133, -.566, 1.523, 1.822, .556, -.084, -.113]}
INITIAL = {f'{part}_joint_{i}': value for part, values in HOME.items()
           for i, value in enumerate(values, 1)}


def robot(profile='arms-first'):
    r = MinkRobot('t1', INITIAL, with_base=True, with_torso=True,
                  limit_policy='urdf', motion_profile=profile)
    FeedbackIK(r)  # identical commanded/frozen joint policy to the SDK collector
    return r


def torso_position(r):
    base = r.configuration.get_transform_frame_to_world('chassis_base', 'body')
    return (base.inverse() @ r.configuration.get_transform_frame_to_world(
        'astribot_torso_link_4', 'body')).translation()


def track(offset, enabled=(True, True), profile='arms-first'):
    r = robot(profile); start = r.poses(); q0 = r.configuration.q.copy(); torso0 = torso_position(r)
    joint_ids = [r.model.joint(n).id for n in r.controlled_joint_names]
    qids = r.model.jnt_qposadr[joint_ids]; dids = r.model.jnt_dofadr[joint_ids]
    bounds = r.model.jnt_range[joint_ids]
    speeds = np.array([r.native_joint_limits[n]['velocity'] for n in r.controlled_joint_names])
    violations = []; frozen_error = 0.; worst_error = 0.
    for i in range(210):
        u = min(i / 120, 1.); s = u * u * (3 - 2 * u)
        targets = tuple(Pose(p.position + np.asarray(offset) * s, p.quaternion.copy()) if on else p
                        for p, on in zip(start, enabled))
        diagnostic = r.step(targets, 1/30, enabled)
        q, dq = r.configuration.q[qids], r.data.qvel[dids]
        violations.append(max(float(np.max(bounds[:, 0]-q)), float(np.max(q-bounds[:, 1])),
                              float(np.max(np.abs(dq)-speeds))))
        worst_error = max(worst_error, max(diagnostic[0]))
        frozen_error = max(frozen_error, float(np.max(np.abs(r.data.qvel[r.frozen]))))
    return {'robot': r, 'base': np.linalg.norm(r.configuration.q[r.base_qadr:r.base_qadr+2] - q0[r.base_qadr:r.base_qadr+2]),
            'torso': torso_position(r)-torso0, 'torso_joints': r.configuration.q[r.torso_qids]-q0[r.torso_qids],
            'arm': np.max(np.abs(r.configuration.q[r.qids]-q0[r.qids])),
            'error': [np.linalg.norm(p.position-t.position) for p, t in zip(r.poses(), targets)],
            'worst_error': worst_error, 'violation': max(violations), 'frozen_error': frozen_error}


class MotionAllocationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.small = track([.025, 0, 0], (True, False))
        cls.forward = track([.3, 0, 0])
        cls.down = track([0, 0, -.25])
        cls.side = track([0, .18, 0])
        cls.old_forward = track([.3, 0, 0], profile='legacy')

    def test_small_motion_prefers_arms_and_preserves_inactive_eef(self):
        self.assertLess(self.small['base'], .0005)
        self.assertLess(np.linalg.norm(self.small['torso']), .003)
        self.assertGreater(self.small['arm'], .05)
        self.assertLess(self.small['error'][1], .0005)

    def test_large_forward_motion_uses_waist_before_base(self):
        self.assertGreater(self.old_forward['base'], .25)
        self.assertLess(self.forward['base'], .01)
        self.assertGreater(self.forward['torso'][0], .1)
        self.assertLess(self.forward['worst_error'], .01)

    def test_vertical_down_motion_lowers_waist_without_base_compensation(self):
        self.assertLess(self.down['torso'][2], -.15)
        self.assertLess(abs(self.down['torso'][0]), .03)
        self.assertLess(self.down['base'], .01)
        self.assertLess(self.down['worst_error'], .01)

    def test_sideways_motion_recruits_waist_yaw(self):
        self.assertGreater(abs(self.side['torso_joints'][3]), .03)
        self.assertLess(self.side['base'], .05)
        self.assertLess(max(self.side['error']), .02)

    def test_native_limits_and_frozen_dofs_still_hold_without_added_limits(self):
        for result in [self.small, self.forward, self.down, self.side]:
            self.assertLessEqual(result['violation'], 1e-7)
            self.assertLessEqual(result['frozen_error'], 1e-8)
            self.assertEqual([type(v).__name__ for v in result['robot'].limits],
                             ['ConfigurationLimit', 'VelocityLimit'])

    def test_no_head_task_and_head_joint_pose_does_not_bias_solution(self):
        a, b = robot(), robot()
        q = b.configuration.q.copy()
        q[b.model.joint('astribot_head_joint_1').qposadr[0]] = .6
        q[b.model.joint('astribot_head_joint_2').qposadr[0]] = -.2
        b.configuration.update(q)
        targets = tuple(Pose(p.position + [.1, 0, -.05], p.quaternion.copy()) for p in a.poses())
        for r in [a, b]:
            r.step(targets, 1/30)
            self.assertFalse(r.motion_policy.provenance['head_task'])
            self.assertEqual([t.frame_name for t in r.tasks], ['arm_left_tool', 'arm_right_tool'])
        np.testing.assert_allclose(a.data.qvel[np.r_[a.dids,a.torso_dids,a.base_dids]],
                                   b.data.qvel[np.r_[b.dids,b.torso_dids,b.base_dids]], atol=1e-9)

    def test_sdk_initialization_uses_measured_pose_as_comfort_reference(self):
        r = robot(); ik = FeedbackIK(r)
        feedback = SimpleNamespace(position=[np.zeros(3), np.array(HOME['astribot_torso']), np.zeros(2),
            np.array(HOME['astribot_arm_left']), np.zeros(1), np.array(HOME['astribot_arm_right']), np.zeros(1)])
        feedback.position[3][0] += .1
        measured = ik.update(feedback, initialize=True)
        np.testing.assert_allclose(r.motion_policy.reference_q, measured)


if __name__ == '__main__':
    unittest.main()
