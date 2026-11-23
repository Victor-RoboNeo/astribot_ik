import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from teleop.mink_player import MinkRobot
from teleop.sdk_backend import FeedbackIK
from teleop.tests.test_motion_priority import INITIAL
from teleop.trajectory import Pose


def robot(balance=True):
    r = MinkRobot('t1', INITIAL, with_base=True, with_torso=True,
                  limit_policy='urdf', motion_profile='hommi', balance=balance)
    FeedbackIK(r)
    return r


class HoMMITests(unittest.TestCase):
    def test_uses_cloned_factory_native_limits_and_no_head_or_old_springs(self):
        r = robot(); p = r.motion_policy; u = p.upstream
        self.assertEqual(Path(u._build_reusable_tasks.__code__.co_filename).resolve(),
                         Path(p.provenance['upstream_source']))
        self.assertFalse(hasattr(u, '_head_task'))
        self.assertFalse(hasattr(p, 'eef_springs'))
        np.testing.assert_allclose(r.tasks[0].cost, 1.)
        np.testing.assert_allclose(u._nominal_posture_task.cost[r.dids], .05)
        np.testing.assert_allclose(u._current_posture_task.cost[r.dids], .005)
        self.assertEqual([type(x).__name__ for x in r.limits],
                         ['ConfigurationLimit', 'VelocityLimit', 'SupportBalance'])
        before = r.configuration.q.copy()
        p.prepare(r.poses(), 1/30, (False, False))
        np.testing.assert_array_equal(r.configuration.q, before)
        self.assertFalse(p.can_settle(True))

    def test_head_pose_is_not_an_ik_target(self):
        a, b = robot(False), robot(False)
        q = b.configuration.q.copy()
        for i in (1, 2):q[b.model.joint(f'astribot_head_joint_{i}').qposadr[0]] += .1
        b.configuration.update(q)
        targets = tuple(Pose(p.position+[.02,0,-.03],p.quaternion) for p in a.poses())
        a.step(targets,1/30); b.step(targets,1/30)
        np.testing.assert_allclose(a.configuration.q[np.r_[a.qids,a.torso_qids]],
                                   b.configuration.q[np.r_[b.qids,b.torso_qids]], atol=1e-9)

    def test_single_hand_tracks_while_released_hand_stays_world_fixed(self):
        r=robot(); start=r.poses(); original=[p.as_list() for p in start]
        for i in range(180):
            u=min((i+1)/120,1); s=u*u*(3-2*u)
            targets=(Pose(start[0].position+[.04*s,0,.015*s],start[0].quaternion),start[1])
            r.step(targets,1/30,(True,False))
            self.assertGreaterEqual(r.balance.diagnostics['predicted_zmp_margin_m'],-5e-6)
        self.assertLess(np.linalg.norm(r.poses()[1].position-start[1].position),.0005)
        self.assertLess(np.linalg.norm(r.poses()[0].position-targets[0].position),.001)
        np.testing.assert_array_equal([p.as_list() for p in start],original)
        self.assertTrue(r.motion_policy.can_settle(True))
        r.motion_policy.cancel_elastic()
        self.assertFalse(r.motion_policy.can_settle(True))

    def test_forward_uses_base_with_balanced_native_commands(self):
        r=robot(); start=r.poses(); q0=r.configuration.q.copy()
        for i in range(210):
            u=min((i+1)/180,1);s=u*u*(3-2*u)
            targets=tuple(Pose(p.position+[.3*s,0,0],p.quaternion) for p in start)
            r.step(targets,1/30)
            self.assertGreaterEqual(r.balance.diagnostics['command_margin_m'],-1e-6)
            self.assertGreaterEqual(r.balance.diagnostics['predicted_zmp_margin_m'],-5e-6)
            self.assertLess(abs(r.configuration.q[r.torso_qids[:3]].sum()),1e-7)
            for name,bounds in r.native_joint_limits.items():
                j=r.model.joint(name);value=r.configuration.q[j.qposadr[0]]
                self.assertGreaterEqual(value,bounds['lower']-1e-7)
                self.assertLessEqual(value,bounds['upper']+1e-7)
                self.assertLessEqual(abs(r.data.qvel[j.dofadr[0]]),bounds['velocity']+1e-7)
        self.assertGreater(r.configuration.q[r.base_qadr]-q0[r.base_qadr],.25)
        self.assertLess(max(np.linalg.norm(a.position-b.position) for a,b in zip(r.poses(),targets)),.001)

    def test_crouch_returns_and_preserves_pitch_coupling(self):
        r=robot(); start=r.poses(); q0=r.configuration.q.copy()
        z0=r.configuration.get_transform('astribot_torso_link_4','body','chassis_base','body').translation()[2]
        lowest=0.
        for i in range(840):
            t=(i+1)/30;u=t/9 if t<=9 else 1 if t<=11 else max(0,1-(t-11)/9);s=u*u*(3-2*u)
            targets=tuple(Pose(p.position+[0,0,-.4*s],p.quaternion) for p in start)
            r.step(targets,1/30,(True,True) if t<=20 else (False,False))
            z=r.configuration.get_transform('astribot_torso_link_4','body','chassis_base','body').translation()[2]
            lowest=min(lowest,z-z0)
            self.assertLess(abs(r.motion_policy.pitch.compute_error(r.configuration)[0]),1e-7)
            self.assertGreaterEqual(r.balance.diagnostics['predicted_zmp_margin_m'],-5e-6)
        self.assertLess(lowest,-.18)
        self.assertLess(abs(z-z0),.015)
        self.assertLess(max(np.linalg.norm(a.position-b.position) for a,b in zip(r.poses(),start)),.001)
        self.assertLess(np.max(abs(r.configuration.q[r.qids[[3,10]]]-q0[r.qids[[3,10]]])),.04)

    def test_braking_has_priority_over_posture_coupling(self):
        r=robot();q=r.configuration.q.copy();q[r.torso_qids[0]]+=.02
        r.configuration.update(q);r.balance.set_measured(q,np.zeros(r.model.nv))
        r.motion_policy.settle_armed=True;r.motion_policy.cancel_elastic()
        with patch.object(r.motion_policy,'prepare',side_effect=AssertionError('brake must bypass posture tasks')):
            r.step(r.poses(),1/30,(False,False),brake=True,hold_q=q)
        self.assertTrue(r.balance.diagnostics['braking'])
        self.assertFalse(r.balance.diagnostics['kinematic_constraints_active'])
        self.assertGreaterEqual(r.balance.diagnostics['predicted_zmp_margin_m'],-5e-6)

    def test_body_history_is_cleared_by_b_and_only_accepts_verified_commands(self):
        r=robot(); p=r.motion_policy
        targets=tuple(Pose(x.position+[.04,0,0],x.quaternion) for x in r.poses())
        r.step(targets,1/30)
        np.testing.assert_array_equal(p.body_motion.previous,r.data.qvel[p.body_motion.ids])
        self.assertGreater(np.linalg.norm(p.body_motion.previous),0.)
        before=p.body_motion.previous.copy()
        with patch.object(r.balance,'solve',side_effect=RuntimeError('rejected')):
            with self.assertRaises(RuntimeError):r.step(targets,1/30)
        np.testing.assert_array_equal(p.body_motion.previous,before)
        p.cancel_elastic()
        np.testing.assert_array_equal(p.body_motion.previous,0.)
        self.assertFalse(p.can_settle(True))

    def test_backtracking_keeps_nonzero_measured_pitch_correction(self):
        r=robot(); q=r.configuration.q.copy(); q[r.torso_qids[0]]+=.02
        r.configuration.update(q); r.balance.set_measured(q,np.zeros(r.model.nv))
        dt=1/30; p=r.motion_policy; extra=p.prepare(r.poses(),dt,(True,True))
        correction=-p.pitch.gain*p.pitch.compute_error(r.configuration)[0]/dt
        candidate=np.zeros(r.model.nv)
        candidate[r.torso_dids[0]]=correction
        candidate[r.base_dids[0]]=.02
        with patch.object(r.mink,'solve_ik',return_value=candidate) as solve, \
             patch.object(r.balance,'validate',side_effect=lambda q,v,dt:(abs(v[r.base_dids[0]])<.018,{})):
            v=r.balance.solve(extra,dt,r.limits,[r.freeze,p.pitch])
        self.assertEqual(solve.call_count,1)
        self.assertTrue(r.balance.diagnostics['kinematic_constraints_active'])
        self.assertFalse(r.balance.diagnostics['braking'])
        self.assertGreater(v[r.base_dids[0]],0.)
        self.assertLess(v[r.base_dids[0]],.018)
        self.assertAlmostEqual(v[r.torso_dids[:3]].sum(),correction,places=10)


if __name__=='__main__':unittest.main()
