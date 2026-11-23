import unittest
import mujoco
import numpy as np
from teleop.mink_player import MinkRobot
from teleop.sdk_backend import FeedbackIK
from teleop.tests.test_motion_priority import INITIAL,torso_position
from teleop.trajectory import Pose


def robot():
    r=MinkRobot('t1',INITIAL,with_base=True,with_torso=True,limit_policy='urdf',
                motion_profile='arms-first',balance=True)
    FeedbackIK(r)
    return r


class EEFComfortTests(unittest.TestCase):
    def test_extreme_startup_is_not_the_elbow_spring_rest_angle(self):
        r=robot();p=r.motion_policy;q=r.configuration.q.copy();before=q.copy()
        ids=r.qids[[3,10]];q[ids]=p.elbow_mid+p.elbow_half_span*np.array([-0.98,0.98])
        p.set_reference(q)
        target=np.array(p.provenance['elbow_spring_reference_rad'])
        self.assertTrue(np.all(abs(target-p.elbow_mid)<=.5*p.elbow_half_span+1e-12))
        np.testing.assert_array_equal(r.configuration.q,before)
        self.assertEqual([type(limit).__name__ for limit in r.limits],
                         ['ConfigurationLimit','VelocityLimit','SupportBalance'])

    def test_nonlinear_spring_jacobian_matches_central_difference(self):
        r=robot();q=r.configuration.q.copy()
        q[r.qids[1]]+=.13;q[r.qids[3]]-=.25;q[r.torso_qids[0]]+=.1
        q[r.base_qadr:r.base_qadr+2]=[1.2,-.7]
        q[r.base_qadr+3:r.base_qadr+7]=[np.cos(.4),0,0,np.sin(.4)]
        r.configuration.update(q)
        for spring in r.motion_policy.eef_springs:
            jac=spring.compute_jacobian(r.configuration)
            for dof in np.r_[r.dids,r.torso_dids,r.base_dids]:
                errors=[]
                for sign in [-1,1]:
                    v=np.zeros(r.model.nv);v[dof]=sign
                    p=q.copy();mujoco.mj_integratePos(r.model,p,v,1e-6)
                    r.configuration.update(p);errors.append(spring.compute_error(r.configuration))
                np.testing.assert_allclose((errors[1]-errors[0])/2e-6,jac[:,dof],atol=2e-7)
            r.configuration.update(q)
            np.testing.assert_allclose(jac[:,r.base_dids],0,atol=1e-10)

    def test_down_and_up_restores_waist_and_comfortable_elbows(self):
        r=robot();start=r.poses();torso0=torso_position(r);q0=r.configuration.q.copy()
        for i in range(840):
            t=(i+1)/30;u=t/8 if t<=8 else 1. if t<=10 else max(0.,1-(t-10)/8)
            s=u*u*(3-2*u)
            target=tuple(Pose(p.position+[0,0,-.4*s],p.quaternion) for p in start)
            r.step(target,1/30,(True,True) if t<=18 else (False,False))
            if i==299:self.assertLess((torso_position(r)-torso0)[2],-.3)
            self.assertGreaterEqual(r.balance.diagnostics['command_margin_m'],-1e-6)
            self.assertGreaterEqual(r.balance.diagnostics['predicted_zmp_margin_m'],-5e-6)
        self.assertLess(abs((torso_position(r)-torso0)[2]),.03)
        self.assertLess(abs((torso_position(r)-torso0)[0]),.02)
        self.assertLess(np.max(abs(r.configuration.q[r.qids[[3,10]]]-q0[r.qids[[3,10]]])),.15)
        self.assertLess(max(np.linalg.norm(a.position-b.position) for a,b in zip(r.poses(),start)),.001)

    def test_folded_arms_relax_without_moving_world_hand_targets(self):
        r=robot();q=r.configuration.q.copy()
        q[r.torso_qids]=[.312,-.198,.114,.022]
        q[r.qids[[3,10]]]=[2.24,2.36]
        r.configuration.update(q);r.balance.set_measured(q,np.zeros(r.model.nv))
        targets=r.poses();copies=[p.position.copy() for p in targets]
        r.motion_policy.elastic_armed=True;r.motion_policy.last_targets=targets
        for _ in range(180):r.step(targets,1/30,(False,False))
        self.assertLess(max(r.configuration.q[r.qids[[3,10]]]),2.1)
        self.assertLess(max(np.linalg.norm(a.position-b.position) for a,b in zip(r.poses(),targets)),.005)
        for target,before in zip(targets,copies):np.testing.assert_array_equal(target.position,before)
        r.motion_policy.cancel_elastic()
        self.assertFalse(r.motion_policy.can_settle(True))

    def test_small_single_hand_motion_does_not_drag_chassis(self):
        r=robot();start=r.poses();q0=r.configuration.q.copy()
        for i in range(240):
            u=min((i+1)/120,1);s=u*u*(3-2*u)
            targets=(Pose(start[0].position+[.025*s,0,0],start[0].quaternion),start[1])
            r.step(targets,1/30,(True,False))
        self.assertLess(np.linalg.norm(r.configuration.q[r.base_qadr:r.base_qadr+2]-q0[r.base_qadr:r.base_qadr+2]),.001)
        self.assertLess(np.linalg.norm(r.poses()[1].position-start[1].position),.0005)

    def test_nearly_straight_arms_regain_bend_with_fixed_hand_targets(self):
        r=robot();q=r.configuration.q.copy();q[r.qids[[3,10]]]=.15
        r.configuration.update(q);r.balance.set_measured(q,np.zeros(r.model.nv))
        targets=r.poses();r.motion_policy.elastic_armed=True;r.motion_policy.last_targets=targets
        for _ in range(180):r.step(targets,1/30,(False,False))
        self.assertGreater(min(r.configuration.q[r.qids[[3,10]]]),.4)
        self.assertLess(max(np.linalg.norm(a.position-b.position) for a,b in zip(r.poses(),targets)),.005)


if __name__=='__main__':unittest.main()
