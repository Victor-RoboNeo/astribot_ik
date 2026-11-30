import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import mujoco
import numpy as np

from teleop.controllers.MINK.balance import BalanceFault, relative_com
from teleop.controllers.MINK.sdk_ik import FeedbackIK
from teleop.controllers.MINK.tests.fixtures import make_robot
from teleop.simulation_state import SimulationStateReader, SimulationStateWriter, model_fingerprint
from teleop.trajectory import Pose


class BalanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.r = make_robot(balance=True)

    def setUp(self):
        self.r.reset()

    def test_relative_com_jacobian_matches_finite_difference_after_base_yaw(self):
        r = self.r
        q = r.configuration.q.copy(); a = r.base_qadr
        q[a:a+2] = [1.7, -.9]
        q[a+3:a+7] = [np.cos(.6), 0, 0, np.sin(.6)]
        r.configuration.update(q)
        com, jac = relative_com(r.model, r.configuration.data, r.balance.body, True)
        d = mujoco.MjData(r.model)
        for dof in np.r_[r.dids, r.torso_dids, r.base_dids]:
            velocity = np.zeros(r.model.nv); velocity[dof] = 1
            d.qpos[:] = q; mujoco.mj_integratePos(r.model, d.qpos, velocity, 1e-6)
            mujoco.mj_forward(r.model, d)
            numerical = (relative_com(r.model, d, r.balance.body)-com)/1e-6
            np.testing.assert_allclose(jac[:, dof], numerical, atol=1e-6)
        # Pure chassis translation cannot disguise an unsafe relative CoM.
        np.testing.assert_allclose(jac[:, r.base_dids[:2]], 0, atol=1e-12)

    def test_static_gravity_wrench_zmp_equals_mass_weighted_com(self):
        r = self.r
        valid, result = r.balance.validate(r.configuration.q, np.zeros(r.model.nv), 1/30)
        self.assertTrue(valid)
        com = relative_com(r.model, r.configuration.data, r.balance.body)
        np.testing.assert_allclose(result['predicted_zmp_local_xy'], com, atol=1e-10)
        self.assertAlmostEqual(result['predicted_normal_force_n'], r.balance.weight, places=6)

    def test_acceleration_can_be_unsafe_even_when_com_is_centered(self):
        r = self.r
        v = np.zeros(r.model.nv); v[r.base_dids[0]] = 1.
        valid, result = r.balance.validate(r.configuration.q, v, 1/30)
        self.assertGreater(result['command_margin_m'], .1)
        self.assertFalse(valid)
        self.assertLess(result['predicted_zmp_margin_m'], 0)

    def test_support_moves_with_the_base(self):
        r = self.r
        original = r.balance.check_state(r.configuration.data)
        q = r.configuration.q.copy(); q[r.base_qadr:r.base_qadr+2] = [2, -3]
        q[r.base_qadr+3:r.base_qadr+7] = [np.cos(.4), 0, 0, np.sin(.4)]
        r.configuration.update(q)
        self.assertAlmostEqual(r.balance.check_state(r.configuration.data), original, places=10)

    def test_missing_or_wrong_support_rejects_without_moving_configuration(self):
        r = self.r; before = r.configuration.q.copy()
        with self.assertRaises(BalanceFault):
            r.balance.set_measured(before, np.zeros(r.model.nv), [[2,2,0], [3,2,0], [2,3,0]])
        np.testing.assert_array_equal(r.configuration.q, before)

    def test_no_verified_solution_does_not_send_or_integrate_an_unsafe_fallback(self):
        r = self.r; before = r.configuration.q.copy()
        targets = tuple(Pose(p.position+[3,0,0], p.quaternion) for p in r.poses())
        with patch.object(r.balance, 'validate', return_value=(False, {})):
            with self.assertRaises(BalanceFault):r.step(targets, 1/30)
        np.testing.assert_array_equal(r.configuration.q, before)

    def test_sdk_base_reference_inverts_verified_gain_without_accumulating_error(self):
        r=self.r;ik=FeedbackIK(r)
        feedback=SimpleNamespace(position=[np.array([4.,5.,1.])])
        before=r.configuration.q.copy()
        with self.assertRaises(BalanceFault):ik.solve(r.poses(),feedback,1/30)
        np.testing.assert_array_equal(r.configuration.q,before)
        ik.base_position_gain=3.;ik.base_command=np.full(3,1000.)
        targets=tuple(Pose(p.position+[.6,0,0],p.quaternion) for p in r.poses())
        pos,vel,_=ik.solve(targets,feedback,1/30)
        np.testing.assert_allclose(3*(pos[-1]-feedback.position[0]),vel[-1],atol=1e-12)
        self.assertLess(np.linalg.norm(pos[-1]-feedback.position[0]),.1)

    def test_forward_motion_recruits_base_and_respects_support_at_every_step(self):
        r = self.r; start = r.poses(); base0 = r.configuration.q[r.base_qadr:r.base_qadr+2].copy()
        for i in range(360):
            u = min((i+1)/270, 1); s = u*u*(3-2*u)
            targets = tuple(Pose(p.position+[.9*s,0,0], p.quaternion) for p in start)
            r.step(targets, 1/30)
            info = r.balance.diagnostics
            self.assertGreaterEqual(info['command_margin_m'], -1e-6)
            self.assertGreaterEqual(info['command_capture_margin_m'], -1e-6)
            self.assertGreaterEqual(info['predicted_zmp_margin_m'], -5e-6)
            self.assertLessEqual(np.max(np.abs(r.data.qvel[r.frozen])), 1e-8)
            for name, bounds in r.native_joint_limits.items():
                joint = r.model.joint(name); value = r.configuration.q[joint.qposadr[0]]
                if 'lower' in bounds:
                    self.assertGreaterEqual(value, bounds['lower']-1e-7)
                    self.assertLessEqual(value, bounds['upper']+1e-7)
                self.assertLessEqual(abs(r.data.qvel[joint.dofadr[0]]), bounds['velocity']+1e-7)
        self.assertGreater(np.linalg.norm(r.configuration.q[r.base_qadr:r.base_qadr+2]-base0), .4)
        self.assertLess(max(np.linalg.norm(p.position-t.position) for p,t in zip(r.poses(),targets)), .005)
        # Release/B follows the same balance constraints, not an unchecked zero.
        for _ in range(15):
            r.step(r.poses(), 1/30, (False,False), brake=True)
            self.assertGreaterEqual(r.balance.diagnostics['predicted_zmp_margin_m'], -5e-6)

class PhysicsTelemetryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.r = make_robot(balance=True)

    def test_freshness_source_and_inertial_model_are_mandatory(self):
        r = self.r
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {'ROS_DOMAIN_ID':'87'}):
            path = Path(directory)/'sdk_simulation_state.json'
            profile = path.parent/'sdk_simulation_profile.json'
            profile.write_text(json.dumps({'pid': os.getpid(), 'ros_domain_id':'87'}))
            value = {'schema':'astribot-balance-state-v1', 'pid':os.getpid(), 'ros_domain_id':'87',
                     'model_fingerprint':model_fingerprint(r.model), 'monotonic_ns':time.monotonic_ns(),
                     'qpos':r.configuration.q.tolist(), 'qvel':np.zeros(r.model.nv).tolist(),
                     'support_world':[[.2,.2,0],[.2,-.2,0],[-.2,.2,0],[-.2,-.2,0]],
                     'support_gap_m':[0,0,0,0],
                     'support_wheels':['RF','LF','RR','LR']}
            reader = SimulationStateReader(path,r.model)
            path.write_text(json.dumps(value)); reader.read()
            for key, bad in [('schema','wrong'), ('monotonic_ns',0), ('ros_domain_id','25'),
                             ('model_fingerprint','wrong'), ('qpos',[0]),
                             ('qpos',[float('nan')]*r.model.nq), ('qvel',[0]),
                             ('support_world',[[0,0]]),
                             ('support_world',[[float('nan'),0,0]]*4),
                             ('support_gap_m',[0]),
                             ('support_gap_m',[float('nan'),0,0,0])]:
                broken = dict(value); broken[key] = bad
                path.write_text(json.dumps(broken))
                with self.subTest(key=key), self.assertRaises(BalanceFault):reader.read()

    def test_contact_count_and_positive_gaps_are_diagnostics_only(self):
        r = self.r
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {'ROS_DOMAIN_ID':'87'}):
            path = Path(directory)/'sdk_simulation_state.json'
            (path.parent/'sdk_simulation_profile.json').write_text(
                json.dumps({'pid':os.getpid(), 'ros_domain_id':'87'}))
            reader = SimulationStateReader(path, r.model)
            for count in (0, 2, 4):
                points = [[.2,.2,0], [.2,-.2,0], [-.2,.2,0], [-.2,-.2,0]][:count]
                gaps = [.00022244, .00020950, 0., 0.][:count]
                value = {'schema':'astribot-balance-state-v1', 'pid':os.getpid(),
                         'ros_domain_id':'87', 'model_fingerprint':model_fingerprint(r.model),
                         'monotonic_ns':time.monotonic_ns(), 'qpos':r.configuration.q.tolist(),
                         'qvel':np.zeros(r.model.nv).tolist(), 'support_world':points,
                         'support_gap_m':gaps, 'support_wheels':list(range(count))}
                path.write_text(json.dumps(value))
                with self.subTest(contact_count=count):
                    observed = reader.read()
                    self.assertEqual(observed['support_world'].shape, (count, 3))
                    np.testing.assert_array_equal(observed['support_gap_m'], gaps)
                    self.assertEqual(observed['support_wheels'], list(range(count)))

    def test_touching_unloaded_wheel_is_support_but_airborne_wheel_is_not(self):
        wheels = ''.join(f'<body name="wheel_{name}_Link" pos="{x} {y} 0">'
                         '<geom type="sphere" size=".05" mass="1"/></body>'
                         for name,x,y in [('RF',.2,-.2),('LF',.2,.2),('RR',-.2,-.2),('LR',-.2,.2)])
        model = mujoco.MjModel.from_xml_string('<mujoco><worldbody><geom name="floor" type="plane" size="2 2 .1"/>'
            '<body name="chassis_base" pos="0 0 .049999"><freejoint/>'+wheels+'</body></worldbody></mujoco>')
        data = mujoco.MjData(model);mujoco.mj_forward(model,data)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'state.json';writer=SimulationStateWriter(model,path)
            with patch('teleop.simulation_state.mujoco.mj_contactForce', side_effect=lambda m,d,i,f:f.fill(0)):
                writer.write(data)
            value=json.loads(path.read_text())
            self.assertEqual(len(value['support_wheels']),4)
            self.assertEqual(value['loaded_wheels'],[])
            data.qpos[2]+=.01;mujoco.mj_forward(model,data);writer.write(data)
            self.assertEqual(json.loads(path.read_text())['support_wheels'],[])


if __name__ == '__main__':unittest.main()
