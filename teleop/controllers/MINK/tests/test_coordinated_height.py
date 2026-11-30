"""Height-only torso regression against the installed T1 model and MINK QP."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.coordinated_height import HeightOnlyTorso
from teleop.controllers.MINK.coordinated_motion import VelocityTask
from teleop.controllers.MINK.mink_player import MinkRobot
from teleop.controllers.MINK.sdk_ik import FeedbackIK
from teleop.controllers.MINK.tests.fixtures import INITIAL, make_robot


DT = 1/30


def make_continuous_robot():
    r = MinkRobot('t1', INITIAL, with_base=True, with_torso=True,
                  limit_policy='urdf', continuous_whole_body=True)
    FeedbackIK(r)
    return r


class HeightOnlyTorsoTests(unittest.TestCase):
    def run_height(self, target, *, continuous=False, steps=330, release=None):
        r = make_continuous_robot() if continuous else make_robot()
        h = HeightOnlyTorso(r)
        freeze = r.mink.DofFreezingTask(r.model,
            dof_indices=sorted(set(range(r.model.nv))-set(h.dofs)))
        limits = list(r.limits)
        if continuous:
            limits.append(r.arm_position_limit)
        stop = VelocityTask(r.model, h.dofs)
        records = []
        for i in range(steps):
            # Give the physical joint limits time to complete the full stroke;
            # the height command is a velocity with current height feedback.
            dz = h.metrics()['height_change_m']
            desired = target(i) if callable(target) else target
            active = release is None or not release(i)
            tasks, constraints = h.prepare(DT, (desired-dz)/.5 if active else None,
                                           continuous=continuous)
            active_limits = limits
            if continuous:
                history = r.arm_continuity.prepare(r.configuration, DT,
                    [limit for limit in limits if limit is not r.chassis_ramp], (False, False))
                active_limits = [*limits, history]
                if not active:
                    stop.prepare(history.stop_velocity(DT, slice(14,None)),DT,0.)
                    constraints.append(stop)
            velocity = r.mink.solve_ik(r.configuration, tasks, DT, 'daqp',
                limits=active_limits, constraints=[freeze,*constraints], primal_tol=1e-9)
            if continuous:
                lower,upper = history.lower.copy(),history.upper.copy()
                self.assertLessEqual(np.max(velocity[history.dofs]-upper), 2e-7)
                self.assertLessEqual(np.max(lower-velocity[history.dofs]), 2e-7)
                history.accept(velocity,DT)
            r.chassis_ramp.accept(r.configuration, velocity, DT)
            r.configuration.integrate_inplace(velocity, DT)
            record=h.metrics();records.append(record)
            for name in r.torso_joint_names:
                j=r.model.joint(name);q=r.configuration.q[j.qposadr[0]]
                self.assertGreaterEqual(q,r.model.jnt_range[j.id,0]-1e-8)
                self.assertLessEqual(q,r.model.jnt_range[j.id,1]+1e-8)
        return r,h,records

    def test_crouch_twenty_cm_without_chest_translation_or_tilt(self):
        _,_,rows=self.run_height(-.20)
        self.assertAlmostEqual(rows[-1]['height_change_m'],-.20,delta=.001)
        self.assertLess(max(x['chest_xy_error_m'] for x in rows),.002)
        self.assertLess(max(x['chest_tilt_error_rad'] for x in rows),1e-5)

    def test_seventeen_joint_continuity_stays_feasible_and_stable(self):
        _,_,rows=self.run_height(-.20,continuous=True,steps=450)
        self.assertAlmostEqual(rows[-1]['height_change_m'],-.20,delta=.002)
        self.assertLess(max(x['chest_xy_error_m'] for x in rows),.002)
        self.assertLess(max(x['chest_tilt_error_rad'] for x in rows),1e-5)

    def test_repeated_crouch_and_rise_keeps_the_same_chest_shape(self):
        def target(i):
            return (-.18, -.02, -.18, 0.)[min(i//300,3)]
        _,_,rows=self.run_height(target,continuous=True,steps=1200)
        self.assertAlmostEqual(rows[-1]['height_change_m'],0.,delta=.002)
        self.assertLess(min(x['height_change_m'] for x in rows),-.175)
        self.assertLess(max(x['chest_xy_error_m'] for x in rows),.002)
        self.assertLess(max(x['chest_tilt_error_rad'] for x in rows),1e-5)

    def test_smooth_release_and_restart_remain_stable(self):
        # Match coordinated_motion's normal inactive waist deceleration, which
        # keeps joint acceleration/jerk limits instead of adding an incompatible
        # exact chest equality during a stop.  Re-entry restores the shape.
        def target(i):return -.18 if i<180 else -.04
        release=lambda i: 35<=i<110 or 215<=i<290
        _,_,rows=self.run_height(target,continuous=True,steps=500,release=release)
        self.assertAlmostEqual(rows[-1]['height_change_m'],-.04,delta=.002)
        self.assertLess(max(x['chest_xy_error_m'] for x in rows),.002)
        # Independent jerk-limited joint stops may transiently change pitch;
        # keep that small, and require the next height request to restore it.
        self.assertLess(max(x['chest_tilt_error_rad'] for x in rows),.005)
        self.assertLess(rows[-1]['chest_tilt_error_rad'],1e-5)

    def test_saturation_keeps_chest_shape_instead_of_leaning(self):
        _,_,rows=self.run_height(-.32,steps=420)
        self.assertGreater(rows[-1]['height_change_m'],-.215)
        self.assertLess(rows[-1]['height_change_m'],-.19)
        self.assertLess(max(x['chest_xy_error_m'] for x in rows),.002)
        self.assertLess(max(x['chest_tilt_error_rad'] for x in rows),1e-5)

    def test_base_translation_and_yaw_need_no_waist_compensation(self):
        r=make_robot();h=HeightOnlyTorso(r)
        q=r.configuration.q.copy();q[r.base_qadr:r.base_qadr+2]+=[1.2,-.8]
        q[r.base_qadr+3:r.base_qadr+7]=Rotation.from_euler('z',2.8).as_quat()[[3,0,1,2]]
        r.configuration.update(q)
        self.assertLess(h.metrics()['chest_xy_error_m'],1e-10)
        self.assertLess(h.metrics()['chest_tilt_error_rad'],1e-10)
        np.testing.assert_allclose(h.geometry.compute_error(r.configuration),0.,atol=1e-10)
        for task in (h.geometry,h.height):
            J=task.compute_jacobian(r.configuration)
            np.testing.assert_allclose(J[:,r.base_dids],0.,atol=0.)
            np.testing.assert_allclose(J[:,r.dids],0.,atol=0.)

    def test_inactive_request_leaves_freezing_to_the_caller(self):
        h=HeightOnlyTorso(make_robot())
        self.assertEqual(h.prepare(DT,None),([],[]))
        self.assertEqual(h.prepare(DT,None,continuous=True),([],[]))

    def test_reset_captures_current_fold_without_modifying_robot(self):
        r,h,rows=self.run_height(-.10)
        q=r.configuration.q.copy();h.reset(q)
        np.testing.assert_allclose(r.configuration.q,q,atol=0.)
        self.assertLess(h.metrics()['chest_xy_error_m'],1e-12)
        self.assertLess(abs(h.metrics()['height_change_m']),1e-12)
        self.assertLess(h.metrics()['chest_tilt_error_rad'],1e-12)

    def test_invalid_intervals_and_velocities_are_rejected(self):
        h=HeightOnlyTorso(make_robot())
        for dt in (0.,-1.,float('nan')):
            with self.assertRaises(ValueError):h.prepare(dt,0.)
        for value in (float('nan'),float('inf')):
            with self.assertRaises(ValueError):h.prepare(DT,value)


if __name__=='__main__':
    unittest.main()
