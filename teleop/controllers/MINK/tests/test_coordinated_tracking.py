"""Exercise the motion evidence at mixed rates and through clutch changes."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.coordinated_motion import DEFAULT_MOTION_CONFIG
from teleop.controllers.MINK.coordinated_signals import DEFAULT_SIGNAL_CONFIG
from teleop.controllers.MINK.coordinated_tracking import (ChassisOrbit, DEFAULT_TRACKING_CONFIG,
                                        MotionHistory, PredictiveAssist)
from teleop.trajectory import Pose


CFG = {**DEFAULT_MOTION_CONFIG, **DEFAULT_SIGNAL_CONFIG, **DEFAULT_TRACKING_CONFIG}
START = np.array([[.62,.25,1.], [.62,-.25,1.]])


def tools(xyz, turn):
    quaternion = Rotation.from_euler('z', turn).as_quat()
    return tuple(Pose(p, quaternion) for p in xyz)


class TrackingEvidenceTests(unittest.TestCase):
    def test_mixed_orbit_recovers_yaw_and_translation_without_readding_old_turns(self):
        history = MotionHistory(CFG)
        orbit = ChassisOrbit(CFG)
        t, first = 0., None
        results = []
        for dt in [.026,.039,.029,.038]*9:
            t += dt
            xyz = Rotation.from_euler('z', .5*t).apply(START)+[.12*t,0.,0.]
            history.update(tools(xyz, .5*t), xyz, np.ones(2,dtype=bool), dt)
            result = orbit.update(history, np.zeros(2), 0., dt)
            if result is not None:
                if not result.engaged:
                    self.assertEqual(result.yaw_velocity, 0.)
                    continue
                if first is None:
                    first = (t, orbit.yaw_goal)
                    self.assertAlmostEqual(orbit.yaw_goal, result.angle)
                    self.assertGreaterEqual(result.angle, np.radians(CFG['orbit_engage_angle_deg']))
                results.append(result)
        self.assertIsNotNone(first)
        self.assertLess(first[0], .48)
        self.assertGreater(len(results), 18)
        self.assertAlmostEqual(orbit.yaw_goal-first[1], .5*(t-first[0]), places=9)
        for result in results:
            self.assertTrue(result.mixed)
            self.assertAlmostEqual(result.translation_velocity[0], .12, delta=.014)
            self.assertLess(abs(result.translation_velocity[1]), .08)
            self.assertGreater(result.yaw_velocity, .1)

    def test_repeated_small_turns_do_not_add_up(self):
        history, orbit = MotionHistory(CFG), ChassisOrbit(CFG)
        detected = False
        for i in range(181):
            angle = np.radians(6.) * (1.-np.cos(i*np.pi/30.))/2.
            xyz = Rotation.from_euler('z', angle).apply(START)
            history.update(tools(xyz, angle), xyz, np.ones(2, dtype=bool), 1/30)
            result = orbit.update(history, np.zeros(2), 0., 1/30)
            if result is not None:
                detected = True
                self.assertFalse(result.engaged)
                self.assertEqual(result.yaw_velocity, 0.)
        self.assertTrue(detected)

    def test_slow_turn_accrues_across_windows_and_reversal_starts_fresh(self):
        history, orbit = MotionHistory(CFG), ChassisOrbit(CFG)
        rate, dt = np.radians(1.75), 1/30
        commands = []
        yaw = 0.
        for i in range(241):
            angle = rate*dt*min(i, 180)-rate*dt*max(0, i-180)
            xyz = Rotation.from_euler('z', angle).apply(START)
            history.update(tools(xyz, 0.), xyz, np.ones(2, dtype=bool), dt)
            result = orbit.update(history, np.zeros(2), yaw, dt)
            commands.append(result.yaw_velocity if result is not None else 0.)
            yaw += commands[-1]*dt
            if i < 180 and angle < np.radians(CFG['orbit_engage_angle_deg']):
                self.assertEqual(commands[-1], 0.)
        self.assertGreater(min(commands[150:181]), 0.)
        self.assertFalse(any(commands[185:]))
        self.assertGreater(yaw, np.radians(2.))

    def test_skipped_ticks_keep_the_turn_but_a_stale_gap_clears_it(self):
        history, orbit = MotionHistory(CFG), ChassisOrbit(CFG)
        angle = 0.
        for dt in [1/30]*21 + [.15] + [1/30]*6:
            angle += .32*dt
            xyz = Rotation.from_euler('z', angle).apply(START)
            history.update(tools(xyz, 0.), xyz, np.ones(2, dtype=bool), dt)
            result = orbit.update(history, np.zeros(2), 0., dt)
            if dt > .1:
                self.assertIsNotNone(result)
                self.assertTrue(result.engaged)
        history.update(tools(xyz, 0.), xyz, np.ones(2, dtype=bool), .21)
        self.assertIsNone(orbit.update(history, np.zeros(2), 0., .21))
        self.assertFalse(orbit.engaged)

    def test_arm_span_changes_do_not_drop_a_confirmed_body_turn(self):
        history, orbit = MotionHistory(CFG), ChassisOrbit(CFG)
        commands = []
        for i in range(91):
            angle = i*np.radians(.40)
            # Start with a real shared orbit, then let the arms pull inward
            # while both wrist orientations still turn with the operator.
            progress = np.clip((i-32)/54, 0., 1.)
            center = START.mean(axis=0)
            xyz = Rotation.from_euler('z', angle).apply(
                (START-center)*(1.-.25*progress) + center - [.14*progress, 0., 0.])
            history.update(tools(xyz, 2.*angle), xyz, np.ones(2, dtype=bool), 1/30)
            result = orbit.update(history, np.zeros(2), 0., 1/30)
            commands.append(result.yaw_velocity if result is not None else 0.)
        self.assertFalse(any(commands[:20]))
        self.assertGreater(min(commands[25:]), 0.)
        # One released Grip clears the whole episode before another turn.
        history.update(tools(xyz, 2.*angle), xyz, np.array([True, False]), 1/30)
        self.assertIsNone(orbit.update(history, np.zeros(2), 0., 1/30))
        self.assertFalse(orbit.engaged)

    def test_neither_in_place_wrist_turn_nor_orbit_about_hand_midpoint_turns_chassis(self):
        for pivot in (None,START.mean(axis=0)):
            with self.subTest(pivot=pivot):
                history = MotionHistory(CFG)
                orbit = ChassisOrbit(CFG)
                for i in range(48):
                    t = i/30
                    rotation = Rotation.from_euler('z', .65*t)
                    xyz = START if pivot is None else rotation.apply(START-pivot)+pivot
                    history.update(tools(xyz, .65*t), xyz, np.ones(2,dtype=bool), 1/30)
                    result = orbit.update(history,np.zeros(2),0.,1/30)
                    self.assertIsNone(result)

    def test_lag_predictor_requires_real_travel_and_clears_on_grip_change(self):
        for speed in (.03, .27):
            with self.subTest(speed=speed):
                history = MotionHistory(CFG)
                early = PredictiveAssist(CFG)
                observed = []
                for i in range(30):
                    t = i/30
                    xyz, measured = START.copy(), START.copy()
                    xyz[0,0] += t*speed
                    measured[0,0] += max(t-.34,0.)*speed
                    grip = np.array([i != 26,False])
                    history.update(tools(xyz, 0.), measured, grip, 1/30)
                    observed.append(early.update(history,np.zeros(2),None,1/30))
                if speed > .1:
                    self.assertTrue(any(observed[9:18]))
                    self.assertFalse(any(observed[26:]))
                else:
                    self.assertFalse(any(observed))


if __name__ == '__main__':
    unittest.main()
