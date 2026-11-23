"""Exercise the motion evidence at mixed rates and through clutch changes."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.coordinated_motion import DEFAULT_MOTION_CONFIG
from teleop.coordinated_signals import DEFAULT_SIGNAL_CONFIG
from teleop.coordinated_tracking import (ChassisOrbit, DEFAULT_TRACKING_CONFIG,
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
                if first is None:
                    first = (t, orbit.yaw_goal)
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
