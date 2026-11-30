"""Verify whole-body yaw mapping before any robot client or IK is created."""
import math
from types import SimpleNamespace
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.coordinated_input import CoordinatedInputMapper
from teleop.controllers.MINK.coordinated_motion import DEFAULT_MOTION_CONFIG
from teleop.controllers.MINK.coordinated_signals import DEFAULT_SIGNAL_CONFIG
from teleop.controllers.MINK.coordinated_tracking import ChassisOrbit, DEFAULT_TRACKING_CONFIG, MotionHistory
from teleop.sdk_inputs import IndependentClutchMapper, XRSource
from teleop.trajectory import Pose


RAW = np.array([[.5, .25, 1.1], [.5, -.25, 1.1]])
ROBOT = np.array([[.62, .25, 1.], [.62, -.25, 1.]])
CFG = {**DEFAULT_MOTION_CONFIG, **DEFAULT_SIGNAL_CONFIG, **DEFAULT_TRACKING_CONFIG}


class Clock:
    def __init__(self):
        self.value = 0.

    def __call__(self):
        return self.value

    def tick(self, dt=1/30):
        self.value += dt


def poses(points, angle=0.):
    quaternion = Rotation.from_euler('z', angle).as_quat()
    return tuple(Pose(p.copy(), quaternion.copy()) for p in points)


def raw_turn(angle, *, points=RAW):
    rotation = Rotation.from_euler('z', angle)
    return np.array([np.r_[p, rotation.as_quat()] for p in rotation.apply(points)])


class CoordinatedInputTests(unittest.TestCase):
    def make_mapper(self, scale=.5):
        clock = Clock()
        mapper = CoordinatedInputMapper(IndependentClutchMapper(np.eye(3), scale),
                                        base_xy=np.zeros(2), config=CFG, clock=clock)
        return mapper, clock

    def test_scaled_180_and_270_degree_turns_preserve_robot_hand_span(self):
        for degrees in (180., -180., 270.):
            with self.subTest(degrees=degrees):
                mapper, clock = self.make_mapper()
                for angle in np.linspace(0., math.radians(degrees), 361):
                    target = mapper.map(raw_turn(angle), poses(ROBOT), (True, True))
                    clock.tick()
                expected = Rotation.from_euler('z', angle).apply(ROBOT)
                np.testing.assert_allclose([p.position for p in target], expected, atol=1e-9)
                self.assertTrue(mapper.turn_active)
                self.assertAlmostEqual(mapper.turn_angle, angle)
                self.assertAlmostEqual(np.linalg.norm(target[1].position-target[0].position), .5)

    def test_entry_is_continuous_and_small_repeated_turns_stay_in_arms(self):
        mapper, clock = self.make_mapper()
        baseline = IndependentClutchMapper(np.eye(3), .5)
        for angle in np.radians(6.)*(1.-np.cos(np.arange(721)*np.pi/45))/2:
            target = mapper.map(raw_turn(angle), poses(ROBOT), (True, True))
            expected = baseline.map(raw_turn(angle), poses(ROBOT), (True, True))
            np.testing.assert_allclose([p.position for p in target], [p.position for p in expected])
            self.assertFalse(mapper.turn_active)
            clock.tick()
        mapper.reset(poses(ROBOT)); baseline.reset(poses(ROBOT))
        first = True
        for angle in np.linspace(0., .5, 91):
            target = mapper.map(raw_turn(angle), poses(ROBOT), (True, True))
            expected = baseline.map(raw_turn(angle), poses(ROBOT), (True, True))
            if mapper.turn_active and first:
                np.testing.assert_allclose([p.position for p in target], [p.position for p in expected])
                first = False
            clock.tick()
        self.assertFalse(first)

    def test_wrist_only_and_hand_midpoint_orbits_cannot_establish_body_turn(self):
        for pivot in (None, RAW.mean(axis=0)):
            with self.subTest(pivot=pivot):
                mapper, clock = self.make_mapper()
                for angle in np.linspace(0., math.pi, 181):
                    rotation = Rotation.from_euler('z', angle)
                    xyz = RAW if pivot is None else rotation.apply(RAW-pivot)+pivot
                    raw = np.array([np.r_[p, rotation.as_quat()] for p in xyz])
                    mapper.map(raw, poses(ROBOT), (True, True))
                    self.assertFalse(mapper.turn_active)
                    clock.tick()

    def test_single_hand_cannot_establish_turn_and_release_preserves_active_hand(self):
        mapper, clock = self.make_mapper()
        for angle in np.linspace(0., math.pi, 181):
            mapper.map(raw_turn(angle), poses(ROBOT), (True, False))
            self.assertFalse(mapper.turn_active)
            clock.tick()
        mapper.reset(poses(ROBOT))
        for angle in np.linspace(0., math.pi/2, 181):
            target = mapper.map(raw_turn(angle), poses(ROBOT), (True, True))
            clock.tick()
        self.assertTrue(mapper.turn_active)
        released = mapper.map(raw_turn(angle), target, (True, False))
        np.testing.assert_allclose(released[0].position, target[0].position)
        self.assertFalse(mapper.turn_active)
        regripped = mapper.map(raw_turn(angle), released, (True, True))
        np.testing.assert_allclose([p.position for p in regripped], [p.position for p in released])
        mapper.reset(regripped)
        self.assertFalse(mapper.turn_active)

    def test_both_clutches_with_one_stationary_hand_do_not_start_body_turn(self):
        mapper, clock = self.make_mapper()
        pivot = RAW[1].copy()
        baseline = IndependentClutchMapper(np.eye(3), .5)
        for angle in np.linspace(0., math.pi, 181):
            rotation = Rotation.from_euler('z', angle)
            xyz = rotation.apply(RAW-pivot)+pivot
            raw = np.array([np.r_[p, rotation.as_quat()] for p in xyz])
            targets = mapper.map(raw, poses(ROBOT), (True, True))
            expected = baseline.map(raw, poses(ROBOT), (True, True))
            self.assertFalse(mapper.turn_active)
            np.testing.assert_allclose([p.position for p in targets], [p.position for p in expected])
            clock.tick()

    def test_local_one_hand_and_midpoint_motion_stays_scaled_after_body_turn(self):
        for motion in ('one_hand', 'midpoint'):
            with self.subTest(motion=motion):
                mapper, clock = self.make_mapper()
                for angle in np.linspace(0., math.pi/2, 181):
                    target = mapper.map(raw_turn(angle), poses(ROBOT), (True, True))
                    clock.tick()
                previous = np.array([p.position for p in target])
                raw_start = raw_turn(angle)
                for value in np.linspace(0., .15, 61):
                    raw = raw_start.copy()
                    if motion == 'one_hand':
                        raw[0, :3] += [value, 0., 0.]
                    else:
                        center = raw_start[:, :3].mean(axis=0)
                        raw[:, :3] = Rotation.from_euler('z', value).apply(raw_start[:, :3]-center)+center
                    targets = mapper.map(raw, poses(ROBOT), (True, True))
                    self.assertAlmostEqual(mapper.turn_angle, math.pi/2)
                    np.testing.assert_allclose(np.array([p.position for p in targets])-previous,
                                               .5*(raw[:, :3]-raw_start[:, :3]), atol=1e-9)
                    clock.tick()

    def test_local_translation_remains_scaled_after_body_turn(self):
        mapper, clock = self.make_mapper()
        for angle in np.linspace(0., math.pi/2, 181):
            target = mapper.map(raw_turn(angle), poses(ROBOT), (True, True))
            clock.tick()
        raw = raw_turn(angle); raw[:, :3] += [.08, -.03, .04]
        moved = mapper.map(raw, target, (True, True))
        np.testing.assert_allclose(np.array([p.position for p in moved])-np.array([p.position for p in target]),
                                   np.tile([.04, -.015, .02], (2, 1)), atol=1e-9)

    def test_optional_factory_runs_after_fixed_axes_are_bound(self):
        source = XRSource.__new__(XRSource)
        source.mapper = IndependentClutchMapper(scale=.5)
        original = source.mapper.rotation.copy()
        rotation = Rotation.from_euler('z', .6).as_matrix()
        called = []
        def factory(mapper):
            called.append(mapper.rotation.copy())
            return CoordinatedInputMapper(mapper, base_xy=[0., 0.])
        robot = SimpleNamespace(chassis=SimpleNamespace(rotation=lambda: SimpleNamespace(as_matrix=lambda: rotation)),
                                motion_policy=SimpleNamespace(create_input_mapper=factory))
        source.bind(robot)
        np.testing.assert_allclose(called[0], rotation@original)
        self.assertIsInstance(source.mapper, CoordinatedInputMapper)

    def test_fast_scaled_turn_stops_then_finishes_complete_goal(self):
        for degrees in (180., -180., 270.):
            with self.subTest(degrees=degrees):
                mapper, clock = self.make_mapper()
                history, orbit = MotionHistory(CFG), ChassisOrbit(CFG)
                yaw, origin = 0., math.radians(170.)
                for i in range(901):
                    angle = math.radians(degrees)*min(i/90, 1.)
                    targets = mapper.map(raw_turn(angle), poses(ROBOT), (True, True))
                    xyz = np.array([p.position for p in targets])
                    history.update(targets, xyz, np.ones(2, dtype=bool), 1/30)
                    wrapped = math.remainder(origin+yaw, 2*math.pi)
                    result = orbit.update(history, np.zeros(2), wrapped, 1/30)
                    if result is not None:
                        self.assertLessEqual(abs(result.yaw_velocity), CFG['orbit_max_rate_rad_s'])
                        yaw += result.yaw_velocity/30
                    clock.tick()
                self.assertAlmostEqual(yaw, math.radians(degrees), delta=math.radians(1.5))


if __name__ == '__main__':
    unittest.main()
