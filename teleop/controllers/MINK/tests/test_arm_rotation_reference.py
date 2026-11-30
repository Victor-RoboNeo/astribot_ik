"""Model-only regressions for accepted-reference rotational arm tracking.

These tests run the real MINK/FeedbackIK path. Spies observe the inputs to the
actual refinement methods; they leave the solver and its returned commands intact.
No ROS, SDK client, Pico connection, or physical simulation is started.
"""
import gc
import inspect
import unittest
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from teleop.controllers.MINK.mink_player import MinkRobot
from teleop.controllers.MINK.sdk_ik import FeedbackIK
from teleop.trajectory import Pose


class ArmRotationReferenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = MinkRobot(
            "t1", motion_profile="direct", arm_velocity_profile="model",
            arm_dynamics_profile="soft", load_sdk_home=True)
        cls.home = cls.robot.configuration.q.copy()
        for name, value in cls.robot.sdk_home[0].items():
            cls.home[cls.robot.model.joint(name).qposadr[0]] = value

    @classmethod
    def tearDownClass(cls):
        del cls.robot
        gc.collect()

    def setUp(self):
        self.r = self.robot
        self.r.reset_arm_tracking()
        self.r.configuration.update(self.home)
        self.dt = .008
        self.ik = FeedbackIK(self.r)
        self.feedback = SimpleNamespace(position=[
            np.zeros(3), np.array([.26, -.52, .26, 0.]), np.zeros(2),
            self.home[self.r.qids[:7]].copy(), np.zeros(1),
            self.home[self.r.qids[7:]].copy(), np.zeros(1),
        ])
        self.ik.update(self.feedback, initialize=True)
        self.initial = self.r.poses()
        self.reference = self.r.configuration.q[self.r.qids].copy()

    def mixed_target(self, side, angle=.10):
        """A fixed-position turn that cannot use an exact single wrist hinge."""
        r = self.r
        axes = r.configuration.data.xaxis[
            r.model.dof_jntid[r._arm_dofs[side][-3:]]].copy()
        axis = axes[0] + .63 * axes[1] + .37 * axes[2]
        axis /= np.linalg.norm(axis)
        self.assertLess(np.max(np.abs(axes @ axis)), np.cos(np.deg2rad(2.)))
        current = r.poses()[side]
        rotation = Rotation.from_rotvec(angle * axis) * Rotation.from_quat(
            current.quaternion)
        return Pose(current.position.copy(), rotation.as_quat())

    def set_feedback_arms(self, command):
        self.feedback.position[3] = command[:7].copy()
        self.feedback.position[5] = command[7:].copy()

    def solve(self, targets, reference, enabled=(False, True)):
        self.ik.update(self.feedback)
        position, velocity, _ = self.ik.solve(
            targets, self.feedback, self.dt, enabled, arm_reference=reference)
        return np.concatenate(position), np.concatenate(velocity)

    @contextmanager
    def observe_refinement(self):
        """Record real call boundaries without replacing refinement behavior."""
        preference = self.r.arm_motion_preference
        original_refine = preference.refine
        original_minimum = preference._minimum_travel
        refine_signature = inspect.signature(original_refine)
        minimum_signature = inspect.signature(original_minimum)
        calls, general_calls = [], []

        def observe_refine(*args, **kwargs):
            arguments = refine_signature.bind(*args, **kwargs).arguments
            previous = arguments.get("previous_velocity")
            calls.append({
                "start": self.r.configuration.q[self.r.qids].copy(),
                "measured": self.r.arm_reference_limit.measured.copy(),
                "previous": None if previous is None else previous.copy(),
            })
            return original_refine(*args, **kwargs)

        def observe_minimum(*args, **kwargs):
            arguments = minimum_signature.bind(*args, **kwargs).arguments
            previous = arguments.get("previous_step")
            general_calls.append({
                "side": arguments["side"],
                "previous_step": None if previous is None else previous.copy(),
            })
            return original_minimum(*args, **kwargs)

        with patch.object(preference, "refine", side_effect=observe_refine), \
                patch.object(preference, "_minimum_travel", side_effect=observe_minimum):
            yield calls, general_calls

    def test_general_rotation_uses_accepted_history_despite_lagging_feedback(self):
        r = self.r
        measured = self.reference.copy()
        targets = (self.initial[0], self.mixed_target(1, .16))
        reference = self.reference.copy()
        previous = np.zeros(14)
        with self.observe_refinement() as (calls, general_calls):
            for frame in range(4):
                start = reference.copy()
                call_count, general_count = len(calls), len(general_calls)
                # Deliberately leave SDK feedback at Home while accepted commands advance.
                reference, velocity = self.solve(targets, start)
                self.assertEqual(len(calls), call_count + 1)
                observed = calls[-1]
                np.testing.assert_array_equal(observed["start"], start)
                np.testing.assert_array_equal(observed["measured"], measured)
                np.testing.assert_allclose(observed["previous"], previous, atol=1e-12)
                right_calls = [call for call in general_calls[general_count:]
                               if call["side"] == 1]
                self.assertTrue(right_calls, "mixed rotation must exercise general refinement")
                for call in right_calls:
                    np.testing.assert_allclose(
                        call["previous_step"], previous[7:] * self.dt, atol=1e-12)
                np.testing.assert_allclose(reference - start, velocity * self.dt, atol=1e-10)
                np.testing.assert_allclose(r.arm_continuity.velocity, velocity, atol=1e-10)
                np.testing.assert_array_equal(reference[:7], measured[:7])
                self.assertTrue(np.all(np.abs(reference - measured) <=
                                       r.arm_reference_limit.max_lead_rad + 1e-8))
                if frame:
                    self.assertGreater(np.linalg.norm(start - measured), 1e-6)
                previous = velocity.copy()
        self.assertGreater(np.linalg.norm(previous[7:]), 1e-4)

    def test_exact_wrist_keeps_priority_after_general_rotation(self):
        r = self.r
        general = (self.initial[0], self.mixed_target(1))
        accepted, previous = self.solve(general, self.reference)
        self.assertGreater(np.linalg.norm(previous[7:]), 1e-4)
        self.set_feedback_arms(accepted)
        before = r.configuration.q.copy()
        target_q = before.copy()
        target_q[r.qids[11]] += .12
        try:
            r.configuration.update(target_q)
            target = r.poses()[1]
        finally:
            r.configuration.update(before)
        with self.observe_refinement() as (calls, general_calls):
            command, velocity = self.solve((self.initial[0], target), accepted)
        np.testing.assert_allclose(calls[0]["previous"], previous, atol=1e-12)
        self.assertFalse([call for call in general_calls if call["side"] == 1],
                         "an exact feasible wrist hinge retains priority over general smoothing")
        np.testing.assert_allclose(np.delete(velocity, 11), 0., atol=1e-8)
        np.testing.assert_allclose(np.delete(command - accepted, 11), 0., atol=1e-10)
        self.assertGreater(velocity[11], 1e-4)

    def test_reset_clears_history_before_the_next_rotation(self):
        targets = (self.initial[0], self.mixed_target(1))
        accepted, velocity = self.solve(targets, self.reference)
        self.assertGreater(np.linalg.norm(velocity[7:]), 1e-4)
        self.set_feedback_arms(accepted)
        self.r.reset_arm_tracking()
        np.testing.assert_array_equal(self.r.arm_continuity.velocity, 0.)
        with self.observe_refinement() as (calls, general_calls):
            self.solve(targets, accepted)
        np.testing.assert_array_equal(calls[0]["previous"], np.zeros(14))
        self.assertTrue(general_calls)
        for call in general_calls:
            np.testing.assert_array_equal(call["previous_step"], np.zeros(7))

    def test_releasing_one_grip_clears_only_that_arms_history(self):
        targets = (self.mixed_target(0), self.mixed_target(1, -.10))
        accepted, previous = self.solve(targets, self.reference, (True, True))
        self.assertGreater(np.linalg.norm(previous[:7]), 1e-4)
        self.assertGreater(np.linalg.norm(previous[7:]), 1e-4)
        self.set_feedback_arms(accepted)
        expected = previous.copy()
        expected[7:] = 0.
        with self.observe_refinement() as (calls, general_calls):
            command, velocity = self.solve(targets, accepted, (True, False))
        np.testing.assert_allclose(calls[0]["previous"], expected, atol=1e-12)
        np.testing.assert_array_equal(command[7:], accepted[7:])
        np.testing.assert_array_equal(velocity[7:], np.zeros(7))
        self.assertGreater(np.linalg.norm(velocity[:7]), 1e-4)
        self.assertFalse([call for call in general_calls if call["side"] == 1])
        # Re-gripping must start the released arm from zero accepted velocity.
        self.set_feedback_arms(command)
        expected = velocity.copy()
        with self.observe_refinement() as (calls, _):
            self.solve(targets, command, (True, True))
        np.testing.assert_allclose(calls[0]["previous"], expected, atol=1e-12)
        np.testing.assert_array_equal(calls[0]["previous"][7:], np.zeros(7))


    def test_continuous_local_and_mixed_rotation_avoids_proximal_jumps(self):
        """Four seconds at 125 Hz, using the offline benchmark's fixed TCP goals."""
        r = self.r
        times = self.dt * np.arange(1, round(4. / self.dt) + 1)
        for kind in ("local_x", "mixed_roll_swing", "local_y"):
            with self.subTest(kind=kind):
                r.reset()
                r.configuration.update(self.home)
                initial = r.poses()
                start_rotation = Rotation.from_quat(initial[1].quaternion)
                measured = self.home.copy()
                reference = measured[r.qids].copy()
                commands, velocities, excursion = [], [], []
                for t in times:
                    if kind == "mixed_roll_swing":
                        local = [.35 * np.sin(2 * np.pi * t / 1.5),
                                 .2 * np.sin(2 * np.pi * t / 2.1), 0.]
                    else:
                        local = np.zeros(3)
                        local["xyz".index(kind[-1])] = .4 * np.sin(
                            2 * np.pi * t / 1.5)
                    rotation = start_rotation * Rotation.from_rotvec(local)
                    targets = (initial[0], Pose(initial[1].position.copy(),
                                               rotation.as_quat()))
                    # The servo follows each accepted command exactly. This
                    # isolates IK/refinement continuity from transport lag.
                    r.configuration.update(measured)
                    r.step(targets, self.dt, hand_enabled=(False, True),
                           arm_reference=reference)
                    reference = r.configuration.q[r.qids].copy()
                    commands.append(reference.copy())
                    velocities.append(r.data.qvel[r.dids].copy())
                    excursion.append((start_rotation.inv() * Rotation.from_quat(
                        r.poses()[1].quaternion)).magnitude())
                    measured[r.qids] = reference
                commands, velocities = np.array(commands), np.array(velocities)
                changes = np.diff(velocities, axis=0, prepend=np.zeros((1, 14)))
                proximal_jump = np.max(np.abs(changes[:, 7:11]))
                proximal_excursion = np.max(np.abs(
                    commands[:, 7:11] - self.home[r.qids[7:11]]))
                # A stationary arm would be smooth but would not satisfy the task.
                self.assertGreater(np.max(excursion), .15)
                if kind == "local_y":
                    self.assertLess(proximal_excursion, .001,
                                    f"Y wrist swing recruited shoulder/elbow: {proximal_excursion:.6g} rad")
                else:
                    self.assertLess(proximal_jump, .18,
                                    f"{kind} proximal velocity jump: {proximal_jump:.6g} rad/s")
                print(f"rotation continuity {kind}: proximal max dv={proximal_jump:.6g} rad/s, "
                      f"max displacement={proximal_excursion:.6g} rad", flush=True)


if __name__ == "__main__":
    unittest.main()
