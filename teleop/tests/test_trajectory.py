import copy
import unittest

import numpy as np

from teleop.trajectory import Pose, Trajectory


def document():
    return {
        "schema_version": 1,
        "frame": "world",
        "keyframes": [
            {"t": 0, "left": [0, 0, 0, 0, 0, 0, 1], "right": [0, 1, 0, 0, 0, 0, 1]},
            {"t": 2, "left": [2, 0, 0, 0, 0, 1, 0], "right": [0, 3, 0, 0, 0, 0, -1]},
        ],
    }


class TrajectoryTests(unittest.TestCase):
    def test_timed_translation_and_half_turn_slerp(self):
        left, right = Trajectory.from_dict(document()).sample(1)
        np.testing.assert_allclose(left.position, [1, 0, 0])
        np.testing.assert_allclose(left.quaternion, [0, 0, np.sqrt(0.5), np.sqrt(0.5)])
        np.testing.assert_allclose(right.position, [0, 2, 0])
        np.testing.assert_allclose(right.quaternion, [0, 0, 0, 1])

    def test_sampling_holds_endpoints(self):
        trajectory = Trajectory.from_dict(document())
        np.testing.assert_allclose(trajectory.sample(-3)[0].position, [0, 0, 0])
        np.testing.assert_allclose(trajectory.sample(9)[0].position, [2, 0, 0])

    def test_quaternions_are_normalized(self):
        pose = Pose.parse([0, 0, 0, 0, 0, 0, 5])
        np.testing.assert_allclose(pose.quaternion, [0, 0, 0, 1])

    def test_reject_zero_nonfinite_and_malformed_poses(self):
        for bad in [[0] * 7, [float("nan"), 0, 0, 0, 0, 0, 1], [0] * 6, "bad"]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                Pose.parse(bad)

    def test_reject_bad_time_sequences(self):
        for first, last in [(1, 2), (0, 0), (0, -1), (0, float("inf"))]:
            data = document()
            data["keyframes"][0]["t"], data["keyframes"][1]["t"] = first, last
            with self.subTest(times=(first, last)), self.assertRaises(ValueError):
                Trajectory.from_dict(data)

    def test_requires_both_hands_and_valid_frame(self):
        data = document()
        del data["keyframes"][1]["right"]
        with self.assertRaisesRegex(ValueError, "right"):
            Trajectory.from_dict(data)
        data = document()
        data["frame"] = "camera"
        with self.assertRaisesRegex(ValueError, "frame"):
            Trajectory.from_dict(data)

    def test_roundtrip_keeps_time_frame_initial_pose_and_robot(self):
        data = document()
        data.update(frame="chassis", robot="s1", initial_joints={"joint": 0.2})
        restored = Trajectory.from_dict(Trajectory.from_dict(data).as_dict())
        self.assertEqual(restored.frame, "chassis")
        self.assertEqual(restored.robot, "s1")
        self.assertEqual(restored.initial_joints, {"joint": 0.2})
        np.testing.assert_allclose(restored.sample(1)[0].position, [1, 0, 0])

    def test_input_is_not_mutated(self):
        data = document()
        original = copy.deepcopy(data)
        trajectory = Trajectory.from_dict(data)
        trajectory.sample(1)
        self.assertEqual(data, original)


if __name__ == "__main__":
    unittest.main()
