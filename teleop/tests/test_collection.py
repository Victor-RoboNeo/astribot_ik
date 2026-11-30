import json
from pathlib import Path
import pickle
import tempfile
import unittest
from unittest.mock import patch

import h5py
import numpy as np

from teleop.collector import CollectionConfig, collect, time_grid
from teleop.controllers.MINK.mink_player import MinkRobot
from teleop.relative_trajectory import RelativeTrajectory
from teleop.xrobotoolkit_bridge import XRChunkLogger, load_toolkit


class RelativeInputTests(unittest.TestCase):
    def test_xyz_offsets_timing_and_input_copy(self):
        a = np.array([[0, 0, 0], [0.02, 0.01, -0.01]])
        trajectory = RelativeTrajectory.from_inputs(a, a, sample_hz=10)
        a[1] = 100
        np.testing.assert_allclose(trajectory.sample(0.05)[0].as_list(), [0.01, 0.005, -0.005, 0, 0, 0, 1])

    def test_different_sample_counts_need_matching_explicit_times(self):
        left = {"time_s": [0, 0.1], "offsets": [[0, 0, 0], [0.1, 0, 0]]}
        right = {"time_s": [0, 0.05, 0.1], "offsets": [[0, 0, 0], [0.05, 0, 0], [0.1, 0, 0]]}
        trajectory = RelativeTrajectory.from_inputs(left, right)
        np.testing.assert_allclose(trajectory.sample(0.075)[0].position, trajectory.sample(0.075)[1].position)
        with self.assertRaises(ValueError):
            RelativeTrajectory.from_inputs(np.zeros((2, 3)), np.zeros((3, 3)))

    def test_invalid_offsets_and_quaternions_are_rejected(self):
        for bad in [np.zeros((1, 3)), np.zeros((2, 4)), np.ones((2, 3)) * np.nan, np.zeros((2, 7))]:
            with self.subTest(shape=bad.shape), self.assertRaises(ValueError):
                RelativeTrajectory.from_inputs(bad, bad)
        with self.assertRaises(ValueError):
            RelativeTrajectory.from_inputs({"frame": "world", "offsets": [[0, 0, 0], [1, 0, 0]]}, np.zeros((2, 3)))

    def test_final_timestamp_is_not_truncated(self):
        np.testing.assert_allclose(time_grid(0.053, 50), [0, 0.02, 0.04, 0.053])

    def test_offsets_use_frozen_initial_chassis_axes_and_each_eef_anchor(self):
        robot = MinkRobot("t1", with_base=True)
        q = robot.seed.copy()
        q[:3] += [2, 3, 0]
        q[3:7] = [np.sqrt(0.5), 0, 0, np.sqrt(0.5)]
        robot.configuration.update(q)
        robot.chassis = robot.configuration.get_transform_frame_to_world("chassis_base", "body")
        offset = np.array([[0, 0, 0, 0, 0, 0, 1], [1, 0, 0, np.sqrt(0.5), 0, 0, np.sqrt(0.5)]])
        stream = RelativeTrajectory.from_inputs(offset, offset)
        sample, anchors, _ = stream.bind(robot)
        targets = sample(stream.duration)
        for anchor, target in zip(anchors, targets):
            np.testing.assert_allclose(target.position - anchor.position, [0, 1, 0], atol=1e-10)
            from teleop.controllers.MINK.mink_player import pose_to_se3
            R0 = pose_to_se3(anchor, robot.mink).rotation().as_matrix()
            Rt = pose_to_se3(target, robot.mink).rotation().as_matrix()
            np.testing.assert_allclose(Rt @ R0.T, robot.mink.SO3.from_y_radians(np.pi / 2).as_matrix(), atol=1e-10)
        q[0] += 5
        robot.configuration.update(q)
        for old, new in zip(targets, sample(stream.duration)):
            np.testing.assert_allclose(old.as_list(), new.as_list())


class ToolkitLoggerTests(unittest.TestCase):
    def test_official_logger_is_chunked_and_snapshots_arrays(self):
        logger_class, _, _ = load_toolkit()
        with tempfile.TemporaryDirectory() as directory:
            writer = XRChunkLogger(Path(directory) / "xrobotoolkit", logger_class, chunk_size=2)
            value = np.array([1.0])
            writer.add({"frame_index": 0, "value": value})
            value[0] = 99
            writer.add({"frame_index": 1, "value": value})
            writer.add({"frame_index": 2, "value": value})
            writer.flush()
            self.assertEqual([c["frames"] for c in writer.chunks], [2, 1])
            self.assertEqual(writer.logger.log_data, [])
            with (Path(directory) / writer.chunks[0]["file"]).open("rb") as handle:
                data = pickle.load(handle)
            self.assertEqual(data[0]["value"][0], 1)

    def test_swallowed_upstream_write_failure_is_detected(self):
        logger_class, _, _ = load_toolkit()

        class BrokenLogger(logger_class):
            def save(self):
                self.log_file = str(Path(self.log_dir) / "truncated.pkl")
                Path(self.log_file).write_bytes(b"truncated pickle")

        with tempfile.TemporaryDirectory() as directory:
            writer = XRChunkLogger(Path(directory) / "xrobotoolkit", BrokenLogger, chunk_size=1)
            with self.assertRaises(OSError):
                writer.add({"frame_index": 0})
            self.assertEqual(writer.chunks, [])


class EpisodeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        cls.offsets = np.column_stack([np.linspace(0, 0.005, 6), np.zeros((6, 2))])
        cls.path = collect(cls.offsets, cls.offsets, output=Path(cls.directory.name) / "episode",
                           config=CollectionConfig(width=160, height=120, chunk_size=2))

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def test_episode_has_synced_states_actions_and_true_relative_targets(self):
        import mujoco

        metadata = json.loads((self.path / "metadata.json").read_text())
        self.assertEqual(metadata["status"], "complete")
        self.assertEqual(metadata["frames"], 6)
        self.assertEqual(sum(c["frames"] for c in metadata["xrobotoolkit_chunks"]), 6)
        model = mujoco.MjModel.from_binary_path(str(self.path / "model.mjb"))
        with h5py.File(self.path / "episode.h5") as h5:
            self.assertTrue(h5.attrs["complete"])
            self.assertEqual(json.loads(h5.attrs["metadata_json"])["status"], "complete")
            np.testing.assert_allclose(h5["time_s"][:], np.arange(6) / 50)
            anchor = np.array(metadata["anchor_eef_world"])
            targets = h5["action/eef_target_xyz_xyzw"][:]
            np.testing.assert_allclose(targets[:, 0, :3] - anchor[0, :3], self.offsets, atol=1e-12)
            for before, velocity, dt, after in zip(h5["pre_state/qpos"], h5["action/joint_velocity"], h5["integration_dt_s"], h5["state/qpos"]):
                predicted = before.copy()
                mujoco.mj_integratePos(model, predicted, velocity, float(dt))
                np.testing.assert_allclose(predicted, after, atol=1e-12)

    def test_images_and_extrinsics_match_the_recorded_state(self):
        import cv2
        import imageio.v2 as imageio
        import mujoco

        model = mujoco.MjModel.from_binary_path(str(self.path / "model.mjb"))
        data = mujoco.MjData(model)
        with h5py.File(self.path / "episode.h5") as h5:
            for name in ("overview", "left_wrist_rgbd", "right_wrist_rgbd"):
                group = h5["cameras"][name]
                np.testing.assert_equal(group["frame_index"][:], [0, 5])
                np.testing.assert_allclose(group["time_s"][:], [0, 0.1])
                image = cv2.imdecode(group["rgb_jpeg"][0], cv2.IMREAD_COLOR)
                self.assertEqual(image.shape, (120, 160, 3))
                self.assertGreater(float(image.std()), 1)
                transform = group["T_world_camera_opengl"][1]
                np.testing.assert_allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-6)
                self.assertAlmostEqual(np.linalg.det(transform[:3, :3]), 1, places=6)
                if name != "overview":
                    data.qpos[:] = h5["state/qpos"][5]
                    mujoco.mj_forward(model, data)
                    cid = model.camera(name).id
                    np.testing.assert_allclose(transform[:3, 3], data.cam_xpos[cid], atol=1e-12)
                    np.testing.assert_allclose(transform[:3, :3], data.cam_xmat[cid].reshape(3, 3), atol=1e-12)
                with imageio.get_reader(str(self.path / "videos" / (name + ".mp4"))) as video:
                    self.assertEqual(video.count_frames(), 2)

    def test_existing_output_is_never_overwritten(self):
        with self.assertRaises(FileExistsError):
            collect(self.offsets, self.offsets, output=self.path, config=CollectionConfig(cameras=()))
        self.assertEqual(json.loads((self.path / "metadata.json").read_text())["status"], "complete")

    def test_repeated_episodes_share_the_model_snapshot(self):
        other = collect(self.offsets, self.offsets, output=Path(self.directory.name) / "repeat",
                        config=CollectionConfig(cameras=(), video=False))
        first = json.loads((self.path / "metadata.json").read_text())
        second = json.loads((other / "metadata.json").read_text())
        self.assertEqual(first["model_sha256"], second["model_sha256"])
        if first["model_storage"] == second["model_storage"] == "hardlink":
            self.assertEqual((self.path / "model.mjb").stat().st_ino, (other / "model.mjb").stat().st_ino)

    def test_unreachable_target_keeps_failed_partial_episode(self):
        path = Path(self.directory.name) / "unreachable"
        offsets = np.array([[0, 0, 0], [0, 0, 5]])
        with self.assertRaisesRegex(ValueError, "tracking quality failed"):
            collect(offsets, offsets, output=path, config=CollectionConfig(cameras=(), video=False))
        self.assertEqual(json.loads((path / "metadata.json").read_text())["status"], "failed")
        self.assertTrue((path / "episode.partial.h5").exists())
        self.assertFalse((path / "episode.h5").exists())
        with h5py.File(path / "episode.partial.h5") as h5:
            self.assertFalse(h5.attrs["complete"])
            self.assertFalse(h5["quality/valid"][-1])

    def test_interruption_marks_episode_aborted(self):
        path = Path(self.directory.name) / "aborted"
        with patch.object(MinkRobot, "step", side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
            collect(self.offsets, self.offsets, output=path, config=CollectionConfig(cameras=(), video=False))
        self.assertEqual(json.loads((path / "metadata.json").read_text())["status"], "aborted")
        self.assertFalse((path / "episode.h5").exists())


if __name__ == "__main__":
    unittest.main()
