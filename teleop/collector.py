"""Relative dual-EEF trajectories -> Mink -> synchronized XRoboToolkit episodes."""
import argparse
from contextlib import ExitStack
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import errno
import hashlib
import importlib.metadata
import json
import math
import os
from pathlib import Path
import re
import shutil
import stat
import sys
import tempfile
import time
import uuid

import numpy as np

from . import ROOT
from .cli import positive
from .controllers.MINK import SOURCE_DIR as MINK_SOURCE_DIR
from .controllers.MINK.ik_backend import add_ik_backend_argument
from .controllers.MINK.mink_player import MinkRobot, pose_to_se3
from .relative_trajectory import RelativeTrajectory
from .viewer import set_camera
from .xrobotoolkit_bridge import XRChunkLogger, file_sha256, load_toolkit


@dataclass
class CollectionConfig:
    robot: str = "t1"
    with_base: bool = True
    sample_hz: float = 50.0
    hz: float = 50.0
    camera_hz: float = 10.0
    cameras: tuple = ("overview", "left_wrist_rgbd", "right_wrist_rgbd")
    width: int = 640
    height: int = 480
    jpeg_quality: int = 90
    video: bool = True
    realtime: bool = False
    chunk_size: int = 250
    max_position_error: float = 0.01
    max_orientation_error: float = 0.05
    warmup_seconds: float = 10.0
    max_arm_velocity: float = 0.7
    max_base_velocity: float = 0.25
    max_base_yaw_velocity: float = 0.4
    ik_backend: str = "mink"

    def validate(self):
        if self.robot not in ("s1", "t1"):
            raise ValueError("robot must be s1 or t1")
        for name in ("sample_hz", "hz", "camera_hz", "max_position_error", "max_orientation_error",
                     "warmup_seconds", "max_arm_velocity", "max_base_velocity", "max_base_yaw_velocity"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        ratio = self.hz / self.camera_hz
        if self.cameras and (ratio < 1 or not np.isclose(ratio, round(ratio))):
            raise ValueError("hz must be an integer multiple of camera_hz")
        if len(set(self.cameras)) != len(self.cameras) or not all(re.fullmatch(r"[A-Za-z0-9_]+", n) for n in self.cameras):
            raise ValueError("camera names must be unique identifiers")
        if self.width < 32 or self.height < 32 or self.width % 2 or self.height % 2:
            raise ValueError("image dimensions must be even and at least 32")
        if self.chunk_size < 1 or not 1 <= self.jpeg_quality <= 100:
            raise ValueError("chunk_size must be positive; jpeg_quality must be 1..100")


def atomic_json(path, document):
    path = Path(path)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(document, indent=2, allow_nan=False) + "\n")
    os.replace(temporary, path)


def time_grid(duration, hz):
    count = int(math.floor(duration * hz + 1e-9))
    times = np.arange(count + 1, dtype=float) / hz
    if duration - times[-1] > 1e-9:
        times = np.append(times, duration)
    else:
        times[-1] = duration
    return times


def save_model_snapshot(robot, output):
    """Share immutable model blobs between episodes on the same filesystem."""
    cache = ROOT / "datasets/xrobotoolkit/model_cache"
    cache.mkdir(parents=True, exist_ok=True)
    descriptor, temporary_name = tempfile.mkstemp(prefix=".model-", suffix=".mjb", dir=cache)
    os.close(descriptor)
    temporary = Path(temporary_name)
    try:
        robot.mj.mj_saveModel(robot.model, str(temporary))
        digest = file_sha256(temporary)
        cached = cache / (digest + ".mjb")
        try:
            os.link(temporary, cached)
        except FileExistsError:
            if file_sha256(cached) != digest:
                raise OSError("cached model checksum mismatch")
        cached.chmod(stat.S_IMODE(cached.stat().st_mode) & ~0o222)
        destination = output / "model.mjb"
        try:
            os.link(cached, destination)
            storage = "hardlink"
        except OSError as exc:
            if exc.errno != errno.EXDEV:
                raise
            shutil.copyfile(cached, destination)
            destination.chmod(stat.S_IMODE(cached.stat().st_mode))
            storage = "copy_across_filesystems"
        return digest, storage
    finally:
        temporary.unlink(missing_ok=True)


class H5EpisodeWriter:
    def __init__(self, file):
        self.file = file
        self.frames = 0
        self.camera_counts = {}
        file.attrs["schema_version"] = 1
        file.attrs["complete"] = False
        file.attrs["frames_written"] = 0
        file.attrs["state_timing"] = "post-IK at target time_s; pre_state/qpos is before this solve"
        file.attrs["eef_pose_order"] = "x y z qx qy qz qw"
        file.attrs["base_pose_order"] = "x y z qw qx qy qz"
        file.attrs["mode"] = "mink_mujoco_kinematic"

    def _append(self, name, value):
        value = np.asarray(value)
        if name not in self.file:
            group, leaf = name.rsplit("/", 1) if "/" in name else ("", name)
            parent = self.file.require_group(group) if group else self.file
            parent.create_dataset(leaf, shape=(0,) + value.shape, maxshape=(None,) + value.shape,
                                  chunks=(128,) + value.shape, dtype=value.dtype,
                                  compression="gzip", compression_opts=1, shuffle=True)
        dataset = self.file[name]
        dataset.resize(dataset.shape[0] + 1, axis=0)
        dataset[-1] = value

    def append(self, values, cameras):
        import h5py

        for name, value in values.items():
            self._append(name, value)
        for name, camera in cameras.items():
            prefix = f"cameras/{name}"
            group = self.file.require_group(prefix)
            if "rgb_jpeg" not in group:
                group.create_dataset("rgb_jpeg", shape=(0,), maxshape=(None,), chunks=(128,),
                                     dtype=h5py.vlen_dtype(np.dtype("uint8")))
                group.create_dataset("intrinsics", data=camera["intrinsics"])
                group.attrs["image_shape_hwc"] = camera["shape"]
                group.attrs["encoding"] = "JPEG; decode to RGB"
                group.attrs["extrinsics_convention"] = "T_world_camera_opengl; camera +X right, +Y up, -Z forward"
            dataset = group["rgb_jpeg"]
            dataset.resize(dataset.shape[0] + 1, axis=0)
            dataset[-1] = np.frombuffer(camera["jpeg"], dtype=np.uint8)
            self._append(prefix + "/frame_index", values["frame_index"])
            self._append(prefix + "/time_s", values["time_s"])
            self._append(prefix + "/T_world_camera_opengl", camera["extrinsics"])
            self.camera_counts[name] = self.camera_counts.get(name, 0) + 1
        self.frames += 1
        self.file.attrs["frames_written"] = self.frames


class CameraCapture:
    def __init__(self, stack, robot, config, paths, output, compress):
        import imageio.v2 as imageio

        self.robot, self.config, self.compress = robot, config, compress
        self.output = output
        self.writers = {}
        self.cameras = {}
        for name in config.cameras:
            if name == "overview":
                camera = robot.mj.MjvCamera()
                robot.mj.mjv_defaultCamera(camera)
                set_camera(camera, robot, paths)
                fovy = robot.model.vis.global_.fovy
            else:
                camera_id = robot.mj.mj_name2id(robot.model, robot.mj.mjtObj.mjOBJ_CAMERA, name)
                if camera_id < 0:
                    raise ValueError(f"unknown model camera: {name}")
                camera, fovy = name, robot.model.cam_fovy[camera_id]
            focal = 0.5 * config.height / np.tan(np.deg2rad(fovy) / 2)
            K = np.array([[focal, 0, config.width / 2], [0, focal, config.height / 2], [0, 0, 1]])
            self.cameras[name] = (camera, K)
        robot.model.vis.global_.offwidth = max(config.width, robot.model.vis.global_.offwidth)
        robot.model.vis.global_.offheight = max(config.height, robot.model.vis.global_.offheight)
        self.renderer = stack.enter_context(robot.mj.Renderer(robot.model, height=config.height, width=config.width))
        if config.video:
            (output / "videos").mkdir()
            for name in config.cameras:
                self.writers[name] = stack.enter_context(imageio.get_writer(
                    str(output / "videos" / (name + ".mp4")), fps=config.camera_hz,
                    codec="libx264", quality=8, macro_block_size=2, ffmpeg_params=["-movflags", "+faststart"]))

    def capture(self, frame_index):
        import cv2

        result = {}
        for name, (camera, intrinsics) in self.cameras.items():
            self.renderer.update_scene(self.robot.data, camera=camera)
            rgb = self.renderer.render().copy()
            # MuJoCo outputs RGB; XRoboToolkit's OpenCV encoder expects BGR.
            jpeg = self.compress(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), quality=self.config.jpeg_quality)
            if not jpeg:
                raise RuntimeError(f"JPEG encoding failed for {name}")
            if name == "overview":
                views = self.renderer.scene.camera
                position = (views[0].pos + views[1].pos) / 2
                forward = np.asarray(views[0].forward, dtype=float)
                up = np.asarray(views[0].up, dtype=float)
                forward /= np.linalg.norm(forward)
                right = np.cross(forward, up)
                right /= np.linalg.norm(right)
                up = np.cross(right, forward)
                rotation = np.column_stack([right, up, -forward])
                (self.output / "preview_last.jpg").write_bytes(jpeg)
                if frame_index == 0:
                    (self.output / "preview_first.jpg").write_bytes(jpeg)
            else:
                camera_id = self.robot.model.camera(name).id
                position = self.robot.data.cam_xpos[camera_id]
                rotation = self.robot.data.cam_xmat[camera_id].reshape(3, 3)
            extrinsics = np.eye(4)
            extrinsics[:3, :3], extrinsics[:3, 3] = rotation, position
            result[name] = {"jpeg": jpeg, "intrinsics": intrinsics, "extrinsics": extrinsics,
                            "shape": rgb.shape}
            if name in self.writers:
                self.writers[name].append_data(rgb)
        return result


def _tracking_error(robot, targets):
    for task, target in zip(robot.tasks, targets):
        task.set_target(pose_to_se3(target, robot.mink))
    error = np.array([task.compute_error(robot.configuration) for task in robot.tasks])
    return np.linalg.norm(error[:, :3], axis=1), np.linalg.norm(error[:, 3:], axis=1)


def collect(left, right, *, output=None, config=None):
    """Collect an episode from just two relative Nx3/Nx7 arrays or file paths."""
    config = config or CollectionConfig()
    config.validate()
    relative = RelativeTrajectory.from_inputs(left, right, sample_hz=config.sample_hz)
    logger_class, compress, provenance = load_toolkit()
    if config.cameras:
        os.environ.setdefault("MUJOCO_GL", "egl")
    import h5py

    initial = {"astribot_arm_left_joint_1": -1.0, "astribot_arm_right_joint_1": 1.0}
    robot = MinkRobot(config.robot, initial, config.max_arm_velocity, with_base=config.with_base,
                      max_base_velocity=config.max_base_velocity, max_base_yaw_velocity=config.max_base_yaw_velocity,
                      ik_backend=config.ik_backend)
    world_targets, anchors, resolved = relative.bind(robot)
    resolved.robot = config.robot
    times = time_grid(relative.duration, config.hz)
    output = Path(output) if output else ROOT / "datasets/xrobotoolkit" / config.robot / (
        datetime.now(timezone.utc).strftime("episode_%Y%m%dT%H%M%S_") + uuid.uuid4().hex[:8])
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    source_files = [Path(__file__).with_name(name) for name in (
        "cli.py", "collector.py", "relative_trajectory.py", "trajectory.py", "viewer.py", "xrobotoolkit_bridge.py",
    )] + [MINK_SOURCE_DIR / name for name in ("ik_backend.py", "mink_player.py")]
    metadata = {
        "schema_version": 1, "status": "running", "created_utc": datetime.now(timezone.utc).isoformat(),
        "mode": "mink_mujoco_kinematic", "source": "relative_dual_eef_trajectory", "xr_device_connected": False,
        "ik_backend": robot.ik_backend,
        "relative_convention": "cumulative offsets from each initial EEF; translation and rotation axes are INITIAL chassis axes",
        "eef_pose_order": "x y z qx qy qz qw", "base_pose_order": "x y z qw qx qy qz",
        "sample_semantics": "state and images are post-IK for action/eef_target at time_s; pre_state/qpos stores the state before integration",
        "config": asdict(config), "xrobotoolkit": provenance,
        "anchor_eef_world": [p.as_list() for p in anchors],
        "anchor_chassis_world": robot.chassis.as_matrix().tolist(),
        "initial_qpos": robot.seed.tolist(), "model_path": robot.model_path,
        "model_nq": robot.model.nq, "model_nv": robot.model.nv,
        "arm_joint_names": robot.joint_names, "arm_qpos_indices": robot.qids.tolist(),
        "arm_dof_indices": robot.dids.tolist(), "base_qpos_address": robot.base_qadr,
        "base_dof_address": robot.base_dadr, "frozen_dof_indices": robot.frozen,
        "versions": {n: importlib.metadata.version(n) for n in ("mink", "mujoco", "numpy", "h5py")},
        "collector_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "source_sha256": {source.name: file_sha256(source) for source in source_files},
        "requested_frames": len(times), "trajectory_duration_s": relative.duration,
        "frames": 0, "camera_frames": {}, "xrobotoolkit_chunks": [],
    }
    atomic_json(output / "metadata.json", metadata)
    writer = xr = None
    begun = time.monotonic()
    position_max = np.zeros(2)
    orientation_max = np.zeros(2)
    position_squares = np.zeros(2)
    solve_ms_sum = max_frozen_drift = max_arm_speed = 0.0
    base_speed_max = np.zeros(3)
    try:
        atomic_json(output / "relative_input.json", relative.as_dict())
        atomic_json(output / "resolved_targets.json", resolved.as_dict())
        (output / "provenance").mkdir()
        for source in source_files:
            shutil.copy2(source, output / "provenance" / source.name)
        metadata["model_sha256"], metadata["model_storage"] = save_model_snapshot(robot, output)
        first = world_targets(0)
        warmup_steps = 0
        for _ in range(int(math.ceil(config.warmup_seconds * config.hz)) + 1):
            pos, ori = _tracking_error(robot, first)
            if max(pos) <= min(0.002, config.max_position_error) and max(ori) <= min(0.01, config.max_orientation_error):
                break
            robot.step(first, 1 / config.hz)
            warmup_steps += 1
        else:
            raise ValueError(f"cannot reach first relative target: position={pos.tolist()} m, orientation={ori.tolist()} rad")
        metadata["warmup_steps"] = warmup_steps
        metadata["recording_start_qpos"] = robot.configuration.q.tolist()
        paths = [[p.position for p in resolved.left], [p.position for p in resolved.right]]
        xr = XRChunkLogger(output / "xrobotoolkit", logger_class, config.chunk_size)
        with ExitStack() as stack:
            h5 = stack.enter_context(h5py.File(output / "episode.partial.h5", "x"))
            writer = H5EpisodeWriter(h5)
            capture = CameraCapture(stack, robot, config, paths, output, compress) if config.cameras else None
            stride = int(round(config.hz / config.camera_hz))
            playback_start = time.monotonic()
            last_report = -math.inf
            for index, t in enumerate(times):
                if config.realtime:
                    time.sleep(max(0, playback_start + t - time.monotonic()))
                dt = 1 / config.hz if index == 0 else float(t - times[index - 1])
                before = robot.configuration.q.copy()
                targets = world_targets(t)
                _, orientation, solve_ms, arm_speed = robot.step(targets, dt)
                robot.data.time = float(t)
                actual = robot.poses()
                position = np.array([np.linalg.norm(a.position - b.position) for a, b in zip(targets, actual)])
                delta = np.empty(robot.model.nv)
                robot.mj.mj_differentiatePos(robot.model, delta, 1, robot.seed, robot.configuration.q)
                frozen_drift = float(np.max(np.abs(delta[robot.frozen])))
                if not np.isfinite(robot.configuration.q).all() or frozen_drift > 1e-7:
                    raise RuntimeError("nonfinite state or frozen-DOF constraint violation")
                valid = bool(max(position) <= config.max_position_error and max(orientation) <= config.max_orientation_error)
                images = capture.capture(index) if capture and (index % stride == 0 or index == len(times) - 1) else {}
                q = robot.configuration.q.copy()
                velocity = robot.data.qvel.copy()
                base = q[robot.base_qadr:robot.base_qadr + 7].copy()
                target_array = np.array([p.as_list() for p in targets])
                actual_array = np.array([p.as_list() for p in actual])
                relative_array = np.array([p.as_list() for p in relative.sample(t)])
                wall_ns = time.time_ns()
                values = {
                    "frame_index": np.int64(index), "time_s": float(t), "integration_dt_s": dt,
                    "timestamp_unix_ns": np.int64(wall_ns), "elapsed_wall_s": time.monotonic() - playback_start,
                    "pre_state/qpos": before, "state/qpos": q, "state/qvel": velocity,
                    "state/arm_qpos": q[robot.qids], "state/base_xyz_wxyz": base,
                    "state/eef_xyz_xyzw": actual_array, "action/eef_target_xyz_xyzw": target_array,
                    "action/relative_eef_xyz_xyzw": relative_array, "action/qpos_target": q,
                    "action/joint_velocity": velocity,
                    "quality/position_error_m": position, "quality/orientation_error_rad": orientation,
                    "quality/valid": valid, "quality/ik_ms": solve_ms,
                    "quality/frozen_dof_drift": frozen_drift,
                }
                writer.append(values, images)
                xr.add({
                    "frame_index": index, "timestamp": float(t), "timestamp_unix_ns": wall_ns,
                    "mode": "mink_mujoco_kinematic", "qpos": {s: q[robot.qids[i * 7:(i + 1) * 7]] for i, s in enumerate(("left", "right"))},
                    "qvel": {s: velocity[robot.dids[i * 7:(i + 1) * 7]] for i, s in enumerate(("left", "right"))},
                    "qpos_des": {s: q[robot.qids[i * 7:(i + 1) * 7]] for i, s in enumerate(("left", "right"))},
                    "eef_pose": {s: actual_array[i] for i, s in enumerate(("left", "right"))},
                    "eef_target": {s: target_array[i] for i, s in enumerate(("left", "right"))},
                    "eef_relative": {s: relative_array[i] for i, s in enumerate(("left", "right"))},
                    "base_xyz_wxyz": base, "full_qpos": q, "full_qvel": velocity, "qpos_before": before,
                    "image": {name: {"color": item["jpeg"]} for name, item in images.items()},
                    "camera_metadata": {name: {"intrinsics": item["intrinsics"], "T_world_camera_opengl": item["extrinsics"]} for name, item in images.items()},
                    "quality": {"valid": valid, "position_error_m": position, "orientation_error_rad": orientation},
                })
                position_max = np.maximum(position_max, position)
                orientation_max = np.maximum(orientation_max, orientation)
                position_squares += position ** 2
                solve_ms_sum += solve_ms
                max_arm_speed = max(max_arm_speed, arm_speed)
                max_frozen_drift = max(max_frozen_drift, frozen_drift)
                base_speed_max = np.maximum(base_speed_max, np.abs(robot.base_velocity_body[[0, 1, 5]]))
                if index % config.chunk_size == 0:
                    h5.flush()
                if not valid:
                    raise ValueError(f"tracking quality failed at frame {index}, t={t:.3f}s: position={position.tolist()} m, orientation={orientation.tolist()} rad")
                if time.monotonic() - last_report >= 2 or index == len(times) - 1:
                    print(f"Collect {index + 1}/{len(times)} | t={t:.2f}s | hand error {max(position) * 1000:.3f} mm", flush=True)
                    last_report = time.monotonic()
            xr.flush()
            h5.flush()
        metadata.update({
            "status": "complete", "frames": writer.frames, "camera_frames": writer.camera_counts,
            "xrobotoolkit_chunks": xr.chunks, "wall_duration_s": time.monotonic() - begun,
            "max_position_error_m": position_max.tolist(), "max_orientation_error_rad": orientation_max.tolist(),
            "rms_position_error_m": np.sqrt(position_squares / writer.frames).tolist(),
            "mean_ik_ms": solve_ms_sum / writer.frames, "max_arm_velocity_rad_s": max_arm_speed,
            "max_base_xy_axis_velocity_m_s": base_speed_max[:2].tolist(),
            "max_base_yaw_velocity_rad_s": float(base_speed_max[2]), "max_frozen_dof_change": max_frozen_drift,
            "base_displacement_world_m": (robot.configuration.q[robot.base_qadr:robot.base_qadr + 3] - robot.seed[robot.base_qadr:robot.base_qadr + 3]).tolist(),
        })
        with h5py.File(output / "episode.partial.h5", "r+") as h5:
            h5.attrs["complete"] = True
            h5.attrs["metadata_json"] = json.dumps(metadata)
        os.replace(output / "episode.partial.h5", output / "episode.h5")
        atomic_json(output / "metadata.json", metadata)
        print(f"Episode complete: {output}", flush=True)
        return output
    except BaseException as exc:
        if xr:
            try:
                xr.flush()
            except Exception as flush_error:
                metadata["logger_flush_error"] = str(flush_error)
        metadata.update({"status": "aborted" if isinstance(exc, KeyboardInterrupt) else "failed",
                         "error": f"{type(exc).__name__}: {exc}", "frames": writer.frames if writer else 0,
                         "camera_frames": writer.camera_counts if writer else {},
                         "xrobotoolkit_chunks": xr.chunks if xr else [], "wall_duration_s": time.monotonic() - begun})
        atomic_json(output / "metadata.json", metadata)
        print(f"Episode {metadata['status']}; partial data retained at {output}", file=sys.stderr, flush=True)
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description="Collect from two relative EEF trajectories; no absolute poses or VR device required")
    parser.add_argument("--left", required=True, type=Path, help="left relative .npy/.json: Nx3 or Nx7 xyz+xyzw")
    parser.add_argument("--right", required=True, type=Path, help="right relative .npy/.json: Nx3 or Nx7 xyz+xyzw")
    parser.add_argument("--output", type=Path, help="new episode directory; default is generated automatically")
    parser.add_argument("--robot", choices=["s1", "t1"], default="t1")
    parser.add_argument("--sample-hz", type=positive, default=50, help="rate of input rows without time_s")
    parser.add_argument("--hz", type=positive, default=50, help="IK and state capture rate")
    parser.add_argument("--camera-hz", type=positive, default=10)
    parser.add_argument("--cameras", nargs="*", default=["overview", "left_wrist_rgbd", "right_wrist_rgbd"])
    parser.add_argument("--no-images", action="store_true")
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--fixed-base", action="store_true")
    add_ik_backend_argument(parser)
    parser.add_argument("--realtime", action="store_true")
    parser.add_argument("--max-position-error", type=positive, default=0.01, help="fail episode above this position error (m)")
    args = parser.parse_args(argv)
    try:
        config = CollectionConfig(robot=args.robot, with_base=not args.fixed_base, sample_hz=args.sample_hz,
                                  hz=args.hz, camera_hz=args.camera_hz, cameras=() if args.no_images else tuple(args.cameras),
                                  video=not args.no_video, realtime=args.realtime, max_position_error=args.max_position_error,
                                  ik_backend=args.ik_backend)
        collect(args.left, args.right, output=args.output, config=config)
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"Collector: {exc}", file=sys.stderr)
        return 1
