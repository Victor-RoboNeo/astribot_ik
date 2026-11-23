"""Check a collected episode without unpickling externally supplied files."""
import argparse
import json
from pathlib import Path
import sys

import h5py
import numpy as np

from .xrobotoolkit_bridge import file_sha256


def inspect_episode(path, all_images=False):
    root = Path(path).resolve()
    metadata = json.loads((root / "metadata.json").read_text())
    if metadata["status"] != "complete":
        raise ValueError(f"episode status is {metadata['status']}; it is not a completed dataset")
    n = metadata["frames"]
    if n < 2 or n != metadata["requested_frames"]:
        raise ValueError("recorded and requested frame counts differ")
    with h5py.File(root / "episode.h5", "r") as h5:
        if not h5.attrs["complete"] or h5.attrs["frames_written"] != n:
            raise ValueError("HDF5 completion marker or frame count is incorrect")
        times = h5["time_s"][:]
        if len(times) != n or times[0] != 0 or np.any(np.diff(times) <= 0) or not np.isclose(times[-1], metadata["trajectory_duration_s"]):
            raise ValueError("invalid trajectory timestamps")
        np.testing.assert_equal(h5["frame_index"][:], np.arange(n))

        def check_numeric(name, obj):
            if isinstance(obj, h5py.Dataset) and not name.startswith("cameras/"):
                if len(obj) != n:
                    raise ValueError(f"{name}: inconsistent frame count")
                for start in range(0, n, 4096):
                    if not np.isfinite(obj[start:start + 4096]).all():
                        raise ValueError(f"{name}: nonfinite data")

        h5.visititems(check_numeric)
        if not h5["quality/valid"][:].all():
            raise ValueError("episode contains failed tracking samples")
        for name, expected_count in metadata["camera_frames"].items():
            import cv2

            group = h5[f"cameras/{name}"]
            indices = group["frame_index"][:]
            if len(indices) != expected_count or np.any(np.diff(indices) <= 0) or np.any(indices < 0) or np.any(indices >= n):
                raise ValueError(f"{name}: invalid image/state frame mapping")
            np.testing.assert_allclose(group["time_s"][:], times[indices], atol=1e-12)
            if len(group["rgb_jpeg"]) != expected_count or len(group["T_world_camera_opengl"]) != expected_count:
                raise ValueError(f"{name}: incomplete camera data")
            samples = range(expected_count) if all_images else sorted({0, expected_count // 2, expected_count - 1})
            for index in samples:
                image = cv2.imdecode(group["rgb_jpeg"][index], cv2.IMREAD_COLOR)
                if image is None or image.shape != tuple(group.attrs["image_shape_hwc"]):
                    raise ValueError(f"{name}: corrupt JPEG at camera frame {index}")
    next_frame = 0
    for chunk in metadata["xrobotoolkit_chunks"]:
        filename = (root / chunk["file"]).resolve()
        filename.relative_to(root)
        if chunk["first_frame"] != next_frame or chunk["last_frame"] - chunk["first_frame"] + 1 != chunk["frames"]:
            raise ValueError("XRoboToolkit chunks have a gap or overlap")
        if file_sha256(filename) != chunk["sha256"]:
            raise ValueError(f"XRoboToolkit chunk checksum mismatch: {chunk['file']}")
        next_frame = chunk["last_frame"] + 1
    if next_frame != n:
        raise ValueError("XRoboToolkit and HDF5 frame counts differ")
    if file_sha256(root / "model.mjb") != metadata["model_sha256"]:
        raise ValueError("model checksum mismatch")
    return {"status": "verified", "episode": str(root), "frames": n,
            "duration_s": float(times[-1]), "camera_frames": metadata["camera_frames"],
            "xrobotoolkit_chunks": len(metadata["xrobotoolkit_chunks"]),
            "max_position_error_mm": (np.array(metadata["max_position_error_m"]) * 1000).tolist(),
            "base_displacement_world_m": metadata["base_displacement_world_m"],
            "images_checked": "all" if all_images else "first/middle/last per camera"}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    parser.add_argument("--all-images", action="store_true")
    args = parser.parse_args(argv)
    try:
        print(json.dumps(inspect_episode(args.episode, args.all_images), indent=2))
        return 0
    except Exception as exc:
        print(f"Episode validation failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
