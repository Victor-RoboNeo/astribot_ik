"""Validate a streaming SDK episode without unpickling external input."""
import argparse
import json
from pathlib import Path

import h5py
import numpy as np

from .xrobotoolkit_bridge import file_sha256


def inspect_episode(path):
    path = Path(path)
    metadata = json.loads((path / "metadata.json").read_text())
    if metadata.get("schema") != "astribot-sdk-mink-v1":
        raise ValueError("not an SDK episode; use teleop.inspect_episode for offline episodes")
    with h5py.File(path / "episode.h5", "r") as f:
        n = int(metadata["frames"])
        if not n:
            raise ValueError(f"episode has no frames; status={metadata['status']}, error={metadata.get('error')}")
        def check_dataset(name, obj):
            if isinstance(obj, h5py.Dataset):
                if len(obj) != n:
                    raise ValueError(f"{name}: length mismatch")
                if not np.isfinite(obj[:]).all():
                    raise ValueError(f"{name}: nonfinite data")
        f.visititems(check_dataset)
        t = f['time/elapsed_s'][:]
        if np.any(np.diff(t) <= 0):
            raise ValueError("nonmonotonic control time")
        if np.any(f['time/read_end_ns'][:] < f['time/read_start_ns'][:]):
            raise ValueError("invalid read interval")
        stamps = f['time/source_stamp_ns'][:]
        if np.any(np.diff(stamps, axis=0) < 0):
            raise ValueError("source stamps moved backwards")
        submitted = f['action/submitted'][:]
        if np.any(submitted != metadata['execute']):
            raise ValueError("submission flags disagree with episode mode")
        if np.any(f['time/submitted_ns'][:][submitted] < f['time/read_end_ns'][:][submitted]):
            raise ValueError("action recorded before feedback read")
        expected_dof = 14 + (3 if metadata['with_base'] else 0) + (4 if metadata.get('with_torso', False) else 0)
        if f['action/sdk_position'].shape != (n, expected_dof) or f['state/sdk_position'].shape != (n, 25):
            raise ValueError("SDK joint mapping dimensions differ")
        errors = np.linalg.norm(f['state/eef_pose'][:,:,:3] - f['target/eef_pose'][:,:,:3], axis=2)
        report = {"path": str(path), "status": metadata['status'], "frames": n,
                  "duration_s": float(t[-1]), "median_hz": float(1/np.median(np.diff(t))) if n > 1 else None,
                  "tracking_max_m": errors.max(axis=0).tolist(), "tracking_final_m": errors[-1].tolist(),
                  "base_displacement": f['state/base_odometry'][-1].tolist(),
                  "submitted_frames": int(submitted.sum())}
    total = 0
    for chunk in metadata['xr_chunks']:
        item = (path / chunk['file']).resolve()
        if path.resolve() not in item.parents:
            raise ValueError("chunk path escaped episode directory")
        if file_sha256(item) != chunk['sha256']:
            raise ValueError("XR chunk checksum mismatch")
        if chunk['first_frame'] != total or chunk['last_frame'] != total + chunk['frames'] - 1:
            raise ValueError("XR chunk continuity mismatch")
        total += chunk['frames']
    if total != n:
        raise ValueError("XR/HDF5 frame counts differ")
    if metadata.get('model_mjb_sha256') and file_sha256(path / 'model.mjb') != metadata['model_mjb_sha256']:
        raise ValueError("model snapshot checksum mismatch")
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', type=Path)
    print(json.dumps(inspect_episode(parser.parse_args().episode), indent=2))
