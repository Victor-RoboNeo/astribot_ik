"""Two EEF offset streams, anchored once to the initial robot configuration."""
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .trajectory import Pose, Trajectory


def _read_stream(value, sample_hz, label):
    """Accept Nx3/Nx7 arrays, .npy, or JSON {offsets, time_s?}."""
    if isinstance(value, (str, Path)):
        path = Path(value)
        if path.suffix.lower() == ".npy":
            value = np.load(path, allow_pickle=False)
        elif path.suffix.lower() == ".json":
            value = json.loads(path.read_text())
        else:
            raise ValueError(f"{label}: use a .npy or .json relative trajectory")
    times = None
    if isinstance(value, dict):
        extra = set(value) - {"offsets", "time_s"}
        if extra or "offsets" not in value:
            raise ValueError(f"{label}: expected {{offsets: Nx3 or Nx7, time_s?: N}}")
        times, value = value.get("time_s"), value["offsets"]
    try:
        array = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label}: expected numeric Nx3 or Nx7 offsets") from exc
    if array.ndim != 2 or array.shape[0] < 2 or array.shape[1] not in (3, 7):
        raise ValueError(f"{label}: expected at least two rows of xyz or xyz+xyzw offsets")
    if not np.isfinite(array).all():
        raise ValueError(f"{label}: all offsets must be finite")
    if array.shape[1] == 3:
        array = np.column_stack([array, np.tile([0, 0, 0, 1], (len(array), 1))])
    poses = [Pose.parse(row, f"{label}[{i}]") for i, row in enumerate(array)]
    times = np.arange(len(poses), dtype=float) / sample_hz if times is None else np.asarray(times, dtype=float)
    if times.shape != (len(poses),) or not np.isfinite(times).all():
        raise ValueError(f"{label}: time_s must contain one finite timestamp per offset")
    if times[0] != 0 or np.any(np.diff(times) <= 0):
        raise ValueError(f"{label}: timestamps must start at zero and strictly increase")
    return times, poses


def _sample(times, poses, t):
    t = float(np.clip(t, times[0], times[-1]))
    index = min(int(np.searchsorted(times, t, side="right")) - 1, len(times) - 2)
    fraction = (t - times[index]) / (times[index + 1] - times[index])
    return poses[index].interpolate(poses[index + 1], fraction)


@dataclass
class RelativeTrajectory:
    times: tuple
    poses: tuple

    @classmethod
    def from_inputs(cls, left, right, sample_hz=50.0):
        if not np.isfinite(sample_hz) or sample_hz <= 0:
            raise ValueError("sample_hz must be positive and finite")
        streams = [_read_stream(value, sample_hz, side)
                   for value, side in zip((left, right), ("left", "right"))]
        if not np.isclose(streams[0][0][-1], streams[1][0][-1], atol=1e-9, rtol=0):
            raise ValueError("left/right trajectories must have the same duration; supply explicit time_s for different sample counts")
        return cls(tuple(s[0] for s in streams), tuple(s[1] for s in streams))

    @property
    def duration(self):
        return float(self.times[0][-1])

    def sample(self, t):
        return tuple(_sample(times, poses, t) for times, poses in zip(self.times, self.poses))

    def as_dict(self):
        return {side: {"time_s": times.tolist(), "offsets": [p.as_list() for p in poses]}
                for side, times, poses in zip(("left", "right"), self.times, self.poses)}

    def bind(self, robot):
        """Offsets are cumulative, expressed in the *initial* chassis frame.

        p(t) = p_eef0 + R_base0 * delta_p(t)
        R(t) = R_base0 * delta_R(t) * R_base0.T * R_eef0
        The anchors never follow the moving chassis or the last solved EEF.
        """
        anchor = robot.poses()
        base_matrix = robot.chassis.as_matrix()[:3, :3]
        base_rotation = Rotation.from_matrix(base_matrix)
        base_inverse = base_rotation.inv()

        def to_world(t):
            result = []
            for start, offset in zip(anchor, self.sample(t)):
                delta_rotation = Rotation.from_quat(offset.quaternion)
                start_rotation = Rotation.from_quat(start.quaternion)
                rotation = base_rotation * delta_rotation * base_inverse * start_rotation
                position = start.position + base_matrix @ offset.position
                result.append(Pose(position, rotation.as_quat()))
            return tuple(result)

        # Save the complete resolved target stream as provenance and for replay.
        rows = []
        for t in np.unique(np.concatenate(self.times)):
            left, right = to_world(t)
            rows.append({"t": float(t), "left": left.as_list(), "right": right.as_list()})
        joints = {robot.model.joint(i).name: float(robot.configuration.q[robot.model.jnt_qposadr[i]])
                  for i in range(robot.model.njnt)
                  if int(robot.model.jnt_type[i]) in (int(robot.mj.mjtJoint.mjJNT_HINGE), int(robot.mj.mjtJoint.mjJNT_SLIDE))
                  and not robot.model.joint(i).name.startswith("wheel_")}
        resolved = Trajectory.from_dict({"schema_version": 1, "frame": "world",
                                        "initial_joints": joints, "keyframes": rows})
        return to_world, anchor, resolved
