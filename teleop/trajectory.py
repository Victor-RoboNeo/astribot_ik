"""Timed dual-hand targets, independent of the robot, renderer and IK solver.

JSON poses are [x, y, z, qx, qy, qz, qw], in metres and unit quaternions.
Future live target sources can supply the same pair of Pose objects.
"""
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np


def finite_vector(value, size, label):
    try:
        array = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label}: expected {size} finite numbers") from exc
    if array.shape != (size,) or not np.isfinite(array).all():
        raise ValueError(f"{label}: expected {size} finite numbers")
    return array


@dataclass(frozen=True)
class Pose:
    position: np.ndarray
    quaternion: np.ndarray  # xyzw

    @classmethod
    def parse(cls, value, label="pose"):
        value = finite_vector(value, 7, label)
        norm = np.linalg.norm(value[3:])
        if norm < 1e-8:
            raise ValueError(f"{label}: quaternion must be nonzero")
        return cls(value[:3].copy(), value[3:] / norm)

    def as_list(self):
        return np.concatenate([self.position, self.quaternion]).tolist()

    def interpolate(self, other, fraction):
        """Linear translation and shortest-arc quaternion SLERP."""
        fraction = float(np.clip(fraction, 0.0, 1.0))
        q0, q1 = self.quaternion, other.quaternion.copy()
        dot = float(np.dot(q0, q1))
        if dot < 0.0:
            q1, dot = -q1, -dot
        dot = np.clip(dot, -1.0, 1.0)
        if dot > 0.9995:
            q = q0 + fraction * (q1 - q0)
        else:
            angle = np.arccos(dot)
            q = (np.sin((1 - fraction) * angle) * q0 + np.sin(fraction * angle) * q1)
            q /= np.sin(angle)
        q /= np.linalg.norm(q)
        p = self.position + fraction * (other.position - self.position)
        return Pose(p, q)


@dataclass
class Trajectory:
    times: np.ndarray
    left: list
    right: list
    frame: str
    initial_joints: dict
    robot: str | None = None

    @classmethod
    def from_dict(cls, document):
        if not isinstance(document, dict) or document.get("schema_version") != 1:
            raise ValueError("trajectory must be an object with schema_version=1")
        frame = document.get("frame", "world")
        if frame not in ("world", "chassis"):
            raise ValueError("frame must be 'world' or 'chassis'")
        robot = document.get("robot")
        if robot not in (None, "s1", "t1"):
            raise ValueError("robot must be 's1' or 't1'")
        rows = document.get("keyframes")
        if not isinstance(rows, list) or len(rows) < 2:
            raise ValueError("keyframes must contain at least two timed dual-hand poses")
        times, left, right = [], [], []
        for index, row in enumerate(rows):
            if not isinstance(row, dict):
                raise ValueError(f"keyframes[{index}] must be an object")
            try:
                t = float(row["t"])
                l = Pose.parse(row["left"], f"keyframes[{index}].left")
                r = Pose.parse(row["right"], f"keyframes[{index}].right")
            except KeyError as exc:
                raise ValueError(f"keyframes[{index}]: missing {exc.args[0]}") from exc
            except (TypeError, OverflowError) as exc:
                raise ValueError(f"keyframes[{index}]: invalid timestamp or pose") from exc
            if not np.isfinite(t) or t < 0 or (times and t <= times[-1]):
                raise ValueError("timestamps must be finite, nonnegative and strictly increasing")
            times.append(t)
            left.append(l)
            right.append(r)
        if times[0] != 0.0:
            raise ValueError("first timestamp must be 0 seconds")
        initial = document.get("initial_joints", {})
        if not isinstance(initial, dict):
            raise ValueError("initial_joints must map joint names to scalar positions")
        try:
            initial = {name: float(q) for name, q in initial.items()}
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("initial_joints values must be finite numbers") from exc
        if not all(isinstance(n, str) and np.isfinite(q) for n, q in initial.items()):
            raise ValueError("initial_joints values must be finite numbers")
        return cls(np.asarray(times), left, right, frame, initial, robot)

    @classmethod
    def load(cls, path):
        return cls.from_dict(json.loads(Path(path).read_text()))

    @property
    def duration(self):
        return float(self.times[-1])

    def sample(self, t):
        t = float(np.clip(t, self.times[0], self.times[-1]))
        i = min(int(np.searchsorted(self.times, t, side="right")) - 1, len(self.times) - 2)
        u = (t - self.times[i]) / (self.times[i + 1] - self.times[i])
        return self.left[i].interpolate(self.left[i + 1], u), self.right[i].interpolate(
            self.right[i + 1], u
        )

    def as_dict(self):
        result = {
            "schema_version": 1,
            "frame": self.frame,
            "initial_joints": self.initial_joints,
            "keyframes": [
                {"t": float(t), "left": l.as_list(), "right": r.as_list()}
                for t, l, r in zip(self.times, self.left, self.right)
            ],
        }
        if self.robot:
            result["robot"] = self.robot
        return result
