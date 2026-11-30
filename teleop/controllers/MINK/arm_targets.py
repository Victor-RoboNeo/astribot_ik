"""Continuous orientation references for direct dual-arm teleoperation.

The operator's absolute orientation target is retained. Only the orientation
sent to IK is governed: it moves at a bounded angular speed and normally stays
within max_lag radians of the measured tool. With joint_constrained=True,
the complete pose is passed through: the joint-space QP owns continuity and
rate limits, so rotation filtering cannot decouple a hinge's pose arc.
The collector owns translation-distance protection.
"""
import math

import numpy as np

from teleop.trajectory import Pose


_ANGLE_EPS = 1e-12
_SIDES = ("left", "right")


def _unit_quaternion(value, label):
    """Return a deterministic unit xyzw quaternion, without changing input."""
    try:
        result = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label}: expected four finite quaternion values") from exc
    if result.shape != (4,) or not np.isfinite(result).all():
        raise ValueError(f"{label}: expected four finite quaternion values")
    scale = float(np.max(np.abs(result)))
    if scale == 0.0:
        raise ValueError(f"{label}: quaternion must be nonzero")
    result = result / scale
    result /= np.linalg.norm(result)
    # Resolve q/-q consistently, including the exactly 180-degree case.
    nonzero = np.flatnonzero(result[:3])
    if result[3] < 0.0 or (
        result[3] == 0.0 and nonzero.size and result[nonzero[0]] < 0.0
    ):
        result = -result
    return result


def _angle(first, second):
    """Shortest SO(3) distance, stable both at zero and near pi."""
    if np.dot(first, second) < 0.0:
        second = -second
    return 4.0 * math.atan2(
        float(np.linalg.norm(second - first)),
        float(np.linalg.norm(second + first)),
    )


def _arc(start, target):
    """Describe the shortest S3 arc by its tangent and SO(3) angle."""
    dot = float(np.dot(start, target))
    if dot < 0.0:
        target = -target
        dot = -dot
    dot = float(np.clip(dot, 0.0, 1.0))
    tangent = target - dot * start
    length = float(np.linalg.norm(tangent))
    angle = 2.0 * math.atan2(length, dot)
    if angle <= _ANGLE_EPS:
        return target, None, 0.0
    return target, tangent / length, angle


def _on_arc(start, tangent, amount):
    result = math.cos(amount / 2.0) * start + math.sin(amount / 2.0) * tangent
    return result / np.linalg.norm(result)


class ArmOrientationReference:
    """Per-arm, measured-pose-aware rotation governor.

    Call reset on calibration/Home. A disabled arm keeps its original target
    and forgets its history, so gripping again starts at its measured
    orientation. rotation_lag describes the effective IK reference;
    requested_rotation_lag describes the unchanged operator request.

    If feedback suddenly puts the previous reference outside the lag envelope,
    the speed bound and lag bound may have no common solution. In that case
    recovering is true: the reference moves continuously toward the measured
    orientation, by at most the speed bound, until it reaches the envelope.
    It never snaps to the envelope or advances farther away during recovery.
    """

    def __init__(self, max_lag=0.35, max_velocity=1.5, *, joint_constrained=False):
        self.joint_constrained = bool(joint_constrained)
        self.max_lag = float(max_lag)
        self.max_velocity = float(max_velocity)
        if not math.isfinite(self.max_lag) or not 0.0 < self.max_lag < math.pi:
            raise ValueError("max_lag must be finite and between zero and pi radians")
        if not math.isfinite(self.max_velocity) or self.max_velocity <= 0.0:
            raise ValueError("max_velocity must be finite and positive")
        self.rotation_lag = np.zeros(2)
        self.requested_rotation_lag = np.zeros(2)
        self.reset()

    def reset(self):
        self._reference = [None, None]
        self.limited = (False, False)
        self.recovering = (False, False)
        self.rotation_lag.fill(0.0)
        self.requested_rotation_lag.fill(0.0)

    def update(self, targets, actual, dt, hand_enabled=(True, True)):
        """Return two Pose targets; preserve each target's position object."""
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        try:
            valid_pairs = len(targets) == len(actual) == len(hand_enabled) == 2
        except TypeError as exc:
            raise ValueError("targets, actual and hand_enabled must contain two arms") from exc
        if not valid_pairs:
            raise ValueError("targets, actual and hand_enabled must contain two arms")

        output, limited, recovering = [], [], []
        max_step = self.max_velocity * dt
        cap = math.cos(self.max_lag / 2.0)
        for side, (target, measured, enabled) in enumerate(
            zip(targets, actual, hand_enabled)
        ):
            requested = _unit_quaternion(target.quaternion, f"{_SIDES[side]} target")
            measured_q = _unit_quaternion(measured.quaternion, f"{_SIDES[side]} actual")
            self.requested_rotation_lag[side] = _angle(requested, measured_q)
            if self.joint_constrained:
                # Keep position and rotation on the same operator-requested
                # pose. The last accepted joint solution and the QP's hard
                # dynamic/feedback bounds handle continuity, including large
                # rotations. Canonical normalization changes no orientation.
                self._reference[side] = None
                self.rotation_lag[side] = self.requested_rotation_lag[side]
                output.append(Pose(target.position, requested.copy()))
                limited.append(False)
                recovering.append(False)
                continue
            if not enabled:
                self._reference[side] = None
                self.rotation_lag[side] = self.requested_rotation_lag[side]
                output.append(target)
                limited.append(False)
                recovering.append(False)
                continue

            previous = self._reference[side]
            if previous is None:
                previous = measured_q
            previous_lag = _angle(previous, measured_q)
            is_recovering = previous_lag > self.max_lag + _ANGLE_EPS
            if is_recovering:
                # A moved/lagging measurement can make the two constraints
                # incompatible. Recover continuously, preserving speed.
                _, tangent, angle = _arc(previous, measured_q)
                amount = min(max_step, previous_lag - self.max_lag)
                effective = (
                    previous.copy() if tangent is None
                    else _on_arc(previous, tangent, min(amount, angle))
                )
            else:
                aligned, tangent, angle = _arc(previous, requested)
                if tangent is None:
                    effective = previous.copy()
                else:
                    amount = min(max_step, angle)
                    measured_aligned = measured_q
                    if np.dot(previous, measured_aligned) < 0.0:
                        measured_aligned = -measured_aligned
                    a = float(np.dot(measured_aligned, previous))
                    b = float(np.dot(measured_aligned, tangent))
                    # Stay in the same S3 cap throughout this shortest arc.
                    # Using abs(dot) here could skip through the forbidden
                    # region to the antipodal cap on a very large dt.
                    if a * math.cos(amount / 2.0) + b * math.sin(amount / 2.0) < cap:
                        low, high = 0.0, amount
                        for _ in range(44):
                            middle = (low + high) / 2.0
                            dot = a * math.cos(middle / 2.0) + b * math.sin(middle / 2.0)
                            if dot >= cap:
                                low = middle
                            else:
                                high = middle
                        amount = low
                    if amount <= _ANGLE_EPS:
                        effective = previous.copy()
                    elif amount >= angle:
                        effective = aligned.copy()
                    else:
                        effective = _on_arc(previous, tangent, amount)

            self._reference[side] = effective.copy()
            self.rotation_lag[side] = _angle(effective, measured_q)
            limited.append(_angle(effective, requested) > _ANGLE_EPS)
            recovering.append(is_recovering)
            output.append(Pose(target.position, effective.copy()))

        self.limited = tuple(limited)
        self.recovering = tuple(recovering)
        return tuple(output)
