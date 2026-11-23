"""Causal motion evidence for coordinated MINK control, in world coordinates."""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from .coordinated_signals import _alpha, _cross_xy, _read_targets, _world_rotvec


DEFAULT_TRACKING_CONFIG = {
    'tracking_velocity_tau_s': .065,
    'tracking_max_sample_gap_s': .10,
    'predict_window_s': .24,
    'predict_min_travel_m': .035,
    'predict_horizon_s': .12,
    'predict_lag_m': .025,
    'predict_confirm_s': .075,
    'predict_full_lag_m': .105,
    'orbit_window_s': .26,
    'orbit_confirm_s': .10,
    'orbit_min_angle_deg': 1.4,
    'orbit_min_arc_m': .008,
    'orbit_min_midpoint_arc_m': .006,
    'orbit_min_midpoint_support': .45,
    'orbit_max_shift_ratio': .80,
    'orbit_min_direction_consistency': .80,
    'orbit_wrist_witness_deg': 3.,
    'orbit_strain_allowance_m': .003,
    'orbit_response_s': .42,
    'orbit_max_rate_rad_s': .55,
}


def planar_arc(points, pivot, angle):
    offsets = points - pivot
    c, s = math.cos(angle), math.sin(angle)
    # Express Rz(angle) - I directly to avoid subtracting nearly equal poses.
    return offsets @ np.array([[c - 1., s], [-s, c - 1.]])


def common_motion(rows, alignment_cosine):
    """The slower hand for aligned input; only shared components otherwise."""
    sizes = np.linalg.norm(rows, axis=1)
    if sizes.min() < 1e-9:
        return np.zeros(rows.shape[1]), False
    aligned = float(np.dot(*rows)) >= alignment_cosine * float(np.prod(sizes))
    if aligned:
        return rows[int(np.argmin(sizes))].copy(), True
    return np.where(rows[0]*rows[1] > 0., np.sign(rows[0])*np.minimum(abs(rows[0]), abs(rows[1])), 0.), False


@dataclass(frozen=True)
class _Sample:
    time: float
    positions: np.ndarray
    quaternions: np.ndarray
    measured: np.ndarray
    enabled: np.ndarray


class MotionHistory:
    def __init__(self, cfg):
        self.cfg = cfg
        self.samples = deque()
        self.reset()

    def reset(self):
        self.samples.clear()
        self.time = 0.
        self.step_enabled = np.zeros(2, dtype=bool)
        self.raw_linear = np.zeros((2, 3))
        self.raw_angular = np.zeros((2, 3))
        self.linear = np.zeros((2, 3))
        self.angular = np.zeros((2, 3))
        self.measured_linear = np.zeros((2, 3))

    def update(self, targets, measured, enabled, dt):
        c = self.cfg
        if dt > c['tracking_max_sample_gap_s']:
            self.reset()
        self.time += dt
        positions, quaternions = _read_targets(targets)
        fresh = _Sample(self.time, positions, quaternions, measured, enabled.copy())
        old = self.samples[-1] if self.samples else None
        self.step_enabled[:] = enabled & old.enabled if old is not None else False
        self.raw_linear.fill(0.)
        self.raw_angular.fill(0.)
        measured_velocity = np.zeros((2, 3))
        for side in np.flatnonzero(self.step_enabled):
            self.raw_linear[side] = (positions[side]-old.positions[side])/dt
            self.raw_angular[side] = _world_rotvec(old.quaternions[side], quaternions[side])/dt
            measured_velocity[side] = (measured[side]-old.measured[side])/dt
        a = _alpha(dt, c['tracking_velocity_tau_s'])
        for filtered, raw in ((self.linear, self.raw_linear), (self.angular, self.raw_angular),
                              (self.measured_linear, measured_velocity)):
            filtered += a*(raw-filtered)
            filtered[~self.step_enabled] = 0.
        self.samples.append(fresh)
        longest = max(c['orbit_window_s'], c['predict_window_s'])
        while len(self.samples) > 2 and self.time-self.samples[1].time >= longest:
            self.samples.popleft()

    def window(self, seconds):
        rows = list(self.samples)
        for i in range(len(rows)-2, -1, -1):
            if self.time-rows[i].time+1e-9 >= seconds:
                return rows[i:]
        return ()


@dataclass(frozen=True)
class Orbit:
    increment: float
    angle: float
    step_arc: np.ndarray
    translation_velocity: np.ndarray
    mixed: bool
    yaw_velocity: float


class ChassisOrbit:
    """Confirm motion about the base, allowing a smaller common translation."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.since = None
        self.direction = 0.
        self.yaw_goal = 0.
        self.rate = 0.
        self.confirmed = False

    def update(self, history, base_xy, base_yaw, dt):
        c = self.cfg
        rows = history.window(c['orbit_window_s'])
        if not rows or not all(row.enabled.all() for row in rows):
            self.reset()
            return None
        trace = np.stack([row.positions[:, :2] for row in rows])
        lines = trace[:, 1] - trace[:, 0]
        lengths = np.linalg.norm(lines, axis=1)
        steps = np.arctan2(_cross_xy(lines[:-1], lines[1:]), np.sum(lines[:-1]*lines[1:], axis=1))
        angle, step = float(steps.sum()), float(steps[-1])
        direction = math.copysign(1., angle)
        continuing = self.confirmed and self.direction == direction
        strain_gain = 1.5 if continuing else 1.
        if (lengths.min() < c['signal_min_baseline_m']
                or np.linalg.norm(trace[0]-base_xy, axis=1).min() < c['signal_min_orbit_radius_m']
                or abs(angle) < math.radians(c['orbit_min_angle_deg'])
                or abs(lengths[-1]-lengths[0]) > strain_gain*(c['orbit_strain_allowance_m'] +
                        c['signal_max_rotation_strain_ratio']*lengths.mean()*abs(angle))
                or abs(angle) < c['orbit_min_direction_consistency']*np.abs(steps).sum()
                or angle*steps[-2:].sum() <= 0.
                or step*direction <= 0.):
            self.reset()
            return None
        arc = planar_arc(trace[0], base_xy, angle)
        sizes = np.linalg.norm(arc, axis=1)
        middle = arc.mean(axis=0)
        observed = trace[-1]-trace[0]
        residual = observed-arc
        midpoint_norm = float(np.linalg.norm(middle))
        support = c['orbit_min_midpoint_support']*(.85 if continuing else 1.)
        max_shift = c['orbit_max_shift_ratio']*(1.25 if continuing else 1.)
        if (sizes.min() < c['orbit_min_arc_m'] or midpoint_norm < c['orbit_min_midpoint_arc_m']
                or np.dot(observed.mean(axis=0), middle) < support*midpoint_norm**2
                or np.linalg.norm(residual.mean(axis=0)) > max_shift*sizes.mean()):
            self.reset()
            return None
        mixed = bool(np.any(np.linalg.norm(residual, axis=1) > c['signal_max_orbit_residual_ratio']*sizes))
        if mixed and not continuing and any(self_angle*direction < math.radians(c['orbit_wrist_witness_deg'])
                         for self_angle in (_world_rotvec(old, new)[2] for old, new in
                                            zip(rows[0].quaternions, rows[-1].quaternions))):
            self.reset()
            return None

        now = rows[-1].time
        if self.since is None or direction != self.direction:
            # Seed from this window once. Thereafter advance by adjacent angles
            # even though the evidence windows continue to overlap.
            self.since, self.direction = now, direction
            self.confirmed = False
            self.yaw_goal, self.rate = base_yaw+angle, step/dt
        else:
            self.yaw_goal += step
            a = _alpha(dt, c['tracking_velocity_tau_s'])
            self.rate += a*(step/dt-self.rate)
        if now-self.since+1e-9 < c['orbit_confirm_s']:
            return None
        self.confirmed = True
        error = math.remainder(self.yaw_goal-base_yaw, 2.*math.pi)
        speed_limit = c['orbit_max_rate_rad_s']
        speed = float(np.clip(self.rate+error/c['orbit_response_s'], -speed_limit, speed_limit))
        # Let the chassis ramp back toward rest on loss/reversal; don't issue
        # an opposite correction against a still-confirmed input direction.
        if speed*direction < 0.:
            speed = 0.
        translation = np.zeros(2)
        if mixed:
            local = history.window(.10)
            i = len(rows)-len(local)
            recent = (trace[-1]-trace[i])-planar_arc(trace[i], base_xy, float(steps[i:].sum()))
            translation, _ = common_motion(recent/(now-local[0].time),
                                           math.cos(math.radians(c['signal_alignment_angle_deg'])))
        return Orbit(step, angle, planar_arc(trace[-2], base_xy, step), translation, mixed, speed)


class PredictiveAssist:
    def __init__(self, cfg):
        self.cfg = cfg
        self.alignment_cosine = math.cos(math.radians(cfg['signal_alignment_angle_deg']))
        self.reset()

    def reset(self):
        self.source = None
        self.since = None
        self.direction = None
        self.pressure = self.share = 0.
        self.velocity = np.zeros(3)

    def update(self, history, base_xy, orbit, dt):
        c = self.cfg
        rows = history.window(c['predict_window_s'])
        if not rows:
            self.reset()
            return False
        first, last = rows[0], rows[-1]
        sustained = np.all([row.enabled for row in rows], axis=0)
        delta = last.positions-first.positions
        velocity = history.linear.copy()
        if orbit is not None:
            a, b = first.positions[:, :2], last.positions[:, :2]
            start_line, end_line = a[1]-a[0], b[1]-b[0]
            angle = math.atan2(_cross_xy(start_line, end_line), np.dot(start_line, end_line))
            delta[:, :2] -= planar_arc(a, base_xy, angle)
            # Use the same pivot for both samples so real base motion cannot
            # masquerade as intended wrist motion in the residual.
            velocity[:, :2] -= orbit.step_arc/dt
        lengths = np.linalg.norm(delta[:, :2], axis=1)
        moving = sustained & (lengths >= c['signal_motion_speed_m_s']*(last.time-first.time))
        if not moving.any() or (orbit is not None and not moving.all()):
            self.reset()
            return False
        if moving.all():
            common, _ = common_motion(delta, self.alignment_cosine)
            sides = [0, 1]
        else:
            sides = [int(np.flatnonzero(moving)[0])]
            common = delta[sides[0]].copy()
        length = np.linalg.norm(common[:2])
        if length < c['predict_min_travel_m'] or length < c['vertical_exit_xy_ratio']*abs(common[2]):
            self.reset()
            return False
        direction = common[:2]/length
        projected_speed = velocity[sides, :2] @ direction
        current = history.raw_linear[sides, :2]
        if orbit is not None:
            current = current-orbit.step_arc[sides]/dt
        if min(projected_speed.min(), (current @ direction).min()) < c['signal_motion_speed_m_s']:
            self.reset()
            return False
        forecast = (last.positions-last.measured +
                    c['predict_horizon_s']*(history.linear-history.measured_linear))
        self.pressure = float(np.min(forecast[sides, :2] @ direction))
        if self.pressure < c['predict_lag_m']:
            self.reset()
            return False
        source = tuple(sides)
        if source != self.source or np.dot(direction, self.direction) <= 0.:
            self.source, self.direction, self.since = source, direction, last.time
            self.share, self.velocity = 0., np.zeros(3)
        active = last.time-self.since+1e-9 >= c['predict_confirm_s']
        if active:
            level = np.clip((self.pressure-c['predict_lag_m'])/(c['predict_full_lag_m']-c['predict_lag_m']), 0., 1.)
            goal = .35+.65*level*level*(3.-2.*level)
            a = _alpha(dt, c['tracking_velocity_tau_s'])
            self.share += a*(goal-self.share)
            self.velocity[:2] += a*(direction*projected_speed.min()-self.velocity[:2])
            self.velocity[2] += a*(float(np.mean(velocity[sides, 2]))-self.velocity[2])
        return active
