"""Causal motion evidence for coordinated MINK control, in world coordinates."""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from .coordinated_signals import _alpha, _cross_xy, _read_targets, _world_rotvec


DEFAULT_TRACKING_CONFIG = {
    'tracking_velocity_tau_s': .065,
    # A skipped controller tick is not an XR timeout. Longer gaps clear intent.
    'tracking_max_sample_gap_s': .18,
    'predict_window_s': .24,
    'predict_min_travel_m': .035,
    'predict_horizon_s': .12,
    'predict_lag_m': .025,
    'predict_confirm_s': .075,
    'predict_full_lag_m': .105,
    'orbit_window_s': .26,
    'orbit_evidence_window_s': .85,
    'orbit_episode_memory_s': 4.,
    'orbit_release_s': .22,
    'orbit_engage_angle_deg': 8.,
    'orbit_max_episode_span_change': .30,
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
    'orbit_finish_angle_deg': .4,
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
        longest = max(c['orbit_evidence_window_s'], c['predict_window_s'])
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
    engaged: bool


class ChassisOrbit:
    """Follow the complete verified turn after its entry gate is crossed."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self, *, after=-math.inf):
        self.after = after
        self.anchor = self.pivot = None
        self.since = self.last_evidence = 0.
        self.direction = self.angle = self.rate = self.yaw_goal = 0.
        self.yaw_origin = self.accepted_angle = 0.
        self.base_unwrapped = self.previous_base_yaw = None
        self.engaged = False

    def _fit(self, first, last, pivot, angle, *, continuing, episode=False):
        """Return mixed-motion evidence and the measured midpoint's arc travel."""
        c = self.cfg
        start, end = first.positions[:, :2], last.positions[:, :2]
        spans = np.linalg.norm([start[1]-start[0], end[1]-end[0]], axis=1)
        if (spans.min() < c['signal_min_baseline_m']
                or np.linalg.norm(start-pivot, axis=1).min() < c['signal_min_orbit_radius_m']
                or abs(angle) < math.radians(c['orbit_min_angle_deg'])):
            return None
        arc = planar_arc(start, pivot, angle)
        sizes = np.linalg.norm(arc, axis=1)
        mid = arc.mean(axis=0)
        mid_norm = float(np.linalg.norm(mid))
        if sizes.min() < c['orbit_min_arc_m'] or mid_norm < c['orbit_min_midpoint_arc_m']:
            return None
        observed = end-start
        residual = observed-arc
        support = float(observed.mean(axis=0) @ mid) / (mid_norm*mid_norm)
        support_floor = c['orbit_min_midpoint_support']*(.85 if continuing else 1.)
        shift_limit = c['orbit_max_shift_ratio']*(1.25 if continuing else 1.)*sizes.mean()
        if support < support_floor or np.linalg.norm(residual.mean(axis=0)) > shift_limit:
            return None
        mixed = bool(np.any(np.linalg.norm(residual, axis=1) > c['signal_max_orbit_residual_ratio']*sizes))
        # Position geometry is always required. Shared wrist yaw can only
        # corroborate a mixed turn or changes in arm span during an ongoing turn.
        strain = abs(spans[1]-spans[0])
        rigid_allowance = (1.5 if continuing else 1.)*(c['orbit_strain_allowance_m'] +
                            c['signal_max_rotation_strain_ratio']*spans.mean()*abs(angle))
        if episode and strain > c['orbit_max_episode_span_change']*spans[0]:
            return None
        if strain > rigid_allowance and not episode:
            return None
        if (mixed and not continuing) or strain > rigid_allowance:
            witness = math.radians(c['orbit_wrist_witness_deg'])
            sign = math.copysign(1., angle)
            if any(_world_rotvec(old, new)[2]*sign < witness
                   for old, new in zip(first.quaternions, last.quaternions)):
                return None
        return mixed, mid_norm*min(support, 1.)

    def _unwrap_base(self, yaw):
        if self.previous_base_yaw is None:
            self.base_unwrapped = float(yaw)
        else:
            self.base_unwrapped += math.remainder(yaw-self.previous_base_yaw, 2.*math.pi)
        self.previous_base_yaw = float(yaw)
        return self.base_unwrapped

    def _pending(self, history, base_yaw):
        """Finish a confirmed turn without inventing motion after input stops."""
        c, now = self.cfg, history.time
        stationary = np.linalg.norm(history.raw_linear[:, :2], axis=1).max() < c['signal_motion_speed_m_s']
        age = now-self.last_evidence
        if not self.engaged:
            if self.anchor is not None and age >= c['orbit_release_s']:
                self.reset(after=now)
            return None
        error = self.yaw_goal-base_yaw
        done = self.direction*error <= math.radians(c['orbit_finish_angle_deg'])
        if (stationary and done) or (not stationary and age >= c['orbit_release_s']):
            self.reset(after=now)
            return None
        # A brief position-evidence gap preserves the goal. A stationary user
        # may finish only that already verified goal, with zero feedforward.
        speed = self.direction*float(np.clip(self.direction*error/c['orbit_response_s'],
                                             0., c['orbit_max_rate_rad_s']))
        if abs(speed) <= 1e-12:
            return None
        return Orbit(0., self.angle, np.zeros((2, 2)), np.zeros(2), False, speed, True)

    def update(self, history, base_xy, base_yaw, dt):
        c = self.cfg
        now = history.time
        base_yaw = self._unwrap_base(base_yaw)
        if not history.step_enabled.all():
            self.reset(after=now)
            return None
        rows = [row for row in history.samples if row.time >= self.after]
        if len(rows) < 2:
            return None
        stamps = np.array([row.time for row in rows])
        if now-stamps[0]+1e-9 < c['orbit_confirm_s']:
            return None
        trace = np.stack([row.positions[:, :2] for row in rows])
        lines = trace[:, 1]-trace[:, 0]
        steps = np.arctan2(_cross_xy(lines[:-1], lines[1:]), np.sum(lines[:-1]*lines[1:], axis=1))
        step = float(steps[-1])
        local = max(0, int(np.searchsorted(stamps, now-c['orbit_confirm_s']+1e-9, side='right'))-1)
        recent = float(steps[local:].sum())
        velocity = recent/(now-stamps[local])
        direction = math.copysign(1., velocity)
        speed_floor = c['signal_rotation_speed_rad_s']*(.6 if self.anchor else 1.)
        if self.anchor and velocity*self.direction < -speed_floor:
            self.reset(after=now)
            return None
        if self.anchor:
            self.angle += step
        if abs(velocity) < speed_floor or step*direction <= 0.:
            return self._pending(history, base_yaw)

        fit = None
        continuing = self.anchor is not None
        for seconds in (c['orbit_window_s'], c['orbit_evidence_window_s']):
            start = max(0, int(np.searchsorted(stamps, now-seconds+1e-9, side='right'))-1)
            angles = steps[start:]
            angle = float(angles.sum())
            if angle*direction < c['orbit_min_direction_consistency']*np.abs(angles).sum():
                continue
            fit = self._fit(rows[start], rows[-1], base_xy, angle, continuing=continuing)
            if fit is not None:
                if not continuing:
                    self.anchor, self.pivot = rows[start], base_xy.copy()
                    self.angle, self.since, self.direction = angle, now, direction
                    self.rate = velocity
                    self.yaw_origin = base_yaw
                break
        # The unwrapped angle counts each incoming step once. A later verified
        # fit can recover a short missing slice without dropping an old goal.
        episode_fit = None
        recent_anchor = continuing and now-self.anchor.time <= c['orbit_episode_memory_s']
        if (continuing and (recent_anchor or (not self.engaged and fit is not None))
                and self.angle*direction > 0.):
            episode_fit = self._fit(self.anchor, rows[-1], self.pivot, self.angle,
                                    continuing=True, episode=True)
        if fit is None:
            if episode_fit is None:
                return self._pending(history, base_yaw)
            fit = episode_fit
        self.last_evidence = now
        self.rate += _alpha(dt, c['tracking_velocity_tau_s'])*(velocity-self.rate)

        if not self.engaged:
            travel = (episode_fit or fit)[1]
            if (now-self.since+1e-9 >= c['orbit_confirm_s']
                    and self.angle*self.direction >= math.radians(c['orbit_engage_angle_deg'])
                    and travel >= c['base_translation_min_m']):
                # The deadband gates entry; it is not a permanent angular loss.
                # The existing chassis ramp bounds the initial catch-up request.
                self.yaw_goal = self.yaw_origin+self.angle
                self.accepted_angle = self.angle
                self.engaged = True
        else:
            self.yaw_goal += self.angle-self.accepted_angle
            self.accepted_angle = self.angle

        speed = 0.
        if self.engaged:
            error = self.yaw_goal-base_yaw
            speed = direction*float(np.clip(direction*(self.rate+error/c['orbit_response_s']),
                                             0., c['orbit_max_rate_rad_s']))
        mixed = fit[0]
        translation = np.zeros(2)
        if mixed:
            residual = (trace[-1]-trace[local])-planar_arc(trace[local], base_xy, recent)
            translation, _ = common_motion(residual/(now-stamps[local]),
                                            math.cos(math.radians(c['signal_alignment_angle_deg'])))
        return Orbit(step, self.angle, planar_arc(trace[-2], base_xy, step), translation, mixed, speed, self.engaged)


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
