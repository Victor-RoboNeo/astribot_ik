"""Separate verified whole-body turns from scaled, local controller motion.

The XR-to-robot axes remain owned by the existing clutch mapper. Only a
position-verified, two-hand turn receives a full-scale chassis orbit; ordinary
translations and individual wrist rotations keep the original mapping.
"""
from collections import deque
from dataclasses import dataclass
import math
import time

import numpy as np

from ...trajectory import Pose
from .coordinated_tracking import planar_arc


DEFAULT_INPUT_CONFIG = {
    'input_turn_blend_s': .35,
    'input_turn_memory_s': 12.,
    'input_turn_max_center_radius_m': 1.5,
    'input_turn_max_span_change': .12,
    'input_turn_fit_tolerance_m': .006,
    'input_turn_fit_ratio': .30,
}


@dataclass(frozen=True)
class _TurnSample:
    time: float
    positions: np.ndarray
    targets: np.ndarray
    base_xy: np.ndarray
    angle: float


class CoordinatedInputMapper:
    """Wrap an IndependentClutchMapper without changing its public protocol.

    ``base_xy`` is a world-XY vector or a callable returning the current chassis
    position. ``clock`` permits deterministic replay. Configuration uses the
    existing orbit entry thresholds plus ``DEFAULT_INPUT_CONFIG``.
    """
    def __init__(self, mapper, *, base_xy, config=None, clock=time.monotonic):
        self.mapper = mapper
        self.base_xy = base_xy
        self.clock = clock
        self.cfg = {
            'orbit_engage_angle_deg': 8.,
            'base_translation_min_m': .04,
            'signal_min_baseline_m': .12,
            'orbit_min_angle_deg': 1.4,
            'orbit_min_direction_consistency': .80,
            **DEFAULT_INPUT_CONFIG,
        }
        if config is not None:
            self.cfg.update({k: config[k] for k in self.cfg if k in config})
        for key, value in self.cfg.items():
            if isinstance(value, bool) or not np.isscalar(value) or not np.isfinite(value) or value <= 0:
                raise ValueError(f'{key} must be finite and positive')
        if not 0 < self.cfg['input_turn_max_span_change'] < 1:
            raise ValueError('input_turn_max_span_change must be in (0, 1)')
        self._clear_turn()

    @property
    def rotation(self):
        return self.mapper.rotation

    @rotation.setter
    def rotation(self, value):
        self.mapper.rotation = value

    @property
    def scale(self):
        return self.mapper.scale

    def _clear_turn(self):
        self.samples = deque()
        self.previous_line = None
        self.raw_angle = 0.
        self.turn_angle = 0.
        self.turn_active = False
        self.previous_time = None
        self.blend_elapsed = 0.
        self.anchor = self.pivot = None
        self.angle_origin = 0.
        self.previous_targets = None

    def reset(self, actual=None):
        self.mapper.reset(actual)
        self._clear_turn()

    def _base_position(self):
        value = self.base_xy() if callable(self.base_xy) else self.base_xy
        value = np.asarray(value, dtype=float)
        if value.shape != (2,) or not np.isfinite(value).all():
            raise ValueError('coordinated input requires finite world chassis XY')
        return value.copy()

    def _fit(self, rows):
        """Fit one common, nonzero-radius circle to unscaled hand positions."""
        c = self.cfg
        first, last = rows[0], rows[-1]
        angle = last.angle-first.angle
        if abs(angle) < math.radians(c['orbit_engage_angle_deg']):
            return None
        angles = np.array([row.angle-first.angle for row in rows])
        if abs(angle) < c['orbit_min_direction_consistency']*np.abs(np.diff(angles)).sum():
            return None
        points = np.stack([row.positions[:, :2] for row in rows])
        spans = np.linalg.norm(points[:, 1]-points[:, 0], axis=1)
        if (spans.min() < c['signal_min_baseline_m']
                or np.max(np.abs(spans-spans[0])) > c['input_turn_max_span_change']*spans[0]):
            return None
        travel = np.linalg.norm(points[-1]-points[0], axis=1)
        if travel.min() < .25*travel.max():
            return None
        centers = points.mean(axis=1)
        if np.linalg.norm(centers[-1]-centers[0]) < c['base_translation_min_m']:
            return None
        # (I - R) pivot = current_midpoint - R initial_midpoint.
        matrices, rhs = [], []
        for turn, center in zip(angles, centers):
            if abs(turn) < math.radians(c['orbit_min_angle_deg']):
                continue
            cosine, sine = math.cos(turn), math.sin(turn)
            rotation = np.array([[cosine, -sine], [sine, cosine]])
            matrices.append(np.eye(2)-rotation)
            rhs.append(center-rotation@centers[0])
        if not matrices:
            return None
        pivot = np.linalg.lstsq(np.vstack(matrices), np.concatenate(rhs), rcond=None)[0]
        radius = np.linalg.norm(centers[0]-pivot)
        if not .10 <= radius <= c['input_turn_max_center_radius_m']:
            return None
        for turn, observed in zip(angles, points):
            arc = planar_arc(points[0], pivot, turn)
            residual = observed-points[0]-arc
            tolerance = c['input_turn_fit_tolerance_m']+c['input_turn_fit_ratio']*np.linalg.norm(arc, axis=1)
            if np.any(np.linalg.norm(residual, axis=1) > tolerance):
                return None
        return pivot

    def map(self, raw, actual, enabled):
        targets = self.mapper.map(raw, actual, enabled)
        if not all(enabled):
            if self.turn_active and self.previous_targets is not None:
                # Keep an already following hand continuous when the other
                # clutch releases; its old scaled reference is now obsolete.
                anchors = tuple(previous if active else measured for previous, active, measured
                                in zip(self.previous_targets, enabled, actual))
                self.mapper.reset(anchors)
                targets = self.mapper.map(raw, anchors, enabled)
            self._clear_turn()
            self.previous_targets = targets
            return targets
        now = float(self.clock())
        dt = 0. if self.previous_time is None else max(0., now-self.previous_time)
        self.previous_time = now
        positions = np.asarray(raw, dtype=float)[:, :3]@self.rotation.T
        line = positions[1, :2]-positions[0, :2]
        step_angle = 0.
        if self.previous_line is not None:
            if min(np.linalg.norm(line), np.linalg.norm(self.previous_line)) >= self.cfg['signal_min_baseline_m']:
                step_angle = math.atan2(self.previous_line[0]*line[1]-self.previous_line[1]*line[0],
                                        np.dot(self.previous_line, line))
                self.raw_angle += step_angle
        self.previous_line = line.copy()
        sample = _TurnSample(now, positions.copy(), np.stack([p.position for p in targets]),
                             self._base_position(), self.raw_angle)
        self.samples.append(sample)
        while len(self.samples) > 2 and now-self.samples[1].time > self.cfg['input_turn_memory_s']:
            self.samples.popleft()
        if not self.turn_active and len(self.samples) >= 3:
            # Prefer the whole stroke. A short window also permits a body turn
            # after an earlier, unrelated arm translation in the same clutch.
            rows = list(self.samples)
            starts = [0]
            for seconds in (4., .85):
                candidates = [i for i, row in enumerate(rows[:-1]) if now-row.time >= seconds]
                if candidates:
                    starts.append(candidates[-1])
            for start in dict.fromkeys(starts):
                pivot = self._fit(rows[start:])
                if pivot is not None:
                    self.anchor, self.pivot = rows[start], pivot
                    self.angle_origin = self.anchor.angle
                    self.turn_active = True
                    self.turn_angle = self.raw_angle-self.angle_origin
                    self.blend_elapsed = 0.
                    break
        elif self.turn_active:
            self.blend_elapsed += dt
            previous = self.samples[-2].positions[:, :2]
            motion = positions[:, :2]-previous
            sizes = np.linalg.norm(motion, axis=1)
            arc = planar_arc(previous, self.pivot, step_angle)
            expected_midpoint = arc.mean(axis=0)
            expected_size = float(np.linalg.norm(expected_midpoint))
            observed_midpoint = motion.mean(axis=0)
            # A verified body turn does not make later independent arm motion
            # into chassis yaw. Both hands and the midpoint must still support
            # an orbit around the fitted body pivot; the residual stays scaled.
            if (expected_size > 1e-10 and sizes.min() >= .25*sizes.max()
                    and observed_midpoint @ expected_midpoint >= .55*expected_size**2
                    and np.linalg.norm(observed_midpoint-expected_midpoint) <=
                        self.cfg['input_turn_fit_tolerance_m']+self.cfg['input_turn_fit_ratio']*expected_size):
                self.turn_angle += step_angle
        if not self.turn_active:
            self.previous_targets = targets
            return targets
        anchor = self.anchor
        input_arc = planar_arc(anchor.positions[:, :2], self.pivot, self.turn_angle)
        residual = positions-anchor.positions
        residual[:, :2] -= input_arc
        desired = anchor.targets+self.scale*residual
        desired[:, :2] += planar_arc(anchor.targets[:, :2], anchor.base_xy, self.turn_angle)
        blend = min(1., self.blend_elapsed/self.cfg['input_turn_blend_s'])
        blend = blend*blend*(3.-2.*blend)
        result = tuple(Pose((1.-blend)*target.position+blend*position, target.quaternion.copy())
                       for target, position in zip(targets, desired))
        self.previous_targets = result
        return result
