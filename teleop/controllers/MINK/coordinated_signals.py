"""Measure shared hand intent without depending on MuJoCo or an IK solver.

All vectors are in the world frame. Filtering applies only to these intent
measurements; this module never modifies the incoming end-effector targets.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np


DEFAULT_SIGNAL_CONFIG = {
    'signal_velocity_tau_s': 0.08,
    'signal_acceleration_tau_s': 0.12,
    'signal_jerk_tau_s': 0.15,
    'signal_direction_tau_s': 0.15,
    'signal_motion_speed_m_s': 0.004,
    'signal_rotation_speed_rad_s': 0.025,
    'signal_alignment_angle_deg': 30.0,
    'signal_min_baseline_m': 0.12,
    'signal_max_baseline_strain': 0.08,
    'signal_max_rotation_strain_ratio': 0.15,
    'signal_min_orbit_radius_m': 0.10,
    'signal_max_orbit_residual_ratio': 0.25,
    'signal_episode_idle_s': 0.6,
    'signal_reverse_cosine': -0.5,
}


@dataclass(frozen=True)
class CommonMotionResult:
    common_velocity: np.ndarray
    aligned: bool
    both_moving: bool
    common_yaw_velocity: float
    common_distance: float
    common_jerk: float
    rotation_active: bool
    moving: tuple[bool, bool]
    common_acceleration: np.ndarray
    raw_common_velocity: np.ndarray
    common_displacement: np.ndarray
    common_yaw_distance: float
    common_yaw_displacement: float
    yaw_source: str


def _alpha(dt, tau):
    return 1.0 if tau == 0 else -math.expm1(-dt / tau)


def _cross_xy(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def _world_rotvec(old, new):
    """Shortest world-frame rotation vector for normalized xyzw quaternions."""
    old_xyz, new_xyz = old[:3], new[:3]
    xyz = old[3] * new_xyz - new[3] * old_xyz - np.cross(new_xyz, old_xyz)
    scalar = float(np.dot(new, old))
    if scalar < 0:
        xyz, scalar = -xyz, -scalar
    sine = float(np.linalg.norm(xyz))
    if sine < 1e-12:
        return 2.0 * xyz
    return xyz * (2.0 * math.atan2(sine, max(0.0, scalar)) / sine)


def _read_targets(targets):
    try:
        if len(targets) != 2:
            raise ValueError('expected exactly two hand targets')
        positions = np.asarray([target.position for target in targets], dtype=float)
        quaternions = np.asarray([target.quaternion for target in targets], dtype=float)
    except (TypeError, AttributeError) as exc:
        raise ValueError('targets must contain two position/xyzw quaternion poses') from exc
    if (positions.shape != (2, 3) or quaternions.shape != (2, 4)
            or not np.isfinite(positions).all() or not np.isfinite(quaternions).all()):
        raise ValueError('hand targets must contain finite 3D positions and xyzw quaternions')
    norms = np.linalg.norm(quaternions, axis=1)
    if not np.isfinite(norms).all() or np.any(norms < 1e-10):
        raise ValueError('hand target quaternions must be nonzero')
    return positions.copy(), quaternions / norms[:, None]


class CommonMotionAnalyzer:
    """Extract common translation/yaw and bounded-duration motion episodes.

    ``common_distance`` is the magnitude of the episode's accumulated common
    displacement, rather than path length: small back-and-forth noise cannot
    accumulate into evidence for a large coordinated move. A substantial
    direction reversal starts a new episode. The episode also clears after
    ``signal_episode_idle_s`` with no shared translation or yaw.

    ``moving`` and ``both_moving`` describe the hands, including rotation.
    ``aligned`` describes translation after removing any verified chassis orbit.
    ``common_yaw_distance`` is the magnitude of signed accumulated common yaw.
    """
    def __init__(self, cfg=None):
        self.cfg = DEFAULT_SIGNAL_CONFIG.copy()
        if cfg is not None:
            self.cfg.update({key: cfg[key] for key in self.cfg if key in cfg})
        for key, value in self.cfg.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'{key} must be a finite number')
        for key in ('signal_velocity_tau_s', 'signal_acceleration_tau_s',
                    'signal_jerk_tau_s', 'signal_direction_tau_s'):
            if self.cfg[key] < 0:
                raise ValueError(f'{key} must be nonnegative')
        for key in ('signal_motion_speed_m_s', 'signal_rotation_speed_rad_s',
                    'signal_min_baseline_m', 'signal_min_orbit_radius_m',
                    'signal_episode_idle_s'):
            if self.cfg[key] <= 0:
                raise ValueError(f'{key} must be positive')
        if not 0 < self.cfg['signal_alignment_angle_deg'] < 90:
            raise ValueError('signal_alignment_angle_deg must be between 0 and 90')
        if not 0 <= self.cfg['signal_max_baseline_strain'] < 1:
            raise ValueError('signal_max_baseline_strain must be in [0, 1)')
        if not 0 <= self.cfg['signal_max_rotation_strain_ratio'] < 1:
            raise ValueError('signal_max_rotation_strain_ratio must be in [0, 1)')
        if not 0 <= self.cfg['signal_max_orbit_residual_ratio'] < 1:
            raise ValueError('signal_max_orbit_residual_ratio must be in [0, 1)')
        if not -1 <= self.cfg['signal_reverse_cosine'] < 0:
            raise ValueError('signal_reverse_cosine must be in [-1, 0)')
        self._alignment_cosine = math.cos(math.radians(self.cfg['signal_alignment_angle_deg']))
        self.reset()

    def reset(self, targets=None):
        state = None if targets is None else _read_targets(targets)
        self._previous = state
        self._previous_enabled = None
        self._hand_velocity = np.zeros((2, 3))
        self._hand_angular_velocity = np.zeros((2, 3))
        self._velocity = np.zeros(3)
        self._acceleration = np.zeros(3)
        self._jerk = 0.0
        self._yaw_velocity = 0.0
        self._clear_episode()

    def _clear_episode(self):
        self._displacement = np.zeros(3)
        self._yaw_displacement = 0.0
        self._direction = None
        self._yaw_direction = 0.0
        self._idle = 0.0

    def _result(self, *, velocity=None, aligned=False, moving=(False, False),
                yaw_velocity=0.0, rotation=False, raw_velocity=None, yaw_source='none'):
        return CommonMotionResult(
            common_velocity=np.zeros(3) if velocity is None else velocity.copy(),
            aligned=bool(aligned), both_moving=bool(all(moving)),
            common_yaw_velocity=float(yaw_velocity),
            common_distance=float(np.linalg.norm(self._displacement)),
            common_jerk=float(self._jerk), rotation_active=bool(rotation),
            moving=tuple(bool(on) for on in moving),
            common_acceleration=self._acceleration.copy(),
            raw_common_velocity=np.zeros(3) if raw_velocity is None else raw_velocity.copy(),
            common_displacement=self._displacement.copy(),
            common_yaw_distance=abs(float(self._yaw_displacement)),
            common_yaw_displacement=float(self._yaw_displacement), yaw_source=yaw_source,
        )

    def _base_orbit(self, old_xy, new_xy, base_xy, dt):
        """Return a signed angle and both displacements about the current base."""
        c = self.cfg
        old, new = old_xy - base_xy, new_xy - base_xy
        old_radius, new_radius = np.linalg.norm([old, new], axis=2)
        if min(old_radius.min(), new_radius.min()) < c['signal_min_orbit_radius_m']:
            return None

        # The hand-to-hand baseline measures a candidate turn independently of
        # translation. Only the individual hand paths can verify its pivot.
        a, b = old_xy[1] - old_xy[0], new_xy[1] - new_xy[0]
        lengths = np.linalg.norm([a, b], axis=1)
        if lengths.min() < c['signal_min_baseline_m']:
            return None
        angle = math.atan2(_cross_xy(a, b), np.dot(a, b))
        strain = abs(lengths[1] - lengths[0])
        if (abs(angle) < c['signal_rotation_speed_rad_s'] * dt
                or strain > c['signal_max_baseline_strain'] * lengths.max()
                or strain > max(1e-8, c['signal_max_rotation_strain_ratio']
                                * lengths.mean() * abs(angle))):
            return None
        hand_angles = np.arctan2(_cross_xy(old, new), np.sum(old * new, axis=1))
        if np.any(hand_angles * angle <= 0.):
            return None

        cosine, sine = math.cos(angle), math.sin(angle)
        rotated = old @ np.array([[cosine, sine], [-sine, cosine]])
        expected = rotated - old
        measured = new_xy - old_xy
        # Parallel, different-speed translation can mimic a small turn when
        # the hands sit on nearly the same radius line. A parallel orbit must
        # preserve both radii; prefer translation for the ambiguous case.
        if (np.dot(*measured) > 0
                and abs(_cross_xy(*measured)) <= 1e-8 * np.prod(np.linalg.norm(measured, axis=1))
                and np.any(np.abs(new_radius - old_radius) > 1e-8)):
            return None
        tolerance = np.maximum(1e-8, c['signal_max_orbit_residual_ratio']
                               * np.linalg.norm(expected, axis=1))
        if np.any(np.linalg.norm(measured - expected, axis=1) > tolerance):
            return None
        return angle, expected

    def update(self, targets, dt, hand_enabled=(True, True), *, base_xy=None, verified_orbit=None):
        if isinstance(dt, bool) or not np.isscalar(dt):
            raise ValueError('dt must be finite and positive')
        try:
            dt = float(dt)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError('dt must be finite and positive') from exc
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError('dt must be finite and positive')
        if base_xy is not None:
            base_xy = np.asarray(base_xy, dtype=float)
            if base_xy.shape != (2,) or not np.isfinite(base_xy).all():
                raise ValueError('base_xy must be a finite world XY position')
        current = _read_targets(targets)
        try:
            if len(hand_enabled) != 2:
                raise ValueError('hand_enabled must contain two flags')
            enabled = tuple(bool(flag) for flag in hand_enabled)
        except TypeError as exc:
            raise ValueError('hand_enabled must contain two flags') from exc
        if self._previous is None:
            self._previous = current
            self._previous_enabled = enabled
            return self._result()

        old_positions, old_quaternions = self._previous
        positions, quaternions = current
        # A hand re-enabled after a gap gets a fresh anchor. Its first target
        # jump cannot combine with the other hand to look like shared intent.
        active = np.array([on and (self._previous_enabled is None or was_on)
                           for on, was_on in zip(enabled, self._previous_enabled or enabled)])
        velocity = (positions - old_positions) / dt
        angular = np.asarray([_world_rotvec(old, new) / dt
                              for old, new in zip(old_quaternions, quaternions)])
        if not np.isfinite(velocity).all() or not np.isfinite(angular).all():
            raise ValueError('target change divided by dt must remain finite')
        velocity[~active] = 0.0
        angular[~active] = 0.0
        av = _alpha(dt, self.cfg['signal_velocity_tau_s'])
        self._hand_velocity += av * (velocity - self._hand_velocity)
        self._hand_angular_velocity += av * (angular - self._hand_angular_velocity)
        self._hand_velocity[~active] = 0.0
        self._hand_angular_velocity[~active] = 0.0
        speed_floor = self.cfg['signal_motion_speed_m_s']
        yaw_floor = self.cfg['signal_rotation_speed_rad_s']
        positional = (active & (np.linalg.norm(velocity, axis=1) >= speed_floor)
                      & (np.linalg.norm(self._hand_velocity, axis=1) >= speed_floor))
        rotational = (active & (np.linalg.norm(angular, axis=1) >= yaw_floor)
                      & (np.linalg.norm(self._hand_angular_velocity, axis=1) >= yaw_floor))
        moving = positional | rotational

        residual = velocity.copy()
        raw_yaw = 0.0
        if verified_orbit is not None:
            raw_yaw = verified_orbit.increment / dt
            residual[:, :2] -= verified_orbit.step_arc / dt
        elif base_xy is not None and positional.all():
            # Use the same current pivot for both samples. Subtracting two
            # differently moving base poses would invent target motion.
            orbit = self._base_orbit(old_positions[:, :2], positions[:, :2], base_xy, dt)
            if orbit is not None:
                angle, displacement = orbit
                raw_yaw = angle / dt
                residual[:, :2] -= displacement / dt
        speeds = np.linalg.norm(residual, axis=1)
        raw_common = np.zeros(3)
        aligned = False
        if positional.all() and speeds.min() >= speed_floor:
            cosine = float(np.dot(*residual) / np.prod(speeds))
            aligned = cosine >= self._alignment_cosine
            if aligned:
                raw_common = residual[int(np.argmin(speeds))].copy()
            else:
                common_sign = residual[0] * residual[1] > 0
                raw_common = np.where(common_sign, np.sign(residual[0])
                                      * np.minimum(abs(residual[0]), abs(residual[1])), 0.0)
        if np.linalg.norm(raw_common) < speed_floor:
            raw_common[:] = 0.0

        previous_velocity, previous_acceleration = self._velocity.copy(), self._acceleration.copy()
        self._velocity += av * (raw_common - self._velocity)
        self._acceleration += _alpha(dt, self.cfg['signal_acceleration_tau_s']) * (
            (self._velocity - previous_velocity) / dt - self._acceleration)
        self._jerk += _alpha(dt, self.cfg['signal_jerk_tau_s']) * (
            float(np.linalg.norm(self._acceleration - previous_acceleration)) / dt - self._jerk)
        self._yaw_velocity += av * (raw_yaw - self._yaw_velocity)
        translation_active = (np.linalg.norm(raw_common) >= speed_floor
                              and np.linalg.norm(self._velocity) >= speed_floor)
        rotation_active = (abs(raw_yaw) >= yaw_floor and abs(self._yaw_velocity) >= yaw_floor
                           and raw_yaw * self._yaw_velocity > 0)

        if translation_active or rotation_active:
            direction = raw_common / np.linalg.norm(raw_common) if translation_active else None
            reverse_translation = (direction is not None and self._direction is not None
                                   and np.dot(direction, self._direction)
                                   < self.cfg['signal_reverse_cosine'])
            reverse_yaw = (rotation_active and self._yaw_direction != 0
                           and raw_yaw * self._yaw_direction < 0)
            if reverse_translation or reverse_yaw:
                self._clear_episode()
            self._idle = 0.0
            if translation_active:
                self._displacement += raw_common * dt
                if self._direction is None:
                    self._direction = direction
                else:
                    self._direction += _alpha(dt, self.cfg['signal_direction_tau_s']) * (
                        direction - self._direction)
                    self._direction /= max(float(np.linalg.norm(self._direction)), 1e-12)
            if rotation_active:
                self._yaw_displacement += raw_yaw * dt
                self._yaw_direction = math.copysign(1.0, raw_yaw)
        else:
            self._idle += dt
            if self._idle >= self.cfg['signal_episode_idle_s'] - 1e-12:
                self._clear_episode()
        self._previous = current
        self._previous_enabled = enabled
        return self._result(
            velocity=self._velocity if translation_active else None,
            aligned=aligned, moving=moving,
            yaw_velocity=self._yaw_velocity if rotation_active else 0.0,
            rotation=rotation_active, raw_velocity=raw_common,
            yaw_source='base_orbit' if rotation_active else 'none',
        )


class SustainedTranslation:
    """Speed latch for coherent planar input, independent of wrist angles."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.source = None
        self.velocity = np.zeros(3)
        self.window = deque()
        self.elapsed = self.fast_time = 0.
        self.active = False

    def update(self, velocity, source, dt):
        c = self.cfg
        # A clutch, a switch of the moving hand, or a substantial reversal
        # starts a fresh window. Old input cannot qualify a new stroke.
        if (source is None or source != self.source or self.window and
                np.dot(self.velocity[:2], velocity[:2]) <= 0.):
            self.reset()
        if source is None:
            return False
        self.source = source
        self.velocity += _alpha(dt, c['signal_velocity_tau_s']) * (velocity-self.velocity)
        step = velocity[:2]*dt
        self.window.append((dt, step, np.linalg.norm(step)))
        self.elapsed += dt
        while self.elapsed-self.window[0][0] >= c['fast_window_s']:
            self.elapsed -= self.window.popleft()[0]
        displacement = np.linalg.norm(np.sum([row[1] for row in self.window], axis=0))
        path = sum(row[2] for row in self.window)
        speed = min(np.linalg.norm(velocity[:2]), np.linalg.norm(self.velocity[:2]))
        self.fast_time = self.fast_time+dt if speed >= c['fast_speed_enter_m_s'] else 0.
        coherent = displacement >= c['fast_min_travel_m'] and displacement >= c['fast_straightness']*path
        self.active = coherent and (speed >= c['fast_speed_exit_m_s'] if self.active else
                                    self.fast_time+1e-9 >= c['fast_confirm_s'])
        return self.active
