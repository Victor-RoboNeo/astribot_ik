"""Keep two-hand work in front of the body using yaw and planar assistance.

The physical wrist-to-TCP direction is the tool site's local -Y axis in the
installed T1 model. It is separate from the position-bearing work sector.
This module supplies intentions only; the caller retains the chassis ramp,
joint limits and physical balance checks.
"""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation


DEFAULT_FACING_CONFIG = {
    'facing_soft_angle_deg': 60.,
    'facing_max_angle_deg': 75.,
    'facing_release_angle_deg': 55.,
    'facing_confirm_s': .12,
    'facing_response_s': .5,
    'facing_finish_angle_deg': .5,
    'facing_translation_response_s': 1.2,
    'facing_finish_translation_m': .005,
    'facing_forward_projection_min': .2,
    'facing_history_yaw_deg': 15.,
    'facing_input_gap_s': .18,
    'facing_recent_position_s': .3,
    'facing_position_progress_m': .002,
}

SOURCE_NONE = 0
SOURCE_ORIENTATION = 1
SOURCE_POSITION = 2


@dataclass(frozen=True)
class FacingResult:
    active: bool
    yaw_velocity: float
    translation_velocity: np.ndarray
    position_angles_deg: np.ndarray
    forward_angles_deg: np.ndarray
    source: int
    conflict: bool


def _wrap(angle):
    return (np.asarray(angle)+math.pi) % (2.*math.pi)-math.pi


def _arc(angles, reference):
    """Two headings on their shortest common arc, near an unwrapped reference."""
    first = float(angles[0])
    second = first+float(_wrap(angles[1]-first))
    center = .5*(first+second)
    shift = 2.*math.pi*round((reference-center)/(2.*math.pi))
    pair = np.array([first+shift, second+shift])
    return pair, abs(second-first)


def project_working_cone(points, heading, base_xy, *, minimum_forward_m=.12,
                         half_angle_deg=75.):
    """Nearest world XY base point putting both points in one forward cone.

    All constraints are linear in the unknown base position. In two dimensions
    the Euclidean projection is either the current point, a line projection or
    the intersection of two active boundary lines.
    """
    points, base_xy = np.asarray(points, dtype=float), np.asarray(base_xy, dtype=float)
    if points.shape != (2, 2) or base_xy.shape != (2,) or not np.isfinite(points).all() or not np.isfinite(base_xy).all():
        raise ValueError('working-cone geometry requires two finite world XY points')
    if not (np.isfinite(heading) and np.isfinite(minimum_forward_m) and minimum_forward_m > 0.
            and np.isfinite(half_angle_deg) and 0. < half_angle_deg < 90.):
        raise ValueError('invalid forward cone')
    forward = np.array([math.cos(heading), math.sin(heading)])
    left = np.array([-forward[1], forward[0]])
    tangent = math.tan(math.radians(half_angle_deg))
    normals, bounds = [], []
    for point in points:
        for normal, offset in ((forward, minimum_forward_m),
                               (tangent*forward-left, 0.),
                               (tangent*forward+left, 0.)):
            length = np.linalg.norm(normal)
            normals.append(normal/length)
            bounds.append((normal@point-offset)/length)
    A, b = np.stack(normals), np.asarray(bounds)
    feasible = lambda point: bool(np.max(A@point-b) <= 1e-9)
    if feasible(base_xy):
        return base_xy.copy()
    candidates = []
    for normal, bound in zip(A, b):
        point = base_xy-(normal@base_xy-bound)*normal
        if feasible(point):
            candidates.append(point)
    for i in range(len(A)):
        for j in range(i):
            matrix = A[[i, j]]
            if abs(np.linalg.det(matrix)) <= 1e-10:
                continue
            point = np.linalg.solve(matrix, b[[i, j]])
            if feasible(point):
                candidates.append(point)
    if not candidates:
        raise ValueError('forward-cone projection has no feasible vertex')
    return min(candidates, key=lambda point: float(np.sum((point-base_xy)**2))).copy()


class FacingAssist:
    """Confirm a shared facing/work-sector violation, then finish its correction.

    Both grips and common movement history are required. Tool forward yaw is
    measured from the clutch-start direction, using net change rather than
    accumulating noise. A static abnormal pose, physical-forward-axis roll and
    a single moving wrist never establish a fresh intention. Both hands must
    also make a common horizontal positional stroke: orientation corroborates
    whole-body intent and cannot turn the base for in-place wrist rotation.
    The position stroke must still be recent and develop toward the same
    side/rear sector. Smaller shared yaw additionally needs the caller's
    position-intent flags. A confirmed stationary target may finish its goal.
    """
    def __init__(self, cfg=None, minimum_forward_m=.12):
        self.cfg = {**DEFAULT_FACING_CONFIG, 'orbit_max_rate_rad_s': .55,
                    'base_translation_min_m': .04}
        if cfg:
            self.cfg.update({key: cfg[key] for key in self.cfg if key in cfg})
        for key, value in self.cfg.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0.:
                raise ValueError(f'{key} must be finite and positive')
        c = self.cfg
        if not 0. < c['facing_release_angle_deg'] < c['facing_soft_angle_deg'] < c['facing_max_angle_deg'] < 90.:
            raise ValueError('require release < soft < max < 90 degrees')
        if not 0. < c['facing_forward_projection_min'] < 1.:
            raise ValueError('forward projection threshold must lie in (0, 1)')
        if not np.isfinite(minimum_forward_m) or minimum_forward_m <= 0.:
            raise ValueError('minimum forward distance must be finite and positive')
        self.minimum_forward_m = float(minimum_forward_m)
        self.reset()

    def reset(self):
        self.previous_base_yaw = self.base_unwrapped = None
        self.anchors = None
        self.position_progress_anchor = None
        self.elapsed = 0.
        self.last_common_position_motion = -math.inf
        self.forward_previous = self.forward_unwrapped = None
        self.forward_anchors = None
        self.forward_arc_reference = self.position_arc_reference = None
        self.last_targets = None
        self.pending_source = SOURCE_NONE
        self.pending_direction = self.pending_elapsed = 0.
        self.active = False
        self.source = SOURCE_NONE
        self.yaw_goal = None
        self.xy_goal = None
        self.conflict = False

    def _unwrap_base(self, yaw):
        if self.previous_base_yaw is None:
            self.base_unwrapped = float(yaw)
        else:
            self.base_unwrapped += float(_wrap(yaw-self.previous_base_yaw))
        self.previous_base_yaw = float(yaw)
        return self.base_unwrapped

    def _goal(self, pair, width, yaw):
        """Closest heading in a useful sector, using release slack if feasible."""
        c = self.cfg
        half = next((math.radians(c[key]) for key in ('facing_release_angle_deg',
                    'facing_soft_angle_deg', 'facing_max_angle_deg')
                     if width <= 2.*math.radians(c[key])+1e-10), None)
        if half is None:
            return None
        lower, upper = float(np.max(pair)-half), float(np.min(pair)+half)
        return float(np.clip(yaw, lower, upper))

    def update(self, targets, base_xy, base_yaw, enabled, dt, *, position_intent=None):
        c = self.cfg
        if not np.isfinite(dt) or dt <= 0. or not np.isfinite(base_yaw):
            raise ValueError('facing update requires finite yaw and positive dt')
        positions = np.asarray([p.position for p in targets], dtype=float)
        quaternions = np.asarray([p.quaternion for p in targets], dtype=float)
        base_xy, enabled = np.asarray(base_xy, dtype=float), np.asarray(enabled, dtype=bool)
        if (positions.shape != (2, 3) or quaternions.shape != (2, 4) or base_xy.shape != (2,)
                or enabled.shape != (2,) or not np.isfinite(positions).all()
                or not np.isfinite(quaternions).all() or not np.isfinite(base_xy).all()):
            raise ValueError('invalid two-hand facing geometry')
        matrices = Rotation.from_quat(quaternions).as_matrix()
        forward = -matrices[:, :, 1]
        horizontal = np.linalg.norm(forward[:, :2], axis=1)
        valid_forward = horizontal >= c['facing_forward_projection_min']
        position_world = np.arctan2(*(positions[:, :2]-base_xy)[:, ::-1].T)
        forward_world = np.arctan2(forward[:, 1], forward[:, 0])
        position_angles = np.degrees(_wrap(position_world-base_yaw))
        forward_angles = np.degrees(_wrap(forward_world-base_yaw))
        forward_angles[~valid_forward] = np.nan
        def result(active=False, yaw_velocity=0., translation=None, source=SOURCE_NONE, conflict=False):
            return FacingResult(bool(active), float(yaw_velocity), np.zeros(2) if translation is None else np.asarray(translation).copy(),
                                position_angles.copy(), forward_angles.copy(), int(source), bool(conflict))
        if not enabled.all():
            self.reset()
            return result()
        if dt > c['facing_input_gap_s']:
            self.reset()
        yaw = self._unwrap_base(float(base_yaw))
        if self.anchors is None:
            self.anchors = positions.copy()
        self.elapsed += dt
        if self.position_progress_anchor is None:
            self.position_progress_anchor = positions[:, :2].copy()
        else:
            # Net progress from the last accepted common-motion sample, not
            # the sum of per-frame jitter. Slow motion can cross this distance
            # over several frames; bounded idle noise cannot refresh recency.
            step = positions[:, :2]-self.position_progress_anchor
            lengths = np.linalg.norm(step, axis=1)
            if ((lengths >= c['facing_position_progress_m']).all()
                    and step[0]@step[1] >= .5*lengths[0]*lengths[1]):
                self.last_common_position_motion = self.elapsed
                self.position_progress_anchor = positions[:, :2].copy()
        recent_position = self.elapsed-self.last_common_position_motion <= c['facing_recent_position_s']
        # Invalid horizontal directions cannot contribute history. Re-anchor
        # that hand once it becomes usable so a vertical crossing is not yaw.
        if self.forward_previous is None:
            self.forward_previous = forward_world.copy()
            self.forward_unwrapped = forward_world.copy()
            self.forward_anchors = np.where(valid_forward, forward_world, np.nan)
        else:
            for i in range(2):
                if not valid_forward[i]:
                    self.forward_anchors[i] = np.nan
                elif not np.isfinite(self.forward_anchors[i]):
                    self.forward_unwrapped[i] = forward_world[i]
                    self.forward_anchors[i] = forward_world[i]
                else:
                    self.forward_unwrapped[i] += float(_wrap(forward_world[i]-self.forward_previous[i]))
            self.forward_previous = forward_world.copy()
        net_yaw = np.degrees(self.forward_unwrapped-self.forward_anchors)
        shared_yaw_history = bool(valid_forward.all() and
            ((net_yaw >= c['facing_history_yaw_deg']).all() or
             (net_yaw <= -c['facing_history_yaw_deg']).all()))
        intent = np.zeros(2, dtype=bool) if position_intent is None else np.broadcast_to(np.asarray(position_intent, dtype=bool), (2,))
        displacement = positions[:, :2]-self.anchors[:, :2]
        travel = np.linalg.norm(displacement, axis=1)
        stroke = intent & (travel >= c['base_translation_min_m'])
        shared_position_history = bool((travel >= c['base_translation_min_m']).all()
            and displacement[0]@displacement[1] >= .5*travel[0]*travel[1])
        position_pair, position_width = _arc(position_world,
            yaw if self.position_arc_reference is None else self.position_arc_reference)
        self.position_arc_reference = float(np.mean(position_pair))
        position_relative = np.degrees(position_pair-yaw)
        position_conflict = position_width > 2.*math.radians(c['facing_max_angle_deg'])+1e-9
        position_goal = None if position_conflict else self._goal(position_pair, position_width, yaw)
        position_soft = np.max(abs(position_relative)) > c['facing_soft_angle_deg']+1e-8
        common_displacement = np.mean(displacement, axis=0)
        displacement_angle = float(_wrap(math.atan2(common_displacement[1], common_displacement[0])-yaw))
        displacement_side_rear = abs(displacement_angle) > math.radians(c['facing_soft_angle_deg'])
        source, candidate_goal = SOURCE_NONE, None
        if valid_forward.all():
            pair, width = _arc(forward_world,
                yaw if self.forward_arc_reference is None else self.forward_arc_reference)
            self.forward_arc_reference = float(np.mean(pair))
            relative = np.degrees(pair-yaw)
            common_side = ((np.all(relative > c['facing_soft_angle_deg']+1e-8) and np.all(net_yaw > 0.))
                or (np.all(relative < -c['facing_soft_angle_deg']-1e-8) and np.all(net_yaw < 0.)))
            hard = np.max(abs(relative)) >= c['facing_max_angle_deg']-1e-8
            if common_side and shared_yaw_history and shared_position_history and recent_position and (hard or stroke.all()):
                orientation_goal = self._goal(pair, width, yaw)
                if orientation_goal is not None:
                    correction = orientation_goal-yaw
                    position_agrees = (position_soft and position_goal is not None
                                       and correction*(position_goal-yaw) > 1e-10)
                    movement_agrees = displacement_side_rear and correction*displacement_angle > 1e-10
                    if position_agrees or movement_agrees:
                        candidate_goal, source = orientation_goal, SOURCE_ORIENTATION
        if source == SOURCE_NONE and not position_conflict:
            hard = np.max(abs(position_relative)) >= c['facing_max_angle_deg']-1e-8
            soft = np.max(abs(position_relative)) > c['facing_soft_angle_deg']+1e-8
            if shared_position_history and recent_position and (hard or (soft and stroke.all())):
                candidate_goal = self._goal(position_pair, position_width, yaw)
                if candidate_goal is not None:
                    source = SOURCE_POSITION
        snapshot = np.c_[positions, quaternions]
        changed = self.last_targets is None or not np.allclose(snapshot, self.last_targets, rtol=0., atol=1e-7)
        self.last_targets = snapshot.copy()
        if source != SOURCE_NONE:
            xy_goal = project_working_cone(positions[:, :2], candidate_goal, base_xy,
                        minimum_forward_m=self.minimum_forward_m, half_angle_deg=c['facing_max_angle_deg'])
            error = candidate_goal-yaw
            useful = (abs(error) > math.radians(c['facing_finish_angle_deg'])
                      or np.linalg.norm(xy_goal-base_xy) > c['facing_finish_translation_m'])
            if not useful:
                source = SOURCE_NONE
        if not self.active:
            if source == SOURCE_NONE:
                self.pending_source = SOURCE_NONE
                self.pending_elapsed = 0.
                return result(conflict=position_conflict)
            direction = math.copysign(1., candidate_goal-yaw) if abs(candidate_goal-yaw) > 1e-9 else 0.
            if source != self.pending_source or direction*self.pending_direction < 0.:
                self.pending_source, self.pending_direction = source, direction
                self.pending_elapsed = 0.
            self.pending_elapsed += dt
            if self.pending_elapsed+1e-9 < c['facing_confirm_s']:
                return result(conflict=position_conflict)
            self.active, self.source = True, source
            self.yaw_goal, self.xy_goal = candidate_goal, xy_goal
        elif changed and source != SOURCE_NONE:
            # Recompute an absolute world heading. Never add an angle error to
            # the previous goal: a static target must yield a static goal.
            self.source, self.yaw_goal, self.xy_goal = source, candidate_goal, xy_goal
        elif changed and valid_forward.all() and np.max(abs(forward_angles)) <= c['facing_release_angle_deg'] and np.max(abs(position_angles)) <= c['facing_soft_angle_deg']:
            self.active = False
            self.source = SOURCE_NONE
            self.pending_source, self.pending_elapsed = SOURCE_NONE, 0.
            return result()
        # A stationary input can complete only its already confirmed world goal.
        self.xy_goal = project_working_cone(positions[:, :2], self.yaw_goal, base_xy,
                        minimum_forward_m=self.minimum_forward_m, half_angle_deg=c['facing_max_angle_deg'])
        self.conflict = bool(position_conflict or
                             (self.source == SOURCE_ORIENTATION and np.linalg.norm(self.xy_goal-base_xy) > c['facing_finish_translation_m']))
        yaw_error, xy_error = self.yaw_goal-yaw, self.xy_goal-base_xy
        if (abs(yaw_error) <= math.radians(c['facing_finish_angle_deg'])
                and np.linalg.norm(xy_error) <= c['facing_finish_translation_m']):
            self.active = False
            self.source = SOURCE_NONE
            self.pending_source, self.pending_elapsed = SOURCE_NONE, 0.
            return result(conflict=position_conflict)
        yaw_velocity = np.clip(yaw_error/c['facing_response_s'], -c['orbit_max_rate_rad_s'], c['orbit_max_rate_rad_s'])
        translation = xy_error/c['facing_translation_response_s']
        return result(True, yaw_velocity, translation, self.source, self.conflict)
