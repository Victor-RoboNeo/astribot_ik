"""Independent, position-limited single-arm reach probes for motion allocation.

The boundary is a local IK estimate along a ray, not a proof of the global
workspace. It uses no command velocity, balance, or artificial arm range limits.
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation


DEFAULT_REACH_CONFIG = {
    'reach_rotation_equivalent_length_m': 0.15,
    'reach_direction_cache_angle_deg': 10.0,
    'reach_initial_distance_m': 0.08,
    'reach_search_max_distance_m': 1.6,
    'reach_bracket_growth': 1.8,
    'reach_bisection_iterations': 5,
    'reach_ik_iterations': 24,
    'reach_probe_trust_region_rad': 0.16,
    'reach_position_tolerance_m': 0.001,
    'reach_orientation_tolerance_rad': 0.01,
    'reach_retry_s': 0.20,
}


class DirectionalReachProbe:
    """Estimate requested distance / arm-only ray boundary for each hand.

    Rays start at the calibrated arm posture, FK-transformed by the *current*
    torso/base pose. Directions combine torso-frame metres and scaled radians.
    Cached directions survive rigid torso/base motion. ``residuals`` contains
    the equivalent-metre residual of the rejected boundary trial, or zero when
    no failure was encountered. ``statuses`` explicitly distinguishes numerical
    failure and a search cap from a normally bracketed local IK boundary.
    ``current_ratios`` projects measured arm displacement onto the requested
    ray, using the same boundary; ``directions`` exposes that torso-local 6D
    unit ray. Neither measured quantity requires an additional IK solve.
    No robot configuration, world hand target, or task is modified.
    """
    def __init__(self, robot, cfg=None):
        self.robot = r = robot
        self.cfg = DEFAULT_REACH_CONFIG.copy()
        if cfg is not None:
            self.cfg.update({k: cfg[k] for k in self.cfg if k in cfg})
        for key, value in self.cfg.items():
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value <= 0):
                raise ValueError(f'{key} must be finite and positive')
        for key in ('reach_bisection_iterations', 'reach_ik_iterations'):
            if int(self.cfg[key]) != self.cfg[key]:
                raise ValueError(f'{key} must be an integer')
        if self.cfg['reach_bracket_growth'] <= 1:
            raise ValueError('reach_bracket_growth must exceed one')
        if not 0 < self.cfg['reach_direction_cache_angle_deg'] < 90:
            raise ValueError('reach_direction_cache_angle_deg must be in (0, 90)')
        self.scale = self.cfg['reach_rotation_equivalent_length_m']
        self.configuration = r.mink.Configuration(r.model)
        self.tasks = [r.mink.FrameTask(f'arm_{side}_tool', 'site',
                     position_cost=1., orientation_cost=self.scale, lm_damping=1e-5)
                      for side in ('left', 'right')]
        self.freezes = [r.mink.DofFreezingTask(r.model,
            dof_indices=sorted(set(range(r.model.nv)) - set(r.dids[7*i:7*i+7])))
                        for i in range(2)]
        self.limit = r.mink.ConfigurationLimit(r.model, gain=1.)
        self.cosine = math.cos(math.radians(self.cfg['reach_direction_cache_angle_deg']))
        self.solve_calls = 0
        self.reset(r.configuration.q)

    def reset(self, reference_q):
        self.reference_q = np.asarray(reference_q, dtype=float).copy()
        self.boundaries = np.zeros(2)
        self.residuals = np.zeros(2)
        self.ratios = np.zeros(2)
        self.current_ratios = np.zeros(2)
        self.directions = np.zeros((2, 6))
        self.statuses = ['unprobed', 'unprobed']
        self._cache = [None, None]
        self.reliable = np.zeros(2, dtype=bool)
        self.retry_elapsed = np.zeros(2)

    @staticmethod
    def _pose(transform):
        return transform.translation().copy(), Rotation.from_quat(
            transform.rotation().wxyz[[1, 2, 3, 0]])

    def _target(self, anchor, torso_rotation, direction, distance):
        position, rotation = anchor
        translation = torso_rotation @ (direction[:3] * distance)
        angular = torso_rotation @ (direction[3:] * distance / self.scale)
        quaternion = (Rotation.from_rotvec(angular) * rotation).as_quat()
        return self.robot.mink.SE3(np.r_[quaternion[[3, 0, 1, 2]], position + translation])

    def _trial(self, side, start_q, anchor, torso_rotation, direction, distance):
        r = self.robot
        task = self.tasks[side]
        task.set_target(self._target(anchor, torso_rotation, direction, distance))
        self.configuration.update(start_q)
        indices = r.dids[7*side:7*side+7]
        residual = float('inf')
        for _ in range(int(self.cfg['reach_ik_iterations'])):
            error = task.compute_error(self.configuration)
            position_error, angle_error = np.linalg.norm(error[:3]), np.linalg.norm(error[3:])
            residual = float(np.hypot(position_error, self.scale * angle_error))
            if (position_error <= self.cfg['reach_position_tolerance_m']
                    and angle_error <= self.cfg['reach_orientation_tolerance_rad']):
                return True, self.configuration.q.copy(), residual, False
            try:
                self.solve_calls += 1
                velocity = r.mink.solve_ik(self.configuration, [task], 1., 'daqp',
                    limits=[self.limit], constraints=[self.freezes[side]])
            except r.mink.NoSolutionFound:
                return False, start_q.copy(), residual, True
            if not np.isfinite(velocity).all():
                return False, start_q.copy(), residual, True
            # This trust region controls only the probe's numerical iteration;
            # it is neither an added command limit nor a shortened arm range.
            largest = float(np.max(np.abs(velocity[indices])))
            velocity *= min(1., self.cfg['reach_probe_trust_region_rad'] / max(largest, 1e-12))
            q = self.configuration.q.copy()
            r.mj.mj_integratePos(r.model, q, velocity, 1.)
            self.configuration.update(q)
        error = task.compute_error(self.configuration)
        position_error, angle_error = np.linalg.norm(error[:3]), np.linalg.norm(error[3:])
        residual = float(np.hypot(position_error, self.scale*angle_error))
        if (position_error <= self.cfg['reach_position_tolerance_m']
                and angle_error <= self.cfg['reach_orientation_tolerance_rad']):
            return True, self.configuration.q.copy(), residual, False
        return False, start_q.copy(), residual, False

    def _boundary(self, side, anchor_q, anchor, torso_rotation, direction):
        cfg = self.cfg
        maximum = cfg['reach_search_max_distance_m']
        angular = float(np.linalg.norm(direction[3:]))
        if angular > 1e-10:
            maximum = min(maximum, math.pi*self.scale/angular)
        low, high = 0., min(cfg['reach_initial_distance_m'], maximum)
        good_q = anchor_q.copy()
        rejected_residual, numerical_failure = 0., False
        while True:
            good, candidate, residual, numerical = self._trial(
                side, good_q, anchor, torso_rotation, direction, high)
            numerical_failure |= numerical
            if not good:
                rejected_residual = residual
                break
            low, good_q = high, candidate
            if high >= maximum - 1e-12:
                return maximum, 0., 'search-cap'
            high = min(maximum, high*cfg['reach_bracket_growth'])
        for _ in range(int(cfg['reach_bisection_iterations'])):
            middle = (low+high)/2.
            good, candidate, residual, numerical = self._trial(
                side, good_q, anchor, torso_rotation, direction, middle)
            numerical_failure |= numerical
            if good:
                low, good_q = middle, candidate
            else:
                high, rejected_residual = middle, residual
        # Keep the fallback finite and explicitly labelled if the first tiny
        # advance could not be solved; do not pretend it proves zero workspace.
        boundary = max(low, cfg['reach_position_tolerance_m'])
        status = 'numerical-failure' if numerical_failure else 'local-ik-boundary'
        if low == 0.:
            status = 'unresolved-at-reference'
        return boundary, max(0., rejected_residual), status

    def evaluate(self, targets, sides=(0, 1), dt=0., *, include_rotation=True, measured_q=None, measured_poses=None):
        """Use the reference wrist orientation for a position-only intent test."""
        r = self.robot
        self.ratios[:] = 0.
        self.current_ratios[:] = 0.
        self.directions[:] = 0.
        self.reliable[:] = False
        self.retry_elapsed += dt
        for side in sides:
            if side not in (0, 1):
                raise ValueError('reach probe side must be 0 or 1')
            q = (r.configuration.q if measured_q is None else measured_q).copy()
            qids = r.qids[7*side:7*side+7]
            q[qids] = self.reference_q[qids]
            self.configuration.update(q)
            anchor = self._pose(self.configuration.get_transform_frame_to_world(
                f'arm_{("left", "right")[side]}_tool', 'site'))
            torso_rotation = self.configuration.get_transform_frame_to_world(
                'astribot_torso_link_4', 'body').rotation().as_matrix()
            target = targets[side]
            rotation_vector = np.zeros(3)
            if include_rotation:
                delta_rotation = Rotation.from_quat(target.quaternion) * anchor[1].inv()
                rotation_vector = self.scale * (torso_rotation.T @ delta_rotation.as_rotvec())
            vector = np.r_[torso_rotation.T @ (target.position-anchor[0]), rotation_vector]
            distance = float(np.linalg.norm(vector))
            if not np.isfinite(distance):
                raise ValueError('reach target must be finite')
            if distance < 1e-9:
                self.residuals[side] = 0.
                self.statuses[side] = 'at-reference'
                continue
            direction = vector/distance
            self.directions[side] = direction
            cached = self._cache[side]
            if (cached is None or float(np.dot(direction, cached[0])) < self.cosine or
                    (not cached[4] and self.retry_elapsed[side]+1e-9 >= self.cfg['reach_retry_s'])):
                boundary, residual, status = self._boundary(side, q, anchor, torso_rotation, direction)
                # The tolerance-sized fallback is a diagnostic, not evidence
                # that the arm is at its limit. Require several resolved steps
                # above the positional/angular error floor before using a ray.
                error_floor = max(self.cfg['reach_position_tolerance_m'],
                                  self.scale*self.cfg['reach_orientation_tolerance_rad'])
                reliable = (status == 'local-ik-boundary' and np.isfinite(boundary)
                            and boundary >= 4*error_floor)
                cached = (direction.copy(), boundary, residual, status, reliable)
                self._cache[side] = cached
                self.retry_elapsed[side] = 0.
            _, self.boundaries[side], self.residuals[side], self.statuses[side], self.reliable[side] = cached
            if not self.reliable[side]:
                continue
            self.ratios[side] = distance/self.boundaries[side]
            if measured_poses is None:
                actual = self._pose(r.configuration.get_transform_frame_to_world(
                    f'arm_{("left", "right")[side]}_tool', 'site'))
            else:
                pose = measured_poses[side]
                actual = pose.position, Rotation.from_quat(pose.quaternion)
            actual_rotation_vector = np.zeros(3)
            if include_rotation:
                actual_rotation = actual[1] * anchor[1].inv()
                actual_rotation_vector = self.scale * (torso_rotation.T @ actual_rotation.as_rotvec())
            actual_vector = np.r_[torso_rotation.T @ (actual[0]-anchor[0]), actual_rotation_vector]
            self.current_ratios[side] = max(0., float(np.dot(actual_vector, direction))
                                            / self.boundaries[side])
        return self.ratios.copy()


class MeasuredReachStall:
    """Detect loss of positional progress even if the IK ray has no boundary."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.previous = None
        self.velocity = np.zeros((2, 3))
        self.elapsed = np.zeros(2)

    def evaluate(self, actual_xyz, previous_xyz, stroke, requested_velocity, enabled, dt):
        c = self.cfg
        if self.previous is not None:
            alpha = -np.expm1(-dt/c['signal_velocity_tau_s'])
            self.velocity += alpha*((actual_xyz-self.previous)/dt-self.velocity)
        self.previous = actual_xyz.copy()
        gap = previous_xyz-actual_xyz
        gap_size = np.linalg.norm(gap, axis=1)
        direction = gap/np.maximum(gap_size[:, None], 1e-9)
        forward = np.sum(direction*stroke, axis=1)
        travel = np.linalg.norm(stroke, axis=1)
        requested = np.sum(direction*requested_velocity, axis=1)
        progress = np.sum(direction*self.velocity, axis=1)
        # Account for normal following lag at speed. Demand net outward
        # translation and little actual progress before taking a stalled arm.
        # A stopped target can still qualify; a retreat cannot.
        stalled = (enabled & (travel >= c['reach_stall_min_travel_m']) &
                   (forward >= .5*travel) &
                   (gap_size >= c['reach_stall_gap_m'] + c['reach_tracking_allowance_s']*np.maximum(requested, 0.)) &
                   (requested >= -c['signal_motion_speed_m_s']) &
                   (progress <= c['reach_stall_speed_m_s'] + .5*np.maximum(requested, 0.)))
        self.elapsed[:] = np.where(stalled, self.elapsed+dt, 0.)
        return self.elapsed+1e-9 >= c['reach_stall_confirm_s']
