"""Prefer an exact wrist motion, then minimize joint travel without losing EEF tracking."""
import math
from weakref import proxy

import numpy as np
from qpsolvers import SolverError, solve_qp

# Penalize shoulder/elbow rotation more than the same angle at the wrist.
_JOINT_TRAVEL_WEIGHTS = np.array([4., 4., 4., 4., 1., 1., 1.])
_WRIST_POSITION_TOLERANCE = .0005  # m; leave margin inside the EEF hold deadband
# The full-body model follows physical chassis deflection even when the chassis
# command is zero. Permit only a small TCP residual for an otherwise exact axis.
_WHOLE_BODY_WRIST_POSITION_TOLERANCE = .0025  # m
_WRIST_ROTATION_TOLERANCE = math.radians(.25)
_WRIST_MIN_AXIS_ALIGNMENT = math.cos(math.radians(2.))
_CONSTRAINT_TOLERANCE = 1e-8
_PREVIOUS_VELOCITY_WEIGHT = 2.0  # Soft velocity-history weight, s/rad; not an A/J cap.


def _interval(direction, slack):
    """Scalar feasible interval for direction * displacement <= slack."""
    positive = direction > 1e-12
    negative = direction < -1e-12
    if np.any(slack[~(positive | negative)] < -_CONSTRAINT_TOLERANCE):
        return None
    low = np.max(slack[negative] / direction[negative], initial=-np.inf)
    high = np.min(slack[positive] / direction[positive], initial=np.inf)
    if low <= high:
        return low, high
    # Acceleration and braking bounds can describe the same scalar endpoint
    # with a few ulps of rounding difference. Preserve that feasible point.
    tolerance = 32 * np.finfo(float).eps * max(1., abs(low), abs(high))
    if np.isfinite(low) and np.isfinite(high) and low - high <= tolerance:
        middle = (low + high) / 2
        return middle, middle
    return None


class ArmMotionPreference:
    """Resolve dual-arm MINK redundancy from the configuration used for the solve."""

    def __init__(self, robot, *, whole_body=False):
        self.robot = proxy(robot)
        self.position_tolerance = (_WHOLE_BODY_WRIST_POSITION_TOLERANCE if whole_body else
                                   _WRIST_POSITION_TOLERANCE)
        self.sites = [robot.model.site(task.frame_name).id for task in robot.tasks]
        self.data = robot.mj.MjData(robot.model)
        self.quat = np.empty(4)
        self.home = (None if robot.sdk_home is None else
                     np.array([robot.sdk_home[0][name] for name in robot.joint_names]).reshape(2, 7))

    def _wrist_step(self, side, target, qids, dofs, G, h, shift):
        r = self.robot
        config = r.configuration
        current = config.get_transform_frame_to_world(r.tasks[side].frame_name, 'site')
        target_rotation = r.tasks[side].transform_target_to_world.rotation()
        relative = (target_rotation @ current.rotation().inverse()).wxyz
        relative = -relative if relative[0] < 0. else relative
        sine_half = np.linalg.norm(relative[1:])
        if sine_half <= 1e-12:
            return None
        desired_axis = relative[1:] / sine_half
        start = current.translation()
        other = shift.copy()
        other[dofs] = 0.
        slack = h - G @ other
        best_score, best = None, None
        for qid, dof in zip(qids[-3:], dofs[-3:]):
            jid = r.model.dof_jntid[dof]
            if r.model.jnt_type[jid] != r.mj.mjtJoint.mjJNT_HINGE:
                continue
            axis = config.data.xaxis[jid]
            # Absolute off-axis error alone accepts every axis when the whole
            # request is tiny. Require the rotation direction itself to align.
            if abs(desired_axis @ axis) < _WRIST_MIN_AXIS_ALIGNMENT:
                continue
            along = relative[1:] @ axis
            off_axis = np.linalg.norm(relative[1:] - along * axis)
            if off_axis > math.sin(_WRIST_ROTATION_TOLERANCE / 2):
                continue
            angle = 2 * math.atan2(along, relative[0])
            if abs(angle) <= 1e-9:
                continue
            if r.model.jnt_limited[jid]:
                low, high = r.model.jnt_range[jid]
                if not low <= config.q[qid] + angle <= high:
                    continue
            # Check the finite hinge arc before applying the displacement
            # bounds, including any acceleration/jerk bounds from the caller.
            offset = start - config.data.xanchor[jid]
            radial = offset - (offset @ axis) * axis
            endpoint = start + math.sin(angle) * np.cross(axis, radial) - 2 * math.sin(angle / 2)**2 * radial
            if np.linalg.norm(endpoint - target.position) > self.position_tolerance:
                continue
            bounds = _interval(G[:, dof], slack)
            if bounds is None:
                continue
            # Match FrameTask's closed-loop gain: a valid wrist branch must
            # not bypass the caller's gradual approach to the pose target.
            desired_step = angle * float(r.tasks[side].gain)
            step = np.clip(desired_step, *bounds)
            # Keep this exact branch while braking, even when hard dynamics
            # temporarily require a step away from the requested orientation.
            # Switching to a general solution would recruit shoulder/elbow
            # joints just to compensate for unavoidable wrist momentum.
            candidate = other.copy()
            candidate[dof] = step
            residual = self._tool_error(side, target, candidate)
            # Predict the signed step's full quaternion residual, including
            # necessary braking, overshoot or waiting at a feedback boundary.
            scalar = relative[0] * math.cos(step / 2) + along * math.sin(step / 2)
            predicted_angle = 2 * math.acos(min(1., abs(scalar)))
            # A bent wrist puts the TCP away from this hinge axis. Necessary
            # braking then has a predictable translational arc as well. Do not
            # reject the exact branch merely because that arc briefly moves
            # away from the target; otherwise shoulder/elbow joints are
            # recruited to compensate for unavoidable wrist momentum.
            predicted_position = start + math.sin(step) * np.cross(axis, radial) - 2 * math.sin(step / 2)**2 * radial
            predicted_position_error = np.linalg.norm(predicted_position - target.position)
            if (residual[0] > predicted_position_error + 1e-7
                    or residual[1] > predicted_angle + 1e-7):
                continue
            # Prefer actual task progress; the smallest projected angle can
            # instead select the axis nearly perpendicular to the request.
            score = (residual[1], residual[0], abs(step))
            if best_score is None or score < best_score:
                best_score, best = score, candidate
        return best

    def _minimum_travel(self, side, qids, dofs, G, h, equalities, shift, *, previous_step=None, dt=1.):
        r = self.robot
        J = r.configuration.get_frame_jacobian(r.tasks[side].frame_name, 'site')[:, dofs]
        _, s, vt = np.linalg.svd(np.vstack((J, equalities[:, dofs])), full_matrices=True)
        basis = vt[np.count_nonzero(s > s[0] * 1e-9):].T
        if not basis.shape[1]:
            return shift
        projected = G[:, dofs] @ basis
        slack = np.maximum(h - G @ shift, 0.)
        dq = shift[dofs]
        if previous_step is not None:
            # Keep the sparse weighted travel preference while giving it a
            # unique, continuous minimizer anchored to accepted joint velocity.
            # min sum(w*abs(step)) + history/2 * ||step-previous_step||_W^2.
            # Divide by dt so the preference has the same scale in velocity
            # coordinates when the control period changes.
            weights = _JOINT_TRAVEL_WEIGHTS
            history = _PREVIOUS_VELOCITY_WEIGHT / dt
            weighted = weights[:, None] * basis
            P = history * (basis.T @ weighted)
            c = history * ((dq - previous_step) @ weighted)
            if basis.shape[1] == 1:
                direction = basis[:, 0]
                bounds = _interval(projected[:, 0], slack)
                if bounds is None:
                    return shift
                curvature = P[0, 0]
                center = -c[0] / curvature
                radius = (weights @ np.abs(direction)) / curvature
                left, right = np.clip([center - radius, center + radius], *bounds)
                # The derivative is monotone, including jumps at joint-zero
                # crossings; bisection solves the strictly convex scalar case.
                for _ in range(44):
                    middle = (left + right) / 2.
                    derivative = (curvature * middle + c[0]
                                  + (weights * direction) @ np.sign(dq + direction * middle))
                    if derivative < 0.:
                        left = middle
                    else:
                        right = middle
                value = (left + right) / 2.
                nonzero = np.abs(direction) > 1e-12
                roots = -dq[nonzero] / direction[nonzero]
                nearest = roots[np.argmin(np.abs(roots - value))]
                if bounds[0] <= nearest <= bounds[1] and abs(nearest - value) < 1e-11:
                    value = nearest
                z = np.array([value])
            else:
                # Epigraph variables retain the L1 joint-travel preference at
                # rank loss; the velocity-history quadratic makes z unique.
                n = basis.shape[1]
                H = np.zeros((n + len(dq), n + len(dq)))
                H[:n, :n] = P
                gradient = np.r_[c, weights]
                inequalities = np.block([
                    [projected, np.zeros((len(slack), len(dq)))],
                    [basis, -np.eye(len(dq))],
                    [-basis, -np.eye(len(dq))],
                ])
                bounds = np.r_[slack, -dq, dq]
                try:
                    result = solve_qp(H, gradient, inequalities, bounds,
                                      solver='daqp', primal_tol=1e-9)
                except SolverError:
                    return shift
                if result is None:
                    return shift
                z = result[:n]
            candidate = shift.copy()
            candidate[dofs] += basis @ z
            return candidate
        if basis.shape[1] == 1:
            direction = basis[:, 0]
            bounds = _interval(projected[:, 0], slack)
            if bounds is None:
                return shift
            # In one dimension, the weighted median of the joints' zero
            # crossings exactly minimizes sum(weight * abs(step)).
            nonzero = np.abs(direction) > 1e-12
            roots = -dq[nonzero] / direction[nonzero]
            weight = _JOINT_TRAVEL_WEIGHTS[nonzero] * np.abs(direction[nonzero])
            order = np.argsort(roots)
            mass = np.cumsum(weight[order])
            middle = mass[-1] / 2
            # first = np.searchsorted(mass, middle, side='left')
            # last = np.searchsorted(mass, middle, side='right')
            # lo, hi = np.clip(roots[order[[first, last]]], *bounds)
            # # If more than one step has the same travel, prefer the one nearer Home.
            # home_q = r.posture.target_q[qids] if self.home is None else self.home[side]
            # home = (home_q - r.configuration.q[qids] - dq) @ direction
            # delta = direction * np.clip(home, lo, hi)
            first = np.searchsorted(mass, middle, side='left')
            last = np.searchsorted(mass, middle, side='right')
            lo, hi = np.clip(roots[order[[first, last]]], *bounds)
            # Same-travel steps stay on the Home side. Ongoing motion may keep its
            # previous nullspace rate only inside this interval.
            home_q = r.posture.target_q[qids] if self.home is None else self.home[side]
            home = (home_q - r.configuration.q[qids] - dq) @ direction
            z = np.clip(home, lo, hi)
            if previous_step is not None and np.max(np.abs(previous_step)) > 1e-6:
                weighted_direction = _JOINT_TRAVEL_WEIGHTS * direction
                scale = weighted_direction @ direction
                if scale > 1e-12:
                    continued = ((previous_step - dq) @ weighted_direction) / scale
                    z = np.clip(continued, lo, hi)
            delta = direction * z
        else:
            # At rank loss use a strictly convex minimum-motion objective in
            # the larger null space, with the same hard inequalities.
            weighted = _JOINT_TRAVEL_WEIGHTS[:, None] * basis
            try:
                z = solve_qp(basis.T @ weighted, dq @ weighted, projected, slack,
                             solver='daqp', primal_tol=1e-9)
            except SolverError:
                return shift
            if z is None:
                return shift
            delta = basis @ z
            if _JOINT_TRAVEL_WEIGHTS @ (np.abs(dq + delta) - np.abs(dq)) > 1e-9:
                return shift
        candidate = shift.copy()
        candidate[dofs] += delta
        return candidate

    def _tool_error(self, side, target, shift):
        r = self.robot
        self.data.qpos[:] = r.configuration.q
        r.mj.mj_integratePos(r.model, self.data.qpos, shift, 1.)
        r.mj.mj_kinematics(r.model, self.data)
        site = self.sites[side]
        p = np.linalg.norm(self.data.site_xpos[site] - target.position)
        r.mj.mju_mat2Quat(self.quat, self.data.site_xmat[site])
        angle = 2 * math.acos(min(1., abs(self.quat @ target.quaternion[[3, 0, 1, 2]])))
        return np.array([p, angle])

    def refine(self, velocity, dt, limits, equalities, *, targets, held, previous_velocity=None):
        """Preserve task progress; soft mode also follows accepted joint history."""
        G = np.vstack([limit.G for limit in limits if limit.G is not None])
        h = np.concatenate([limit.h for limit in limits if limit.G is not None])
        A = np.vstack(equalities)
        shift = velocity * dt

        def feasible(candidate):
            return (np.isfinite(candidate).all()
                    and np.max(G @ candidate - h, initial=0.) <= _CONSTRAINT_TOLERANCE
                    and np.max(np.abs(A @ (candidate - shift)), initial=0.) <= _CONSTRAINT_TOLERANCE)

        # The exact hinge arc is computed at the current body pose. If the
        # candidate moves the waist or base, only refine within its EEF null space.
        r = self.robot
        body_dofs = np.r_[r.torso_dids, r.base_dids if r.with_base else []].astype(int)
        body_still = np.max(np.abs(shift[body_dofs]), initial=0.) <= 1e-10
        for side, (target, is_held) in enumerate(zip(targets, held)):
            if is_held:
                continue
            dofs = self.robot._arm_dofs[side]
            qids = self.robot.qids[7 * side:7 * (side + 1)]
            candidate = self._wrist_step(side, target, qids, dofs, G, h, shift) if body_still else None
            if candidate is not None and feasible(candidate):
                shift = candidate
                continue
            previous_step = (None if previous_velocity is None else
                             np.asarray(previous_velocity)[7 * side:7 * (side + 1)] * dt)
            candidate = self._minimum_travel(side, qids, dofs, G, h, A, shift,
                                             previous_step=previous_step, dt=dt)
            if feasible(candidate) and np.max(np.abs(candidate - shift)) > 1e-9:
                # Null-space equality is differential. Reject a finite step
                # whose nonlinear pose is materially worse than MINK's step.
                primary = self._tool_error(side, target, shift)
                revised = self._tool_error(side, target, candidate)
                if np.all(revised <= primary + [.0001, math.radians(.05)]):
                    shift = candidate
        return shift / dt
