"""Hard support and centroidal-wrench constraints for the flat-floor simulator.

No slack is attached to these inequalities. EEF tracking and motion preferences
are objectives below them. This is not a certified whole-body dynamics controller:
payload/model errors, actuator tracking and external disturbances remain relevant.
"""
import hashlib
import json
from pathlib import Path

import mink
import mujoco
import numpy as np
from scipy.spatial import ConvexHull

from ...simulation_state import BalanceFault, WHEELS
from .ik_backend import IKInfeasible


def polygon(points):
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3 or not np.isfinite(points).all():
        raise BalanceFault('support requires at least three finite contact points')
    try:
        hull = ConvexHull(points)
    except Exception as exc:
        raise BalanceFault('support polygon is degenerate') from exc
    return points[hull.vertices], hull.equations[:, :2], -hull.equations[:, 2]


def yaw_frame(model, data, body):
    rotation = data.xmat[body].reshape(3, 3)
    yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def relative_com(model, data, body, jacobian=False):
    """Gravity projection in a yaw-only chassis frame; support moves with it."""
    rotation = yaw_frame(model, data, body)
    offset = data.subtree_com[body] - data.xpos[body]
    com = (rotation.T @ offset)[:2]
    if not jacobian:
        return com
    jc = np.zeros((3, model.nv)); jp = np.zeros_like(jc); jr = np.zeros_like(jc)
    mujoco.mj_jacSubtreeCom(model, data, jc, body)
    mujoco.mj_jacBody(model, data, jp, jr, body)
    axis = data.xmat[body].reshape(3, 3)[:, 0]
    den = axis[0]**2 + axis[1]**2
    if den < 0.5:
        raise BalanceFault('chassis orientation is outside the upright model')
    yaw_jac = np.array([-axis[2]*axis[0]/den, -axis[2]*axis[1]/den, 1.]) @ jr
    jac = (rotation.T @ (jc-jp))[:2] - np.outer([-com[1], com[0]], yaw_jac)
    return com, jac


class CenterTask(mink.Task):
    def __init__(self, guard):
        self.guard = guard
        super().__init__(np.full(2, guard.cfg['center_cost']), gain=0.1)

    def compute_error(self, configuration):
        return relative_com(configuration.model, configuration.data, self.guard.body) - self.guard.center

    def compute_jacobian(self, configuration):
        return relative_com(configuration.model, configuration.data, self.guard.body, True)[1]


class SupportBalance(mink.Limit):
    """Constrain relative CoM and the full-model predicted ground wrench.

Mink's decision is displacement, not velocity. M_base * (dq/dt - v)/dt +
bias_base gives the required root wrench. Positive normal load, a conservative
friction pyramid, and ZMP inside the inset support polygon are hard inequalities.
The nonlinear model is evaluated again before accepting any command.
"""
    def __init__(self, robot, config_path=None):
        self.robot = r = robot
        self.model, self.mj = r.model, r.mj
        source = Path(config_path or Path(__file__).parent/'config/balance.json')
        content = source.read_bytes(); self.cfg = json.loads(content)
        if not all(isinstance(v, (int, float)) and np.isfinite(v) and v > 0 for v in self.cfg.values()):
            raise ValueError('balance settings must be finite and positive')
        self.body = r.model.body('chassis_base').id
        self.wheels = [r.model.body(name).id for name in WHEELS]
        self.mass = float(r.model.body_subtreemass[self.body])
        gravity = np.asarray(r.model.opt.gravity)
        if not np.allclose(gravity[:2], 0) or gravity[2] >= 0:
            raise ValueError('balance policy requires vertical downward gravity')
        self.weight = self.mass * -gravity[2]
        # Wheel hub origins are not contact patches: inset them conservatively,
        # then intersect with the measured contact hull when telemetry is present.
        wheel_points = np.array([r.model.body_pos[i, :2] for i in self.wheels])
        self.vertices, self.nominal_A, raw_b = polygon(wheel_points)
        self.nominal_b = raw_b-self.cfg['support_margin_m']
        self.center = np.mean(self.vertices, axis=0)
        if np.min(self.nominal_b-self.nominal_A@self.center) <= 0:
            raise ValueError('support margin removes the entire support polygon')
        self.A, self.b = self.nominal_A.copy(), self.nominal_b.copy()
        self.ground_z = 0.
        self.previous_velocity = np.zeros(r.model.nv)
        # Wheels are driven by the chassis controller, not independent IK DOFs.
        # Keep their measured velocity in inverse dynamics; do not invent an
        # instantaneous wheel stop on every IK cycle.
        self.dynamic_dofs = np.unique(np.r_[r.dids, r.torso_dids,
                                            np.arange(r.base_dadr, r.base_dadr+6)]).astype(int)
        self.dynamic_data = mujoco.MjData(r.model)
        self.validation_data = mujoco.MjData(r.model)
        self.center_task = CenterTask(self)
        cost = np.zeros(r.model.nv); cost[r.dids] = 1.; cost[r.torso_dids] = 1.
        self.brake_posture = mink.PostureTask(r.model, cost=cost)
        self.brake_base = mink.FrameTask('chassis_base', 'body', position_cost=1., orientation_cost=1.)
        self.diagnostics = {}
        self.provenance = {
            'policy': 'support-and-centroidal-wrench', 'hard_constraints': True,
            'config': self.cfg, 'config_source': str(source.resolve()),
            'config_sha256': hashlib.sha256(content).hexdigest(), 'mass_kg': self.mass,
            'support_wheels': list(WHEELS), 'nominal_support_vertices_m': self.vertices.tolist(),
            'nonlinear_command_verification': True, 'head_view_task': False,
            'scope': 'flat floor, current inertial model; no unconditional dynamic stability guarantee',
            'failure': 'reject target command, try constrained braking, otherwise raise BalanceFault',
            'capture_constraint': 'relative CoM + sqrt(height/g) * relative CoM velocity inside support; conservative braking reserve, not a full viability proof',
        }

    def set_measured(self, q, velocity, support_world=None, ground_z=0.):
        velocity = np.asarray(velocity, dtype=float)
        if velocity.shape != (self.model.nv,) or not np.isfinite(velocity).all():
            raise BalanceFault('invalid measured velocity for balance')
        self.previous_velocity = velocity.copy()
        self.ground_z = float(ground_z)
        self.A, self.b = self.nominal_A.copy(), self.nominal_b.copy()
        d = self.validation_data; d.qpos[:] = q; d.qvel[:] = velocity
        mujoco.mj_forward(self.model, d)
        if support_world is not None:
            rotation = yaw_frame(self.model, d, self.body)
            points = (np.asarray(support_world)-d.xpos[self.body]) @ rotation
            _, a, b = polygon(points[:, :2])
            self.A = np.vstack((self.A, a))
            self.b = np.r_[self.b, b-self.cfg['contact_margin_m']]
        self.check_state(d)

    def check_state(self, data):
        com = relative_com(self.model, data, self.body)
        margin = float(np.min(self.b-self.A@com))
        tilt = float(np.arccos(np.clip(data.xmat[self.body].reshape(3, 3)[2, 2], -1, 1)))
        self.diagnostics.update(measured_margin_m=margin, tilt_rad=tilt, com_local_xy=com.tolist())
        if margin < -self.cfg['verification_tolerance_m']:
            raise BalanceFault(f'measured CoM outside inset support polygon ({margin:.4f} m)')
        if tilt > self.cfg['maximum_tilt_rad']:
            raise BalanceFault(f'chassis tilt exceeds balance envelope ({np.degrees(tilt):.2f} deg)')
        return margin

    def _wrench_geometry(self, data, reserve=0.):
        yaw = yaw_frame(self.model, data, self.body)
        rotation = data.xmat[self.body].reshape(3, 3)
        transform = np.zeros((6, 6))
        transform[:3, :3] = yaw.T
        transform[3:, 3:] = yaw.T @ rotation
        height = data.xpos[self.body, 2]-self.ground_z
        # ZMP relative to chassis XY, times Fz. Torque is about chassis origin.
        numerator = np.array([[-height, 0., 0., 0., -1., 0.],
                              [0., -height, 0., 1., 0., 0.]])
        normal = np.array([0., 0., 1., 0., 0., 0.])
        zmp = self.A @ numerator - np.outer(self.b-reserve, normal)
        mu = self.cfg['friction_coefficient']/np.sqrt(2.) * (.98 if reserve else 1.)
        friction = np.array([[1, 0, -mu, 0, 0, 0], [-1, 0, -mu, 0, 0, 0],
                             [0, 1, -mu, 0, 0, 0], [0, -1, -mu, 0, 0, 0]])
        rows = np.vstack((zmp, friction, -normal))
        normal_fraction = self.cfg['minimum_normal_force_fraction'] + (.01 if reserve else 0.)
        rhs = np.r_[np.zeros(len(zmp)+4), -normal_fraction*self.weight]
        return transform, numerator, rows, rhs

    def compute_qp_inequalities(self, configuration, dt):
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError('balance timestep must be finite and positive')
        d = self.dynamic_data
        d.qpos[:] = configuration.q; d.qvel[:] = self.previous_velocity
        mujoco.mj_forward(self.model, d)
        self.check_state(d)
        com, jac = relative_com(self.model, d, self.body, True)
        mass = np.empty((self.model.nv, self.model.nv))
        if hasattr(d, 'qM'):  # MuJoCo <= 3.3
            mujoco.mj_fullM(self.model, mass, d.qM)
        else:
            mujoco.mj_fullM(self.model, d, mass)
        root = slice(self.robot.base_dadr, self.robot.base_dadr+6)
        reserve = self.cfg['linearization_margin_m']
        transform, _, rows, rhs = self._wrench_geometry(d, reserve)
        w = np.zeros((6, self.model.nv))
        w[:, self.dynamic_dofs] = (transform@mass[root, :])[:, self.dynamic_dofs]/dt**2
        a0 = np.zeros(self.model.nv); a0[self.dynamic_dofs] = -self.previous_velocity[self.dynamic_dofs]/dt
        bias = transform@(d.qfrc_bias[root]+mass[root, :]@a0)
        horizon = np.sqrt(max(d.subtree_com[self.body, 2]-self.ground_z, .01)/-self.model.opt.gravity[2])
        G = np.vstack((self.A@jac, (1+horizon/dt)*(self.A@jac), rows@w))
        h = np.r_[self.b-reserve-self.A@com, self.b-reserve-self.A@com, rhs-rows@bias]
        # Wrench rows contain M/dt^2 and can be many orders larger than joint
        # rows. Equivalent row normalization avoids losing precision at bounds;
        # the nonlinear verifier still checks physical metres/newtons.
        scale = np.maximum(np.linalg.norm(G, axis=1), 1e-12)
        return mink.Constraint(G/scale[:, None], h/scale)

    def validate(self, q, velocity, dt):
        """Recompute nonlinear FK, M, bias and wrench at the candidate state."""
        d = self.validation_data
        d.qpos[:] = q; d.qvel[:] = self.previous_velocity
        d.qvel[self.dynamic_dofs] = velocity[self.dynamic_dofs]
        mujoco.mj_forward(self.model, d)
        com, jac = relative_com(self.model, d, self.body, True)
        margin = float(np.min(self.b-self.A@com))
        horizon = np.sqrt(max(d.subtree_com[self.body, 2]-self.ground_z, .01)/-self.model.opt.gravity[2])
        capture_margin = float(np.min(self.b-self.A@(com+horizon*(jac@d.qvel))))
        d.qacc[:] = 0
        d.qacc[self.dynamic_dofs] = (d.qvel[self.dynamic_dofs]-self.previous_velocity[self.dynamic_dofs])/dt
        tau = np.empty(self.model.nv); mujoco.mj_rne(self.model, d, 1, tau)
        root = slice(self.robot.base_dadr, self.robot.base_dadr+6)
        transform, numerator, rows, rhs = self._wrench_geometry(d)
        wrench = transform@tau[root]
        zmp = numerator@wrench/wrench[2] if wrench[2] > 0 else np.full(2, np.nan)
        zmp_margin = float(np.min(self.b-self.A@zmp)) if np.isfinite(zmp).all() else -float('inf')
        violation = float(np.max(rows@wrench-rhs))
        valid = (np.isfinite(wrench).all() and margin >= -self.cfg['verification_tolerance_m']
                 and capture_margin >= -self.cfg['verification_tolerance_m']
                 and violation <= self.cfg['verification_tolerance_n'])
        return valid, {'command_margin_m': margin, 'predicted_zmp_margin_m': zmp_margin,
                       'command_capture_margin_m': capture_margin,
                       'predicted_zmp_local_xy': zmp.tolist(), 'predicted_normal_force_n': float(wrench[2]),
                       'wrench_violation': violation}

    def brake_tasks(self, configuration, hold_q=None):
        self.brake_posture.set_target(configuration.q if hold_q is None else hold_q)
        self.brake_base.set_target(configuration.get_transform_frame_to_world('chassis_base', 'body'))
        return [self.brake_posture, self.brake_base]

    def solve(self, tasks, dt, limits, constraints, brake=False, hold_q=None, *,
              fallback_constraints=(), command_history=None, refine_posture=None,
              targets=None, hand_enabled=(True, True)):
        r = self.robot
        current = r.configuration.q.copy()
        self.diagnostics.update(braking=bool(brake), acceleration_only_brake=False)
        # Validate native bounds and the hard inequalities after any backtracking.
        def linearize(active_limits):
            return [(type(lim).__name__, lim.compute_qp_inequalities(r.configuration, dt))
                    for lim in active_limits]

        inequalities = linearize(limits)
        rejections = []
        equalities = []
        def accepted(v):
            if not np.isfinite(v).all():return None
            displacement = v*dt
            for name, limit in inequalities:
                if limit.G is None:
                    continue
                residual = limit.G@displacement-limit.h
                row = int(np.argmax(residual))
                if residual[row] > 1e-7:
                    rejections.append({'linear_violation': float(residual[row]),
                                       'linear_limit': name, 'linear_row': row})
                    return None
            freeze_error = float(np.max(np.abs(v[r.frozen]), initial=0.))
            if freeze_error > 1e-8:
                rejections.append({'freeze_error':freeze_error});return None
            equality_error = max((float(np.max(np.abs(J@displacement + e)))
                                  for J, e in equalities), default=0.)
            if equality_error > 1e-7:
                rejections.append({'equality_error':equality_error});return None
            q = current.copy(); mujoco.mj_integratePos(self.model, q, v, dt)
            for name in r.controlled_joint_names:
                joint = self.model.joint(name); adr = joint.qposadr[0]
                if self.model.jnt_limited[joint.id]:
                    lo, hi = self.model.jnt_range[joint.id]
                    if q[adr] < lo-1e-8 or q[adr] > hi+1e-8:return None
            valid, info = self.validate(q, v, dt)
            if valid:
                self.diagnostics.update(info)
                return v
            rejections.append(info)
            return None
        stop = self.brake_tasks(r.configuration, hold_q if brake else None)
        objectives = ([stop] if brake else [tasks+[self.center_task], stop])
        last_error = None
        for index, objective in enumerate(objectives + ([stop] if command_history is not None else [])):
            emergency = index == len(objectives)
            is_braking = brake or index > 0
            active_limits = limits
            if emergency:
                # Keep the hard physical limits. Request the usual smooth stop,
                # then let support override only the necessary joint velocities.
                active_limits = [command_history.acceleration_brake if lim is command_history else lim
                                 for lim in limits]
                inequalities = linearize(active_limits)
                stop_q = current.copy()
                stop_q[r.reference_qids] += command_history.stop_velocity(dt, slice(None)) * dt
                objective = self.brake_tasks(r.configuration, stop_q)
            # Robot posture couplings can yield to verified emergency braking;
            # native limits, permanent freezes and balance inequalities remain.
            # A policy can also require a DOF freeze on automatic fallback.
            if brake:
                active_constraints = constraints
            elif index:
                active_constraints = [r.freeze, *fallback_constraints]
            else:
                active_constraints = constraints
            equalities = [(task.compute_jacobian(r.configuration),
                           task.gain*task.compute_error(r.configuration))
                          for task in active_constraints]
            try:
                # DAQP's default primal tolerance (1e-6) can accept a solution
                # outside our 1e-7 linear check, notably the small jerk bounds.
                v = r.solve_velocity(objective, dt, limits=active_limits, constraints=active_constraints,
                                     targets=targets, hand_enabled=hand_enabled,
                                     brake=is_braking, primal_tol=1e-9)
            except (mink.NoSolutionFound, IKInfeasible) as exc:
                last_error = exc
                continue
            alpha = 1.
            result = accepted(v)
            if result is not None and not is_braking and refine_posture is not None:
                preferred = refine_posture(result, dt, [limit for _, limit in inequalities],
                                           [J for J, _ in equalities])
                if preferred is not None:
                    checked = accepted(preferred)
                    if checked is not None:
                        result = checked
            if result is None:
                # Slow the upper body toward rest or measured coasting. Preserve
                # the QP's chassis velocity: scaling it toward zero can violate
                # the hard acceleration/jerk interval even for tiny backtracks.
                arm_torso = np.setdiff1d(np.r_[r.dids, r.torso_dids], r.frozen)
                planar = r.base_dids if r.with_base else np.empty(0, dtype=int)
                adjustable = arm_torso if r.chassis_ramp is not None else np.r_[arm_torso, planar]
                hold, coast = np.zeros_like(v), np.zeros_like(v)
                coast[adjustable] = self.previous_velocity[adjustable]
                if r.chassis_ramp is not None:
                    hold[planar] = coast[planar] = v[planar]
                anchors = [coast, hold] if r.chassis_ramp is not None else [hold, coast]
                if equalities:
                    # Keep any stance or inactive EEF equality throughout the
                    # backtrack, without moving the chassis off its chosen rate.
                    J = np.vstack([row[0] for row in equalities])
                    desired = -np.concatenate([row[1] for row in equalities])/dt
                    correction = np.linalg.lstsq(
                        J[:, adjustable], desired[:, None]-J@np.column_stack(anchors), rcond=None)[0]
                    for i, anchor in enumerate(anchors):
                        anchor[adjustable] += correction[:, i]
                for alpha in (.8, .5, .25, .125, .0625, .015625, 0.):
                    for anchor in anchors:
                        result = accepted(anchor+alpha*(v-anchor))
                        if result is not None:
                            break
                    if result is not None:
                        break
            if result is not None:
                self.diagnostics.update(braking=is_braking, step_fraction=alpha,
                                        acceleration_only_brake=emergency)
                self.diagnostics['kinematic_constraints_active'] = len(active_constraints) > 1
                self.previous_velocity[self.dynamic_dofs] = result[self.dynamic_dofs]
                return result
        self.failure = {'qpos':current.tolist(), 'qvel':self.previous_velocity.tolist(),
                        'A':self.A.tolist(), 'b':self.b.tolist(), 'ground_z':self.ground_z,
                        'dt':dt, 'brake':brake, 'rejections':rejections}
        raise BalanceFault(f'no nonlinear-verified balanced motion or braking command: {last_error or (rejections[:2] if rejections else "candidate rejected")}')
