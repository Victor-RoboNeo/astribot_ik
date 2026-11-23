"""Mink-only common-hand allocation and secondary joint posture selection.

The signal classifier and geometric reach probes never command the robot.
World EEF targets remain owned by the input mapper. Torso yaw is globally
frozen by MinkRobot, including its independently verified braking path.
"""
import hashlib
import json
from pathlib import Path

import mink
import numpy as np
from qpsolvers import SolverError, solve_qp
from scipy.spatial.transform import Rotation

from .coordinated_signals import CommonMotionAnalyzer, DEFAULT_SIGNAL_CONFIG, SustainedTranslation
from .coordinated_reach import DirectionalReachProbe, DEFAULT_REACH_CONFIG, MeasuredReachStall
from .coordinated_tracking import ChassisOrbit, DEFAULT_TRACKING_CONFIG, MotionHistory, PredictiveAssist


DEFAULT_MOTION_CONFIG = {
    'arm_assist_start': .90,
    'arm_actual_activation_fraction': .88,
    'arm_assist_release': .84,
    'arm_assist_confirm_s': .10,
    'base_rescue_start': .98,
    'base_rescue_lag_m': .008,
    'base_rescue_lag_s': .15,
    'common_distance_threshold_m': .12,
    'common_jerk_threshold_m_s3': 1.5,
    'jerk_min_distance_m': .012,
    'base_translation_min_m': .04,
    'fast_speed_enter_m_s': .18,
    'fast_speed_exit_m_s': .10,
    'fast_confirm_s': .10,
    'fast_window_s': .28,
    'fast_min_travel_m': .035,
    'fast_straightness': .80,
    'fast_base_share': .55,
    'fast_torso_share': .25,
    'base_assist_speed_m_s': .14,
    'reach_stall_min_travel_m': .028,
    'reach_stall_gap_m': .016,
    'reach_tracking_allowance_s': .16,
    'reach_stall_speed_m_s': .022,
    'reach_stall_confirm_s': .20,
    'reach_release_travel_m': .012,
    'vertical_enter_xy_ratio': .35,
    'vertical_exit_xy_ratio': .55,
    'vertical_torso_share': .5,
    'vertical_response_s': .45,
    'vertical_torso_center_cost': 1.5,
    'vertical_upright_cost': 3.,
    'vertical_direction_window_s': .16,
    'arm_current_cost': .015,
    'arm_shape_hold_cost': 3.,
    'body_velocity_cost': 2.,
    'base_velocity_cost': 2.,
    'base_yaw_velocity_cost': 4.,
    'body_rescue_cost': .04,
    'torso_current_cost': .2,
    'torso_default_cost': .5,
    'torso_default_relaxation_s': 1.5,
    'torso_default_q': [.26, -.52, .26],
    'home_posture_relaxation_s': 1.25,
    'home_posture_max_correction_rad_s': .25,
    'body_acceleration_cost': .08,
    'velocity_decay_s': .3,
    'rotation_priority_ratio': 8.,
    'stationary_eef_cost': 30.,
    'eef_response_s': .07,
    'eef_orientation_cost_ratio': .51,
    'eef_linear_feedforward': .85,
    'eef_angular_feedforward': .94,
    'eef_position_correction_m_s': .62,
    'eef_orientation_correction_rad_s': 13.,
    'eef_max_linear_m_s': .85,
    'eef_max_angular_rad_s': 14.,
    'eef_priority_start_m': .045,
    'eef_priority_full_m': .14,
    'eef_orientation_min_fraction': .66,
    'eef_position_priority_boost': .50,
    'arm_soft_room_rad': .22,
    'arm_soft_room_cost': .11,
    'arm_soft_room_speed_rad_s': .55,
}


class VelocityTask(mink.Task):
    """Desired velocity on selected generalized DOFs, expressed as displacement."""
    def __init__(self, model, ids):
        self.ids = np.asarray(ids, dtype=int)
        super().__init__(np.zeros(len(self.ids)))
        self.J = np.eye(model.nv)[self.ids]
        self.error = np.zeros(len(self.ids))

    def prepare(self, velocity, dt, cost):
        self.error[:] = -np.asarray(velocity)*dt
        self.cost[:] = cost

    def compute_error(self, configuration):
        return self.error

    def compute_jacobian(self, configuration):
        return self.J


class BodyTranslationTask(mink.Task):
    """Common linear velocity of the upper torso in the world frame."""
    def __init__(self, robot, *, torso_only=False):
        super().__init__(np.zeros(3))
        self.torso_only = torso_only
        self.robot = robot
        self.body = robot.model.body('astribot_torso_link_4').id
        self.error = np.zeros(3)

    def prepare(self, velocity, dt, cost):
        self.error[:] = -np.asarray(velocity)*dt
        self.cost[:] = cost

    def compute_error(self, configuration):
        return self.error

    def compute_jacobian(self, configuration):
        jacobian = np.zeros((3, configuration.model.nv))
        self.robot.mj.mj_jacBody(configuration.model, configuration.data,
                                jacobian, None, self.body)
        if self.torso_only:
            torso = self.robot.torso_dids[:3]
            waist_jacobian = np.zeros_like(jacobian)
            waist_jacobian[:, torso] = jacobian[:, torso]
            return waist_jacobian
        return jacobian


def _bounded(values, limit):
    return values*min(1., limit/max(np.linalg.norm(values), 1e-12))


class WorldToolVelocity(mink.Task):
    """One MINK objective for the measured tool's world-frame twist."""
    def __init__(self, robot, side):
        super().__init__(np.ones(6))
        self.site = robot.model.site(f'arm_{side}_tool').id
        self.mj = robot.mj
        self.jacobian = np.zeros((6, robot.model.nv))
        self.error = np.zeros(6)

    def linearize(self, configuration):
        self.mj.mj_jacSite(configuration.model, configuration.data, self.jacobian[:3],
                           self.jacobian[3:], self.site)

    def prepare(self, velocity, dt, position_cost, orientation_cost):
        self.error[:] = -velocity*dt
        self.cost[:3] = position_cost
        self.cost[3:] = orientation_cost

    def compute_error(self, configuration):
        return self.error

    def compute_jacobian(self, configuration):
        return self.jacobian


class CoordinatedMotion:
    diagnostic_columns = [
        'mode', 'common_vx_m_s', 'common_vy_m_s', 'common_vz_m_s',
        'common_yaw_rad_s', 'common_distance_m', 'common_jerk_m_s3',
        'left_reach_fraction', 'right_reach_fraction',
        'left_actual_reach_fraction', 'right_actual_reach_fraction',
        'left_arm_shape_held', 'right_arm_shape_held',
        'base_active', 'torso_active', 'rotation_priority', 'base_reach_rescue',
        'left_reach_reliable', 'right_reach_reliable',
        'left_reach_boundary_m', 'right_reach_boundary_m',
        'fast_translation', 'fast_planar_speed_m_s',
        'left_reach_stalled', 'right_reach_stalled',
        'predictive_assist', 'predictive_lag_m', 'mixed_orbit', 'yaw_reference_rad_s',
        'left_wrist_weight_scale', 'right_wrist_weight_scale',
    ]
    MODE = {'arms': 0, 'torso': 1, 'reach-base': 2,
            'common-translation': 3, 'common-rotation': 4,
            'mixed-base': 5, 'settle': 6, 'common-vertical': 7, 'fast-translation': 8}

    def __init__(self, robot, config_path=None, *, sdk_home=None):
        if not robot.with_base or not robot.with_torso:
            raise ValueError('coordinated requires --with-base --with-torso')
        self.robot = r = robot
        source = Path(config_path or Path(__file__).parent/'config/coordinated.json').resolve()
        content = source.read_bytes()
        supplied = json.loads(content)
        if not isinstance(supplied, dict):
            raise ValueError('coordinated configuration must be a JSON object')
        self.cfg = {**DEFAULT_SIGNAL_CONFIG, **DEFAULT_REACH_CONFIG,
                    **DEFAULT_TRACKING_CONFIG, **DEFAULT_MOTION_CONFIG, **supplied}
        self._validate()
        self.analyzer = CommonMotionAnalyzer(self.cfg)
        self.reach = DirectionalReachProbe(r, self.cfg)
        self.fast = SustainedTranslation(self.cfg)
        self.history = MotionHistory(self.cfg)
        self.orbit = ChassisOrbit(self.cfg)
        self.predictor = PredictiveAssist(self.cfg)
        self.tracking_tasks = [WorldToolVelocity(r, side) for side in ('left', 'right')]
        self.home_qids = np.r_[r.qids, r.torso_qids[:3]]
        self.home_dids = np.r_[r.dids, r.torso_dids[:3]]
        self.home_q = r.seed.copy()
        self.home_q[r.torso_qids[:3]] = self.cfg['torso_default_q']
        home_reference = {'name': 'initial-joints'}
        if sdk_home is not None:
            positions, profile = sdk_home
            for name in r.controlled_joint_names:
                self.home_q[r.model.joint(name).qposadr[0]] = positions[name]
            home_reference = {key: profile[key] for key in ('name', 'source_sha256')}
        self.home_fk = r.mj.MjData(r.model)
        self.home_sites = [task.site for task in self.tracking_tasks]
        ids = [r.model.joint(name).id for name in r.controlled_joint_names]
        self.preview_ranges = r.model.jnt_range[ids].copy()
        self.preview_ranges[~r.model.jnt_limited[ids]] = [-np.inf, np.inf]
        self.preview_rates = np.array([r.joint_velocity_limits.get(name, np.inf)
                                       for name in r.controlled_joint_names])
        self.stall = MeasuredReachStall(self.cfg)
        self.current = mink.PostureTask(r.model, cost=0.)
        self.shape = mink.PostureTask(r.model, cost=0.)
        self.default = mink.PostureTask(r.model, cost=0.)
        self.base_velocity = VelocityTask(r.model, r.base_dids)
        self.handoff_base_xy = VelocityTask(r.model, r.base_dids[:2])
        self.arm_room = VelocityTask(r.model, r.dids)
        self.smoothing = VelocityTask(r.model, np.r_[r.base_dids, r.torso_dids[:3]])
        self.body_velocity = BodyTranslationTask(r)
        self.waist_velocity = BodyTranslationTask(r, torso_only=True)
        self.upright = mink.FrameTask('astribot_torso_link_4', 'body', position_cost=0.,
                                      orientation_cost=[self.cfg['vertical_upright_cost']]*2 + [0.],
                                      gain=.35)
        self.freeze_torso = mink.DofFreezingTask(r.model, dof_indices=r.torso_dids[:3].tolist())
        self.provenance = {
            'profile': 'coordinated', 'head_task': False, 'head_tracking_input': False,
            'mode_codes': self.MODE.copy(),
            'config_source': str(source), 'config_sha256': hashlib.sha256(content).hexdigest(),
            'config': self.cfg, 'upstream_dependency': None,
            'torso_yaw': 'globally frozen, including balance braking',
            'reach_semantics': 'position-displacement ray at reference wrist orientation; native-position-only multi-step Mink IK',
            'allocation': 'verified common orbit, vertical folding, predicted tracking lag, sustained planar speed, shared translation, directional reach or measured position stall',
            'base_yaw': 'windowed hand orbit about measured chassis center, adjacent-angle feedback and yaw priority over fitted translation',
            'tracking': 'world tool velocity feedforward and bounded pose feedback; native joint preview reduces wrist priority under positional contention',
            'base_intent': 'coherent net planar travel for speed, displacement or reach assist; no new motion during settling',
            'vertical_motion': 'track shared EEF height by folding the torso under an upright upper body; ramp planar chassis to rest',
            'base_rate_limit': r.chassis_ramp.provenance,
            'inactive_hand': 'cached world EEF target retained; normal IK equality; physical balance braking can take precedence',
            'arm_shape_hold': 'strong soft posture after verified reach or measured stall; release on world target retreat',
            'single_hand_base_assist': 'follow horizontal tool displacement since verified handoff, with feedforward and model-scale position correction',
            'home_posture': {**home_reference, 'priority': 'secondary in the EEF and body task null space'},
        }
        self.set_reference(r.configuration.q)

    def _validate(self):
        for key in (*DEFAULT_MOTION_CONFIG, *DEFAULT_TRACKING_CONFIG):
            value = self.cfg[key]
            if isinstance(value, (int, float)):
                if not np.isfinite(value) or value <= 0:
                    raise ValueError(f'{key} must be finite and positive')
        c = self.cfg
        if not (c['predict_lag_m'] < c['predict_full_lag_m']
                and c['eef_priority_start_m'] < c['eef_priority_full_m']
                and max(c[k] for k in ('orbit_min_midpoint_support', 'orbit_max_shift_ratio',
                                       'orbit_min_direction_consistency', 'eef_orientation_min_fraction',
                                       'eef_linear_feedforward', 'eef_angular_feedforward')) <= 1):
            raise ValueError('invalid tracking thresholds or fractions')
        if not 0 < c['arm_assist_release'] < c['arm_assist_start'] < c['base_rescue_start'] <= 1:
            raise ValueError('require release < arm assist < base rescue <= 1')
        if not c['arm_assist_release'] < c['arm_actual_activation_fraction'] <= c['arm_assist_start']:
            raise ValueError('actual arm activation must lie between release and requested activation')
        if not c['fast_speed_exit_m_s'] < c['fast_speed_enter_m_s'] or c['fast_confirm_s'] > c['fast_window_s']:
            raise ValueError('require ordered speed thresholds and a confirmation inside the speed window')
        if max(c['fast_base_share'], c['fast_torso_share'], c['fast_straightness']) > 1:
            raise ValueError('fast shares and straightness must not exceed one')
        if not 0 < c['vertical_enter_xy_ratio'] < c['vertical_exit_xy_ratio'] < 1:
            raise ValueError('require 0 < vertical entry ratio < vertical exit ratio < 1')
        if not 0 < c['vertical_torso_share'] <= 1:
            raise ValueError('vertical torso share must be in (0, 1]')
        if not 0 < c['eef_orientation_cost_ratio'] <= 1:
            raise ValueError('EEF orientation cost ratio must be in (0, 1]')
        values = np.asarray(c['torso_default_q'], dtype=float)
        if values.shape != (3,) or not np.isfinite(values).all():
            raise ValueError('torso_default_q must contain three finite pitch angles')
        for name, value in zip(self.robot.torso_joint_names[:3], values):
            joint = self.robot.model.joint(name)
            if self.robot.model.jnt_limited[joint.id]:
                lo, hi = self.robot.model.jnt_range[joint.id]
                if not lo <= value <= hi:
                    raise ValueError(f'default torso angle outside native range: {name}')

    def set_reference(self, q):
        self.reference_q = np.array(q, copy=True)
        self.reach.reset(q)
        self.analyzer.reset()
        self.shape_q = np.array(q, copy=True)
        self.default_q = np.array(q, copy=True)
        self.default_q[self.robot.torso_qids[:3]] = self.cfg['torso_default_q']
        self.default.set_target(self.default_q)
        self.shape.set_target(self.shape_q)
        self.previous_targets = None
        self.previous_velocity = np.zeros(self.robot.model.nv)
        self.previous_ratios = np.zeros(2)
        self.positional_reach = np.zeros(2, dtype=bool)
        self.held = np.zeros(2, dtype=bool)
        self.hold_direction = np.zeros((2, 3))
        self.hold_target = [None, None]
        self.hold_base_xy = np.zeros((2, 2))
        self.hold_tool_xy = np.zeros((2, 2))
        self.hold_release_distance = np.zeros(2)
        self.diagnostics = np.zeros(len(self.diagnostic_columns))
        self.cancel_elastic()

    def cancel_elastic(self):
        # Shared SDK lifecycle hook: B/A/recalibration cancel all motion history.
        self.settle_armed = False
        self.hand_enabled = np.zeros(2, dtype=bool)
        self.hand_origin = np.zeros((2, 3))
        self.vertical_origin = None
        self.previous_velocity[:] = 0.
        self.held[:] = False
        self.hold_target[:] = [None, None]
        self.assist_elapsed = np.zeros(2)
        self.rescue_elapsed = np.zeros(2)
        self.rescued = np.zeros(2, dtype=bool)
        self.was_torso_only = False
        self.previous_ratios[:] = 0.
        self.positional_reach[:] = False
        self.wrist_only = False
        self.fast.reset()
        self.history.reset()
        self.orbit.reset()
        self.predictor.reset()
        self.wrist_weights = np.ones(2)
        self.stall.reset()
        self.analyzer.reset(self.previous_targets)
        self.constraints = []
        self.braking_constraints = ()

    def can_settle(self, calibrated):
        return bool(calibrated and self.settle_armed)

    def sync_targets(self, targets):
        self.vertical_origin = None
        self.hand_enabled[:] = False
        self.previous_targets = tuple(targets)
        self.analyzer.reset(targets)
        self.fast.reset()
        self.history.reset()
        self.orbit.reset()
        self.predictor.reset()
        self.wrist_weights = np.ones(2)
        self.stall.reset()
        self.diagnostics[:] = 0.

    def accept_velocity(self, velocity, *, brake=False):
        self.previous_velocity[:] = 0. if brake else velocity

    def refine_home(self, velocity, dt, limits, equality_jacobians):
        """Choose a closer joint pose within the primary Mink step's redundancy."""
        r, c = self.robot, self.cfg
        if not self.home_active or not np.isfinite(velocity).all():
            return None
        free = np.r_[np.repeat(~self.held, 7), np.full(3, self.home_torso_active)]
        free &= ~np.isin(self.home_dids, r.frozen)
        dids, qids = self.home_dids[free], self.home_qids[free]
        if not len(dids):
            return None

        # Preserve both tool twists, the body allocation and all hard equalities.
        # The chassis and arms that have handed off at their reach limit cannot
        # participate in the posture correction.
        rows = [*equality_jacobians, *(task.jacobian for task in self.tracking_tasks)]
        for task in self.home_body_tasks:
            active = task.cost > 0.
            if active.any():
                rows.append(task.compute_jacobian(r.configuration)[active])
        _, singular, vt = np.linalg.svd(np.vstack(rows)[:, dids], full_matrices=True)
        rank = np.count_nonzero(singular > max(singular[0], 1.) * 1e-9)
        basis = vt[rank:].T
        if not basis.shape[1]:
            return None

        dq = velocity * dt
        error = r.configuration.q[qids] + dq[dids] - self.home_q[qids]
        gain = -np.expm1(-dt / c['home_posture_relaxation_s'])
        gradient = gain * (basis.T @ error)
        if np.linalg.norm(gradient) < 1e-9:
            return None

        # A reduced QP in the orthonormal null space inherits all of Mink's
        # native, chassis and linear balance limits. Zero correction is feasible.
        G = [basis, -basis]
        h = [np.full(2 * len(dids), c['home_posture_max_correction_rad_s'] * dt)]
        for limit in limits:
            if limit.G is None:
                continue
            slack = limit.h - limit.G @ dq
            if np.min(slack, initial=0.) < -1e-8:
                return None
            projected = limit.G[:, dids] @ basis
            nonzero = np.linalg.norm(projected, axis=1) > 1e-12
            G.append(projected[nonzero])
            h.append(np.maximum(slack[nonzero], 0.))
        G, h = np.vstack(G), np.concatenate(h)
        try:
            solution = solve_qp(np.eye(len(gradient)), gradient, G, h,
                                solver='daqp', primal_tol=1e-9)
        except SolverError:
            return None
        if (solution is None or not np.isfinite(solution).all()
                or np.max(G @ solution - h) > 1e-9):
            return None
        correction = basis @ solution
        if np.linalg.norm(error + correction) >= np.linalg.norm(error):
            return None
        refined = velocity.copy()
        refined[dids] += correction / dt

        # The equalities are first order. Check that the integrated tools have
        # not shifted measurably at the control step's actual size.
        d = self.home_fk
        def tool_fk(v):
            d.qpos[:] = r.configuration.q
            r.mj.mj_integratePos(r.model, d.qpos, v, dt)
            r.mj.mj_kinematics(r.model, d)
            return d.site_xpos[self.home_sites], d.site_xmat[self.home_sites].reshape(2, 3, 3)

        p0, R0 = tool_fk(velocity)
        p1, R1 = tool_fk(refined)
        position_shift = np.linalg.norm(p1 - p0, axis=1)
        angle_shift = Rotation.from_matrix(R1 @ R0.transpose(0, 2, 1)).magnitude()
        if np.max(position_shift) > .00015 or np.max(angle_shift) > .0015:
            return None
        return refined

    def _reach_rescue(self, ratios, gap, velocity, dt, planar_reach):
        c = self.cfg
        self.rescued &= self.held & planar_reach
        lag_xy = np.linalg.norm(gap[:, :2], axis=1)
        speed_xy = np.linalg.norm(velocity[:, :2], axis=1)
        waiting = (self.was_torso_only & self.held & planar_reach &
                   (lag_xy >= c['base_rescue_lag_m']+c['reach_tracking_allowance_s']*speed_xy))
        self.rescue_elapsed[:] = np.where(waiting, self.rescue_elapsed+dt, 0.)
        self.rescued |= self.rescue_elapsed+1e-9 >= c['base_rescue_lag_s']
        self.rescued |= (self.held & planar_reach & (ratios >= c['base_rescue_start']) &
                         (self.reach.current_ratios >= c['base_rescue_start']))
        return bool(self.rescued.any())

    def _plan_base_translation(self, velocity, dt):
        """Constrain the planned stroke; balance may relinquish it to brake."""
        ramp = self.robot.chassis_ramp
        to_body = ramp.sdk_jacobian(self.robot.configuration)[:2, self.robot.base_dids[:2]]
        length = np.linalg.norm(velocity)
        reference = np.r_[to_body@velocity * min(1., self.cfg['base_assist_speed_m_s']/max(length, 1e-9)), 0.]
        actual = to_body.T@ramp.approach_velocity(dt, reference)[:2]
        self.handoff_base_xy.prepare(actual, dt, 0.)
        self.constraints.append(self.handoff_base_xy)

    def _vertical_velocity(self, positions, common, enabled, competing_planar_intent):
        """Fold under a centered, level chest while following shared height."""
        c = self.cfg
        planar, height = np.linalg.norm(common[:2]), abs(common[2])
        threshold = c['signal_motion_speed_m_s']
        if not enabled.all() or self.wrist_only or competing_planar_intent:
            self.vertical_origin = None
            return None
        torso = self.robot.configuration.data.xpos[self.body_velocity.body]
        rows = self.history.window(c['vertical_direction_window_s'])
        if rows and all(row.enabled.all() for row in rows):
            stroke = rows[-1].positions-rows[0].positions
            horizontal = np.linalg.norm(stroke[:, :2], axis=1)
            same_height_direction = stroke[0, 2]*stroke[1, 2] > 0.
            ratio = horizontal/np.maximum(np.abs(stroke[:,2]), .004)
            if self.vertical_origin is not None and np.any((horizontal > .012) &
                                                            (ratio > c['vertical_exit_xy_ratio'])):
                self.vertical_origin = None
        else:
            same_height_direction, ratio = False, np.full(2, np.inf)
        if self.vertical_origin is None:
            if not (height >= threshold and planar <= c['vertical_enter_xy_ratio']*height
                    and same_height_direction and np.max(ratio) <= c['vertical_enter_xy_ratio']):
                return None
            self.vertical_origin = (rows[0].positions[:, 2].copy(), torso.copy())
        anchor_z, torso_start = self.vertical_origin
        changes = positions[:, 2]-anchor_z
        travel = (np.sign(changes[0])*np.min(np.abs(changes))
                  if changes[0]*changes[1] > 0. else 0.)
        # Share the stroke with the arms. Assigning the whole displacement to
        # the torso builds an unreachable height error during a deep squat;
        # that error can keep asking it to lower while the hands are rising.
        share = c['vertical_torso_share']
        desired = torso_start.copy()
        desired[2] += share*travel
        velocity = (desired - torso)/c['vertical_response_s']
        velocity[2] += share*common[2]
        return velocity

    def _preview_capacity(self, task, velocity, side, torso_active):
        """Small local box-constrained estimate; hard limits stay in the MINK QP."""
        r, c = self.robot, self.cfg
        indices = np.arange(side*7, (side+1)*7)
        if torso_active:
            indices = np.r_[indices, 14:17]
        qids, dids = np.r_[r.qids, r.torso_qids], np.r_[r.dids, r.torso_dids]
        q = r.configuration.q[qids[indices]]
        limits, rates = self.preview_ranges[indices], self.preview_rates[indices]
        low, high = np.clip((limits-q[:, None])/c['predict_horizon_s'],
                            -rates[:, None], rates[:, None]).T
        scale = np.r_[np.ones(3), np.full(3, c['reach_rotation_equivalent_length_m'])]
        J = task.jacobian[:, dids[indices]]*scale[:, None]
        v = velocity*scale
        request = np.linalg.norm(v)
        if request < .015:
            return 1.
        # A damped solution followed by a few projected corrections is cheap
        # enough for the control loop and also detects directional joint stops.
        joint_velocity = np.clip(J.T @ np.linalg.solve(J@J.T + 4e-4*np.eye(6), v), low, high)
        step = 1./max(np.sum(J*J), 1e-6)
        for _ in range(3):
            joint_velocity = np.clip(joint_velocity + step*J.T@(v-J@joint_velocity), low, high)
        return float(np.clip(1.-np.linalg.norm(v-J@joint_velocity)/request, 0., 1.))

    def _prepare_tools(self, targets, actual, dt, enabled, moving, torso_active, rotation):
        r, c, h = self.robot, self.cfg, self.history
        velocities = []
        position_costs, orientation_costs, fractions = [], [], []
        for side, (target, measured, frame_task, task) in enumerate(zip(targets, actual, r.tasks, self.tracking_tasks)):
            dp = target.position-measured.position
            da = (Rotation.from_quat(target.quaternion)*Rotation.from_quat(measured.quaternion).inv()).as_rotvec()
            stationary = (not moving[side] and not self.positional_reach[side]
                          and (moving.any() or self.positional_reach.any()))
            pos_cost = c['stationary_eef_cost'] if stationary or self.wrist_only else 1.
            ori_cost = c['eef_orientation_cost_ratio']*(c['stationary_eef_cost'] if stationary else 1.)
            lag_gain = -np.expm1(-dt/c['eef_response_s'])/dt if enabled[side] else 1./dt
            linear, angular = h.raw_linear[side], h.raw_angular[side]
            # Respond to a stop/reversal immediately; do not feed a filtered
            # velocity that still points along yesterday's target segment.
            linear_ff = .45*linear+.55*h.linear[side] if np.dot(linear, h.linear[side]) > 0. else linear
            angular_ff = .45*angular+.55*h.angular[side] if np.dot(angular, h.angular[side]) > 0. else angular
            linear_command = _bounded(c['eef_linear_feedforward']*linear_ff + _bounded(lag_gain*dp,
                            c['eef_position_correction_m_s']), c['eef_max_linear_m_s'])
            angular_command = _bounded(c['eef_angular_feedforward']*angular_ff + _bounded(lag_gain*da,
                            c['eef_orientation_correction_rad_s']), c['eef_max_angular_rad_s'])
            velocity = np.r_[linear_command, angular_command]
            task.linearize(r.configuration)
            fraction = 1.
            if enabled[side] and self.positional_reach[side] and not self.wrist_only:
                urgency = np.clip((np.linalg.norm(dp)-c['eef_priority_start_m'])/
                                  (c['eef_priority_full_m']-c['eef_priority_start_m']), 0., 1.)
                if urgency > 0.:
                    capacity = self._preview_capacity(task, velocity, side, torso_active)
                    contention = np.clip((.94-capacity)/.34, 0., 1.)
                    fraction = 1.-(1.-c['eef_orientation_min_fraction'])*urgency*contention
                    pos_cost *= 1.+c['eef_position_priority_boost']*urgency*contention
            if not enabled[side] and (enabled.any() or self.settle_armed):
                self.constraints.append(frame_task)
            velocities.append(velocity)
            position_costs.append(pos_cost)
            orientation_costs.append(ori_cost)
            fractions.append(fraction)
        if rotation:
            # The shared motion receives the same priority on both hands.
            fractions[:] = [min(fractions)]*2
        self.wrist_weights += -np.expm1(-dt/c['tracking_velocity_tau_s'])*(fractions-self.wrist_weights)
        for side, task in enumerate(self.tracking_tasks):
            v = velocities[side]
            # Feed the most recent wrist target back in as soon as position
            # capacity recovers. No virtual pose is stored or queued.
            v[3:] *= .60+.40*self.wrist_weights[side]
            task.prepare(v, dt, position_costs[side], orientation_costs[side]*self.wrist_weights[side])

    def prepare(self, targets, dt, hand_enabled, *, sample_dt=None):
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError('IK dt must be finite and positive')
        r, c = self.robot, self.cfg
        sample_dt = dt if sample_dt is None else sample_dt
        if not np.isfinite(sample_dt) or sample_dt <= 0.:
            raise ValueError('sample dt must be finite and positive')
        continuous = sample_dt <= c['tracking_max_sample_gap_s']
        actual_poses = r.poses()
        actual = np.stack([pose.position for pose in actual_poses])
        previous = self.previous_targets or actual_poses
        first = self.previous_targets is None
        positions = np.stack([target.position for target in targets])
        previous_positions = np.stack([old.position for old in previous])
        deltas = positions-previous_positions if continuous else np.zeros((2, 3))
        enabled = np.asarray(hand_enabled, dtype=bool)
        chassis = r.configuration.get_transform_frame_to_world('chassis_base', 'body')
        base_xy = chassis.translation()[:2]
        heading = chassis.rotation().as_matrix()[:, 0]
        self.history.update(targets, actual, enabled, sample_dt)
        orbit = self.orbit.update(self.history, base_xy, float(np.arctan2(heading[1], heading[0])), sample_dt)
        if first or not continuous:
            self.analyzer.reset(previous if continuous else targets)
        signal = self.analyzer.update(targets, sample_dt, hand_enabled, verified_orbit=orbit)
        self.previous_targets = tuple(targets)
        moving = np.asarray(signal.moving, dtype=bool)

        rising = enabled & ~self.hand_enabled
        self.hand_origin[rising] = (previous_positions if first else positions)[rising]
        self.hand_enabled[:] = enabled
        stroke = positions - self.hand_origin
        hand_xy_travel = np.linalg.norm(stroke[:, :2], axis=1)
        position_changed = enabled & (np.linalg.norm(deltas, axis=1) > 1e-7)
        orientation_changed = enabled & (np.array([
            (Rotation.from_quat(target.quaternion)*Rotation.from_quat(old.quaternion).inv()).magnitude()
            for target, old in zip(targets, previous)]) > 1e-7)
        changed = position_changed | orientation_changed
        # Keep a positional request while the arm catches a stopped target.
        # Wrist-only input must not activate or inherit shape hold or body assist.
        self.positional_reach[changed] = position_changed[changed]
        self.positional_reach &= enabled
        if position_changed.any():
            self.wrist_only = False
        elif orientation_changed.any():
            self.wrist_only = True
        elif not enabled.any():
            self.wrist_only = False
        if self.wrist_only:
            self.positional_reach[:] = False

        common = signal.common_velocity.copy()
        speed_floor = c['signal_motion_speed_m_s']
        distance_floor = c['base_translation_min_m']
        common_planar_distance = np.linalg.norm(signal.common_displacement[:2])
        planar_speed = np.linalg.norm(common[:2])
        # The filtered episode excludes old, reversed motion; the clutch
        # anchor also prevents asymmetric small out-and-back arcs adding up.
        shared_xy = enabled.all() and np.min(hand_xy_travel) >= distance_floor
        planar_intent = bool(shared_xy and common_planar_distance >= distance_floor
                             and planar_speed >= max(speed_floor, c['vertical_exit_xy_ratio']*abs(common[2])))
        rotation = orbit is not None
        mixed_orbit = rotation and orbit.mixed
        hand_velocity = deltas/sample_dt
        hand_velocity[~enabled | (rising & (not first))] = 0.
        translating = np.linalg.norm(hand_velocity, axis=1) >= speed_floor
        fast_input = np.zeros(3)
        fast_source = None
        if continuous:
            if translating.all() and (not rotation or mixed_orbit):
                fast_input, fast_source = signal.raw_common_velocity, 'both'
            elif translating.any() and not rotation:
                side = int(np.flatnonzero(translating)[0])
                fast_input, fast_source = hand_velocity[side], side
        fast_planar = np.linalg.norm(fast_input[:2])
        if fast_planar < max(speed_floor, c['vertical_exit_xy_ratio']*abs(fast_input[2])):
            fast_source = None
        speed_assist = self.fast.update(fast_input, fast_source, sample_dt)
        predictive = self.predictor.update(self.history, base_xy, orbit, sample_dt)
        fast_active = speed_assist or predictive
        fast_velocity = self.fast.velocity if speed_assist else self.predictor.share*self.predictor.velocity
        vertical_velocity = self._vertical_velocity(positions, common, enabled,
                                                    rotation or planar_intent or fast_active)

        reach_enabled = self.positional_reach.copy()
        if vertical_velocity is not None or rotation:
            reach_enabled[:] = False
        reach_enabled &= np.linalg.norm(stroke, axis=1) >= c['reach_stall_min_travel_m']
        planar_reach = (reach_enabled & (hand_xy_travel >= c['reach_stall_min_travel_m']) &
                        (hand_xy_travel >= c['vertical_exit_xy_ratio']*np.abs(stroke[:, 2])))
        self.held &= reach_enabled
        self.rescued &= self.held
        gap = previous_positions - actual
        stalled = self.stall.evaluate(actual, previous_positions, stroke, hand_velocity,
                                      reach_enabled & ~self.held & (not fast_active), sample_dt)
        probe_sides = np.flatnonzero(reach_enabled & ~self.rescued &
                                     (np.linalg.norm(stroke, axis=1) >= distance_floor))
        ratios = self.reach.evaluate(targets, sides=probe_sides, dt=dt, include_rotation=False)
        for side in range(2):
            reversing = False
            if self.held[side]:
                direction = self.hold_direction[side]
                retreat = targets[side].position-self.hold_target[side].position
                reversing = (np.dot(deltas[side], direction) <= -speed_floor*dt and
                             np.dot(positions[side]-actual[side], direction) <= c['base_rescue_lag_m'])
                if reversing or np.dot(retreat, direction) <= -self.hold_release_distance[side]:
                    self.held[side] = self.rescued[side] = False
                    self.hold_target[side] = None
                    stalled[side] = False
            near = (reach_enabled[side] and not self.held[side] and not reversing
                    and self.reach.reliable[side]
                    and ratios[side] >= c['arm_assist_start']
                    and self.reach.current_ratios[side] >= c['arm_actual_activation_fraction']
                    and ratios[side] >= self.previous_ratios[side]-1e-4)
            self.assist_elapsed[side] = self.assist_elapsed[side]+dt if near else 0.
            if not (stalled[side] or self.assist_elapsed[side]+1e-9 >= c['arm_assist_confirm_s']):
                continue
            self.held[side] = True
            ids = r.qids[7*side:7*(side+1)]
            self.shape_q[ids] = r.configuration.q[ids]
            torso_rotation = r.configuration.data.xmat[self.body_velocity.body].reshape(3, 3)
            direction = gap[side] if stalled[side] else torso_rotation@self.reach.directions[side, :3]
            self.hold_direction[side] = direction/max(np.linalg.norm(direction), 1e-12)
            self.hold_target[side] = targets[side]
            self.hold_base_xy[side] = base_xy
            self.hold_tool_xy[side] = actual[side, :2]
            self.hold_release_distance[side] = max(c['reach_release_travel_m'],
                (ratios[side]-c['arm_assist_release'])*self.reach.boundaries[side] if not stalled[side] else 0.)
        self.previous_ratios[:] = ratios
        self.shape.set_target(self.shape_q)
        reach_active = bool(self.held.any())
        rescue = self._reach_rescue(ratios, gap, hand_velocity, dt, planar_reach)
        large_common = planar_intent and (
            common_planar_distance >= c['common_distance_threshold_m'] or
            (common_planar_distance >= c['jerk_min_distance_m'] and
             signal.common_jerk >= c['common_jerk_threshold_m_s3']))
        aligned = bool(planar_intent and signal.aligned)
        single_rescue = (self.rescued & ~translating[::-1] & ~self.positional_reach[::-1])
        base_active = rotation or fast_active or aligned or large_common or rescue
        torso_active = base_active or reach_active
        mode = ('common-rotation' if rotation else 'fast-translation' if fast_active
                else 'common-translation' if aligned
                else 'mixed-base' if large_common else 'reach-base' if base_active
                else 'torso' if torso_active else 'arms')
        if vertical_velocity is not None:
            base_active, torso_active = False, True
            mode = 'common-vertical'
            self.settle_armed = False
        elif base_active:
            self.settle_armed = True
        elif not self.wrist_only and not moving.any() and self.settle_armed:
            # The waist can recover while the chassis is constrained to brake.
            torso_active = True
            mode = 'settle'

        self.was_torso_only = torso_active and not base_active
        ramp = r.chassis_ramp
        self.constraints = []
        if not torso_active:
            self.constraints.append(self.freeze_torso)
        # Allocation can remove a request immediately, but the resulting base
        # velocity must roll down within the same hard envelope used to start.
        if not base_active:
            stop = ramp.stop_all.prepare(dt)
        elif rotation and not mixed_orbit:
            stop = ramp.stop_xy.prepare(dt)
        elif not rotation:
            stop = ramp.stop_yaw.prepare(dt)
        else:
            stop = None
        self.braking_constraints = (stop,) if stop is not None else ()
        self.constraints.extend(self.braking_constraints)

        self._prepare_tools(targets, actual_poses, dt, enabled, moving, torso_active, rotation)

        current_cost = np.zeros(r.model.nv)
        current_cost[r.dids] = c['arm_current_cost']
        current_cost[r.torso_dids[:3]] = c['torso_current_cost'] if torso_active else 0.
        self.current.set_cost(current_cost)
        self.current.set_target(r.configuration.q)
        shape_cost = np.zeros(r.model.nv)
        for side in range(2):
            if self.held[side]:
                shape_cost[r.dids[7*side:7*(side+1)]] = c['arm_shape_hold_cost']
        self.shape.set_cost(shape_cost)
        # Preserve some wrist/arm room before a sustained pose change reaches
        # a native stop. This is a soft preference inside the same MINK solve.
        travel = hand_xy_travel >= c['predict_min_travel_m']
        room_active = np.repeat(travel & enabled & ~self.held & self.positional_reach, 7)
        q = r.configuration.q[r.qids]
        q_lo, q_hi = self.preview_ranges[:14].T
        margin = c['arm_soft_room_rad']
        toward_mid = (np.clip(1.-(q-q_lo)/margin, 0., 1.) -
                      np.clip(1.-(q_hi-q)/margin, 0., 1.))
        self.arm_room.prepare(c['arm_soft_room_speed_rad_s']*toward_mid, dt,
                              c['arm_soft_room_cost']*np.abs(toward_mid)*room_active)

        # Shared translation belongs to the body; excess/differential motion
        # remains in the two hand tasks. In mixed-small mode it stays in arms.
        desired_common = common if not rotation and (aligned or large_common) else np.zeros(3)
        if mixed_orbit:
            desired_common = np.r_[orbit.translation_velocity, common[2]]
        if vertical_velocity is not None:
            self.body_velocity.prepare(vertical_velocity, dt, [c['vertical_torso_center_cost']]*2 +
                                       [c['body_velocity_cost']])
        else:
            self.body_velocity.prepare(desired_common, dt,
                                       c['body_velocity_cost'] if np.any(desired_common) else 0.)
        upright_active = vertical_velocity is not None
        if upright_active:
            chest = r.configuration.data.xmat[self.body_velocity.body].reshape(3, 3)
            yaw = np.arctan2(chest[1, 0], chest[0, 0])
            self.upright.set_target(mink.SE3.from_rotation_and_translation(
                mink.SO3.from_z_radians(yaw), r.configuration.data.xpos[self.body_velocity.body]))
        base_desired = np.r_[desired_common[:2], 0.]
        base_cost = np.full(3, c['base_velocity_cost'])
        waist_desired = np.zeros(3)
        if rotation:
            base_cost[2] = c['base_yaw_velocity_cost']*c['rotation_priority_ratio']
            to_body = ramp.sdk_jacobian(r.configuration)[:2, r.base_dids[:2]]
            yaw_rate = ramp.approach_velocity(dt, np.r_[0., 0., orbit.yaw_velocity])[2]
            remaining = np.sqrt(max(0., 1.-(abs(yaw_rate)/c['orbit_max_rate_rad_s'])**2))
            if mixed_orbit:
                shared_xy = desired_common[:2]
                if fast_active:
                    shared_xy = c['fast_base_share']*fast_velocity[:2]
                    waist_desired = c['fast_torso_share']*fast_velocity
                reference = _bounded(to_body@shared_xy, c['base_assist_speed_m_s']*remaining)
                planned = ramp.approach_velocity(dt, np.r_[reference, orbit.yaw_velocity])
                base_desired[:2] = to_body.T@planned[:2]
            base_desired[2] = yaw_rate
        elif fast_active:
            self._plan_base_translation(c['fast_base_share']*fast_velocity[:2], dt)
            waist_desired = c['fast_torso_share']*fast_velocity
        elif single_rescue.any() and not (aligned or large_common):
            side = int(np.flatnonzero(single_rescue)[0])
            move = positions[side, :2]-self.hold_tool_xy[side]
            error = self.hold_base_xy[side]+move-base_xy
            rise = ramp.provenance['rise_time_s']
            correction = error/(4.*rise)
            limit = min(ramp.acceleration[:2])*rise
            correction *= min(1., limit/max(np.linalg.norm(correction), 1e-9))
            self._plan_base_translation(hand_velocity[side, :2]+correction, dt)
        elif rescue and not (aligned or large_common):
            # Conflicting reaches may have no common translation. Use the
            # mean remaining planar error of the stalled reaches; equal and
            # opposite demands cancel instead of driving the base sideways.
            correction = np.mean(gap[self.rescued, :2], axis=0)
            self._plan_base_translation(correction / (2.5*ramp.provenance['rise_time_s']), dt)
        elif reach_active and not (aligned or large_common):
            base_cost[:] = c['body_rescue_cost']
        self.waist_velocity.prepare(waist_desired, dt, c['body_velocity_cost'] if fast_active else 0.)
        self.base_velocity.prepare(base_desired, dt, base_cost)

        default_cost = np.zeros(r.model.nv)
        if base_active or mode == 'settle':
            # A planar chassis cannot replace a deliberate vertical request.
            vertical = max(0., 1.-abs(desired_common[2])/.015)
            default_cost[r.torso_dids[:3]] = c['torso_default_cost']*vertical
        self.default.set_cost(default_cost)
        self.default.gain = -np.expm1(-dt/c['torso_default_relaxation_s'])
        smooth_ids = self.smoothing.ids
        smooth_target = self.previous_velocity[smooth_ids]*np.exp(-dt/c['velocity_decay_s'])
        self.smoothing.prepare(smooth_target, dt, c['body_acceleration_cost']/(30.*dt))
        self.diagnostics[:] = [self.MODE[mode], *common, signal.common_yaw_velocity,
            signal.common_distance, signal.common_jerk, *ratios, *self.reach.current_ratios,
            *self.held.astype(float),
            float(base_active), float(torso_active), float(rotation), float(rescue),
            *self.reach.reliable.astype(float), *self.reach.boundaries,
            float(fast_active), np.linalg.norm(fast_velocity[:2]), *stalled.astype(float),
            float(predictive), self.predictor.pressure, float(mixed_orbit),
            orbit.yaw_velocity if rotation else 0., *self.wrist_weights]
        tasks = [self.current, self.shape, self.arm_room, self.default, self.base_velocity,
                 self.body_velocity, self.smoothing]
        if fast_active:
            tasks.append(self.waist_velocity)
        self.home_active = enabled.any() or mode == 'settle'
        self.home_torso_active = torso_active
        self.home_body_tasks = [self.arm_room, self.body_velocity, self.waist_velocity]
        if upright_active:
            self.home_body_tasks.append(self.upright)
        return tasks + [self.upright] if upright_active else tasks
