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

from .arm_continuity import ARM_HOLD_POSITION_M, ARM_HOLD_MIN_QUAT_DOT
from .coordinated_signals import CommonMotionAnalyzer, DEFAULT_SIGNAL_CONFIG, SustainedTranslation
from .coordinated_reach import DirectionalReachProbe, DEFAULT_REACH_CONFIG, MeasuredReachStall
from .coordinated_tracking import ChassisOrbit, DEFAULT_TRACKING_CONFIG, MotionHistory, PredictiveAssist
from .coordinated_height import HeightOnlyTorso, DEFAULT_HEIGHT_CONFIG
from .coordinated_input import DEFAULT_INPUT_CONFIG
from .coordinated_facing import FacingAssist, DEFAULT_FACING_CONFIG


DEFAULT_MOTION_CONFIG = {
    'arm_assist_start': .90,
    'arm_actual_activation_fraction': .88,
    'arm_assist_release': .84,
    'arm_assist_confirm_s': .10,
    'base_rescue_lag_m': .008,
    'common_distance_threshold_m': .12,
    'common_jerk_threshold_m_s3': 1.5,
    'jerk_min_distance_m': .012,
    'base_translation_min_m': .04,
    'shared_translation_min_m': .025,
    'shared_base_share': 1.,
    'shared_fast_base_share': .85,
    'fast_speed_enter_m_s': .18,
    'fast_speed_exit_m_s': .10,
    'fast_confirm_s': .10,
    'fast_window_s': .28,
    'fast_min_travel_m': .035,
    'fast_straightness': .80,
    'fast_base_share': .55,
    'base_assist_speed_m_s': .14,
    'reach_stall_min_travel_m': .028,
    'reach_stall_gap_m': .016,
    'reach_tracking_allowance_s': .16,
    'reach_stall_speed_m_s': .022,
    'reach_stall_confirm_s': .20,
    'reach_release_travel_m': .012,
    'vertical_enter_xy_ratio': .68,
    'vertical_exit_xy_ratio': .95,
    'planar_intent_xy_ratio': .55,
    'vertical_torso_share': .7,
    'shared_vertical_torso_share': .90,
    'shared_vertical_response_s': .25,
    'vertical_response_s': .35,
    'vertical_direction_window_s': .16,
    'arm_current_cost': .015,
    'arm_shape_hold_cost': 3.,
    'body_velocity_cost': 2.,
    'base_velocity_cost': 2.,
    'base_yaw_velocity_cost': 4.,
    'body_rescue_cost': .04,
    'torso_current_cost': .2,
    'torso_default_q': [.26, -.52, .26],
    'home_posture_relaxation_s': 1.25,
    'home_posture_max_correction_rad_s': .25,
    'body_acceleration_cost': .08,
    'velocity_decay_s': .3,
    'rotation_priority_ratio': 8.,
    'stationary_eef_cost': 30.,
    'eef_response_s': .07,
    'wrist_arc_radius_m': .05,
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
        'orbit_detected', 'orbit_episode_angle_deg',
        'facing_assist', 'facing_source', 'left_position_bearing_deg',
        'right_position_bearing_deg', 'left_tool_forward_deg',
        'right_tool_forward_deg', 'facing_conflict', 'facing_position_catchup',
    ]
    MODE = {'arms': 0, 'torso': 1, 'reach-base': 2,
            'common-translation': 3, 'common-rotation': 4,
            'mixed-base': 5, 'settle': 6, 'common-vertical': 7, 'fast-translation': 8,
            'single-vertical': 9}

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
                    **DEFAULT_TRACKING_CONFIG, **DEFAULT_INPUT_CONFIG, **DEFAULT_HEIGHT_CONFIG,
                    **DEFAULT_FACING_CONFIG, **DEFAULT_MOTION_CONFIG, **supplied}
        if r.native_chassis_speed is not None:
            # URDF mode ignores guarded software speed caps. The current
            # simulator wheel servos, not a free-joint guess, bound the base.
            native_axes = r.native_chassis_speed.axis_limits
            self.cfg["base_assist_speed_m_s"] = float(min(native_axes[:2]))
            self.cfg["orbit_max_rate_rad_s"] = float(native_axes[2])
        self._validate()
        self.analyzer = CommonMotionAnalyzer(self.cfg)
        self.reach = DirectionalReachProbe(r, self.cfg)
        self.fast = SustainedTranslation(self.cfg)
        self.history = MotionHistory(self.cfg)
        self.orbit = ChassisOrbit(self.cfg)
        self.facing = FacingAssist(self.cfg)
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
        self.base_velocity = VelocityTask(r.model, r.base_dids)
        self.handoff_base_xy = VelocityTask(r.model, r.base_dids[:2])
        self.handoff_base_yaw = VelocityTask(r.model, r.base_dids[2:])
        self.arm_temporal = VelocityTask(r.model, r.dids)
        self.arm_room = VelocityTask(r.model, r.dids)
        self.smoothing = VelocityTask(r.model, np.r_[r.base_dids, r.torso_dids[:3]])
        self.body_velocity = BodyTranslationTask(r)
        self.height_only = HeightOnlyTorso(r, self.cfg)
        self.freeze_torso = mink.DofFreezingTask(r.model, dof_indices=r.torso_dids[:3].tolist())
        self.stop_torso = VelocityTask(r.model, r.torso_dids[:3])
        self.provenance = {
            'profile': 'coordinated', 'revision': 'body-priority-native-speed-v5',
            'head_task': False, 'head_tracking_input': False,
            'mode_codes': self.MODE.copy(),
            'config_source': str(source), 'config_sha256': hashlib.sha256(content).hexdigest(),
            'config': self.cfg, 'upstream_dependency': None,
            'torso_yaw': 'FK retains measured yaw; SDK command holds startup angle, including balance braking',
            'reach_semantics': 'position-displacement ray at reference wrist orientation; native-position-only multi-step Mink IK',
            'allocation': 'body-priority shared translation and height; verified common orbit, predicted tracking lag, sustained planar speed, directional reach or measured position stall',
            'shared_motion': 'ordinary common XY follows ramp at shared_base_share; dual fast/predictive XY and height use dedicated shares; differential motion stays in arms',
            'base_yaw': 'verified full-scale body orbit first; shared persistent front-workspace departure assists heading with bounded XY, preserving world EEF goals',
            'front_workspace': 'physical tool forward is site -Y; shared history and 60/75-degree working cone; both grips required; no static-pose or single-wrist trigger',
            'joint_temporal_smoothing': 'native whole-body uses a soft previous-velocity objective; guarded mode retains hard A/J continuity',
            'tracking': 'world tool velocity feedforward and bounded pose feedback; native joint preview reduces wrist priority under positional contention',
            'base_intent': 'coherent net planar travel for speed, displacement or reach assist; no new motion during settling',
            'vertical_motion': 'height-only torso folding; preserve chest horizontal position and orientation relative to chassis; no waist XY or yaw allocation',
            'base_rate_limit': r.chassis_ramp.provenance,
            'native_base_speed': (r.native_chassis_speed.provenance
                                  if r.native_chassis_speed is not None else None),
            'inactive_hand': 'cached world EEF target retained; normal IK equality; physical balance braking can take precedence',
            'arm_shape_hold': 'strong soft posture after verified reach or measured stall; release on world target retreat',
            'single_hand_base_assist': 'follow horizontal tool displacement since verified handoff, with feedforward and model-scale position correction',
            'home_posture': {**home_reference, 'priority': 'secondary in the EEF and body task null space'},
        }
        self.set_reference(r.configuration.q)

    def _validate(self):
        for key in (*DEFAULT_MOTION_CONFIG, *DEFAULT_TRACKING_CONFIG, *DEFAULT_INPUT_CONFIG, *DEFAULT_HEIGHT_CONFIG, *DEFAULT_FACING_CONFIG):
            value = self.cfg[key]
            if isinstance(value, (int, float)):
                if not np.isfinite(value) or value <= 0:
                    raise ValueError(f'{key} must be finite and positive')
        c = self.cfg
        if not (c['predict_lag_m'] < c['predict_full_lag_m']
                and c['eef_priority_start_m'] < c['eef_priority_full_m']
                and 0 < c['orbit_min_angle_deg'] < c['orbit_engage_angle_deg'] < 180
                and c['orbit_confirm_s'] <= c['orbit_window_s'] <= c['orbit_evidence_window_s'] <= c['orbit_episode_memory_s']
                and max(c[k] for k in ('orbit_min_midpoint_support', 'orbit_max_shift_ratio',
                                       'orbit_min_direction_consistency', 'orbit_max_episode_span_change', 'eef_orientation_min_fraction',
                                       'eef_linear_feedforward', 'eef_angular_feedforward')) <= 1):
            raise ValueError('invalid tracking thresholds or fractions')
        if not 0 < c['input_turn_max_span_change'] < 1:
            raise ValueError('input_turn_max_span_change must be in (0, 1)')
        if not 0 < c['arm_assist_release'] < c['arm_assist_start'] <= 1:
            raise ValueError('require release < arm assist <= 1')
        if not c['arm_assist_release'] < c['arm_actual_activation_fraction'] <= c['arm_assist_start']:
            raise ValueError('actual arm activation must lie between release and requested activation')
        if not c['fast_speed_exit_m_s'] < c['fast_speed_enter_m_s'] or c['fast_confirm_s'] > c['fast_window_s']:
            raise ValueError('require ordered speed thresholds and a confirmation inside the speed window')
        if max(c[k] for k in ('fast_base_share', 'fast_straightness',
                               'shared_base_share', 'shared_fast_base_share',
                               'shared_vertical_torso_share')) > 1:
            raise ValueError('motion shares and straightness must not exceed one')
        if c['shared_translation_min_m'] > c['base_translation_min_m']:
            raise ValueError('shared translation gate must not exceed the single-hand gate')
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

    def create_input_mapper(self, mapper):
        """Keep body rotation at full scale; scale only residual hand travel."""
        from .coordinated_input import CoordinatedInputMapper
        return CoordinatedInputMapper(mapper, base_xy=lambda: self.robot.configuration.get_transform_frame_to_world(
            'chassis_base', 'body').translation()[:2], config=self.cfg)

    def set_reference(self, q):
        self.height_only.reset(q)
        self.reference_q = np.array(q, copy=True)
        self.reach.reset(q)
        self.analyzer.reset()
        self.shape_q = np.array(q, copy=True)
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
        self.hand_quaternion_origin = np.tile([0., 0., 0., 1.], (2, 1))
        self.vertical_origin = None
        self.previous_velocity[:] = 0.
        self.held[:] = False
        self.hold_target[:] = [None, None]
        self.assist_elapsed = np.zeros(2)
        self.rescued = np.zeros(2, dtype=bool)
        self.previous_ratios[:] = 0.
        self.positional_reach[:] = False
        self.wrist_only = False
        self.fast.reset()
        self.history.reset()
        self.orbit.reset()
        self.facing.reset()
        self.facing_follow = False
        self.facing_follow_targets = None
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
        self.facing.reset()
        self.facing_follow = False
        self.facing_follow_targets = None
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

    def refine_continuous(self, velocity, dt, limits, equality_jacobians):
        # Torso height is retained. Choose the least arm travel in the EEF
        # null space, while preserving shape hold during a reach handoff.
        held = ~self.hand_enabled | self.held | self.robot.held_arms
        return self.robot.arm_motion_preference.refine(
            velocity, dt, limits, equality_jacobians, targets=self.previous_targets, held=held)

    def _reach_rescue(self, planar_reach):
        """A verified arm handoff goes directly to the planar chassis."""
        self.rescued[:] = self.held & planar_reach
        return bool(self.rescued.any())

    def _plan_base_translation(self, velocity, dt):
        """Constrain the planned stroke; balance may relinquish it to brake."""
        ramp = self.robot.chassis_ramp
        to_body = ramp.sdk_jacobian(self.robot.configuration)[:2, self.robot.base_dids[:2]]
        length = np.linalg.norm(velocity)
        reference = np.r_[to_body@velocity * min(1., self.cfg['base_assist_speed_m_s']/max(length, 1e-9)), 0.]
        actual = to_body.T@self._base_plan(dt, reference, stopped_axes=(2,))[:2]
        self.handoff_base_xy.prepare(actual, dt, 0.)
        self.constraints.append(self.handoff_base_xy)

    def _base_plan(self, dt, reference, *, stopped_axes=()):
        r = self.robot
        if r.native_chassis_speed is not None:
            return r.native_chassis_speed.plan_velocity(r.configuration, dt, reference,
                                                        stopped_axes=stopped_axes)
        return r.chassis_ramp.approach_velocity(dt, reference)

    def _vertical_velocity(self, positions, actual, common, enabled, rotating, stroke_since_grip):
        """Prefer a stable chest height task during a downward stroke or rise."""
        c = self.cfg
        if not enabled.any() or self.wrist_only or rotating:
            self.vertical_origin = None
            return None
        torso = self.robot.configuration.data.xpos[self.body_velocity.body]
        rows = self.history.window(c['vertical_direction_window_s'])
        if rows:
            start = rows[0].positions
            stroke = rows[-1].positions-start
            span = rows[-1].time-rows[0].time
            planar = np.linalg.norm(stroke[:, :2], axis=1)
            height = np.abs(stroke[:, 2])
            eligible = np.all([row.enabled for row in rows], axis=0)
            dominant = (eligible & (height >= c['signal_motion_speed_m_s']*span) &
                        (planar <= c['vertical_enter_xy_ratio']*height))
            leaving = (eligible & (planar > .012) & (planar > c['vertical_exit_xy_ratio']*height))
        else:
            start, stroke, span = positions, np.zeros((2, 3)), 1.
            dominant = leaving = np.zeros(2, dtype=bool)

        shared = dominant.all() and stroke[0, 2]*stroke[1, 2] > 0.
        if self.vertical_origin is not None:
            sides = self.vertical_origin[0]
            if not enabled[sides].all() or leaving[sides].any() or (len(sides) == 1 and shared):
                self.vertical_origin = None
        if self.vertical_origin is None:
            if shared:
                sides = np.arange(2)
                anchor_z = start[:, 2].copy()
            else:
                # A small one-hand stroke still belongs to the arm. A fast,
                # sustained downward stroke or arm reach handoff can fold the
                # waist; the idle hand retains its world-frame task.
                other_still = ~enabled[::-1] | (np.linalg.norm(stroke[::-1], axis=1) < .006)
                fast_down = (dominant & (stroke[:, 2] <= -c['fast_speed_enter_m_s']*span) &
                             (stroke_since_grip[:, 2] <= -c['fast_min_travel_m']))
                d = self.hold_direction
                reach_down = (self.held & (d[:, 2] < 0.) &
                              (np.linalg.norm(d[:, :2], axis=1) <= -c['vertical_enter_xy_ratio']*d[:, 2]) &
                              (positions[:, 2] < actual[:, 2]))
                sides = np.flatnonzero(enabled & other_still & (fast_down | reach_down))
                if len(sides) != 1:
                    return None
                anchor_z = np.maximum(start[sides, 2], actual[sides, 2])
            self.vertical_origin = (sides, anchor_z, torso.copy())

        sides, anchor_z, torso_start = self.vertical_origin
        changes = positions[sides, 2]-anchor_z
        if len(sides) == 2:
            travel = (np.sign(changes[0])*np.min(np.abs(changes))
                      if changes[0]*changes[1] > 0. else 0.)
            rate = common[2]
        else:
            travel = min(0., changes[0])
            rate = self.history.linear[sides[0], 2]
            if travel == 0.:
                rate = min(0., rate)
        share = c['shared_vertical_torso_share'] if len(sides) == 2 else c['vertical_torso_share']
        response = c['shared_vertical_response_s'] if len(sides) == 2 else c['vertical_response_s']
        desired = torso_start.copy()
        desired[2] += share*travel
        velocity = (desired - torso)/response
        velocity[2] += share*rate
        if len(sides) == 2 and shared and stroke[0, 2]*velocity[2] < 0.:
            # A rate-limited waist may still be chasing the preceding height.
            # Once both hands confirm the reverse direction, stop requesting
            # motion against that direction. Joint continuity owns braking;
            # a stationary input can still finish its final height target.
            velocity[2] = 0.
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

    def _prepare_tools(self, targets, actual, dt, enabled, moving, torso_active, rotation, *, continuous=False):
        r, c, h = self.robot, self.cfg, self.history
        velocities = []
        position_costs, orientation_costs, fractions = [], [], []
        for side, (target, measured, frame_task, task) in enumerate(zip(targets, actual, r.tasks, self.tracking_tasks)):
            dp = target.position-measured.position
            da = (Rotation.from_quat(target.quaternion)*Rotation.from_quat(measured.quaternion).inv()).as_rotvec()
            stationary = (not moving[side] and not self.positional_reach[side]
                          and (moving.any() or self.positional_reach.any()))
            stationary = stationary or (continuous and not enabled[side])
            pos_cost = c['stationary_eef_cost'] if stationary or self.wrist_only else 1.
            ori_cost = c['eef_orientation_cost_ratio']*(c['stationary_eef_cost'] if stationary else 1.)
            lag_gain = (-np.expm1(-dt/c['eef_response_s'])/dt
                        if enabled[side] or continuous else 1./dt)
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
            if not continuous and not enabled[side] and (enabled.any() or self.settle_armed):
                self.constraints.append(frame_task)
            # With command acceleration/jerk bounds an exact measured pose
            # correction can be infeasible. Preserve the released world goal
            # as a strong objective without throwing out the other hand's QP.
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

    def prepare(self, targets, dt, hand_enabled, *, sample_dt=None, measured_poses=None, measured_q=None):
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError('IK dt must be finite and positive')
        r, c = self.robot, self.cfg
        sample_dt = dt if sample_dt is None else sample_dt
        if not np.isfinite(sample_dt) or sample_dt <= 0.:
            raise ValueError('sample dt must be finite and positive')
        continuous = sample_dt <= c['tracking_max_sample_gap_s']
        planned_poses = r.poses()
        use_continuity = measured_poses is not None
        actual_poses = measured_poses if use_continuity else planned_poses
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
        base_yaw = float(np.arctan2(heading[1], heading[0]))
        self.history.update(targets, actual, enabled, sample_dt)
        orbit = self.orbit.update(self.history, base_xy, base_yaw, sample_dt)
        if first or not continuous:
            self.analyzer.reset(previous if continuous else targets)
        signal = self.analyzer.update(targets, sample_dt, hand_enabled, verified_orbit=orbit)
        self.previous_targets = tuple(targets)
        moving = np.asarray(signal.moving, dtype=bool)

        rising = enabled & ~self.hand_enabled
        self.hand_origin[rising] = (previous_positions if first else positions)[rising]
        self.hand_quaternion_origin[rising] = np.stack([p.quaternion for p in (previous if first else targets)])[rising]
        self.hand_enabled[:] = enabled
        stroke = positions - self.hand_origin
        hand_xy_travel = np.linalg.norm(stroke[:, :2], axis=1)
        travel_delta = np.linalg.norm(deltas, axis=1)
        angle_delta = np.array([
            (Rotation.from_quat(target.quaternion)*Rotation.from_quat(old.quaternion).inv()).magnitude()
            for target, old in zip(targets, previous)])
        position_changed = enabled & (travel_delta > 1e-7)
        orientation_changed = enabled & (angle_delta > 1e-7)
        if use_continuity:
            # A roll about an offset forearm hinge can move the TCP a few mm.
            # Its small arc should retain wrist priority rather than arm reach
            # priority. Keep the original SE3 target in the tracking tasks.
            local_arc = orientation_changed & (travel_delta <= c['wrist_arc_radius_m'] * angle_delta)
            position_changed &= ~local_arc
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

        # A verified body orbit owns its complete accumulated angle. Workspace
        # assistance must never inherit or later resurrect an older yaw goal.
        true_rotation = orbit is not None and orbit.engaged
        was_facing = self.facing.active
        if true_rotation or not continuous:
            self.facing.reset()
        facing = self.facing.update(targets, base_xy, base_yaw,
            enabled if continuous and not true_rotation else np.zeros(2, dtype=bool),
            sample_dt, position_intent=self.positional_reach)
        if facing.active:
            self.facing_follow = True
            self.facing_follow_targets = tuple(
                (target.position.copy(), target.quaternion.copy()) for target in targets)
        facing_error = np.zeros(2)
        if self.facing_follow:
            cached = self.facing_follow_targets
            new_request = any(
                np.linalg.norm(target.position-position) > ARM_HOLD_POSITION_M
                or abs(target.quaternion @ quaternion) < ARM_HOLD_MIN_QUAT_DOT
                for target, (position, quaternion) in zip(targets, cached))
            remaining_error = np.stack([position for position, _ in cached])-actual
            if not facing.active and (
                    not enabled.all() or not continuous or true_rotation or new_request
                    or np.max(np.linalg.norm(remaining_error[:, :2], axis=1))
                       <= c['facing_finish_translation_m']):
                self.facing_follow = False
                self.facing_follow_targets = None
            else:
                facing_error = np.mean(remaining_error[:, :2], axis=0)
        facing_catchup = self.facing_follow and not facing.active
        if facing.active:
            # This is body-facing assistance, not an observed input orbit.
            # Keep it out of the input signal and predictive residual fits.
            if not was_facing:
                self.orbit.reset(after=self.history.time)
            orbit = None

        common = signal.common_velocity.copy()
        speed_floor = c['signal_motion_speed_m_s']
        # A small elbow/wrist arc can translate both TCPs together. Only
        # translation without a meaningful net wrist turn receives the lower
        # shared gate. Keep the grip-relative orientation evidence through the
        # stopping tail; per-frame angular velocity would lose it too early.
        grip_angles = np.array([
            (Rotation.from_quat(target.quaternion)*Rotation.from_quat(origin).inv()).magnitude()
            for target, origin in zip(targets, self.hand_quaternion_origin)])
        shared_translation = enabled.all() and np.max(grip_angles) < np.radians(c['orbit_min_angle_deg'])
        distance_floor = (c['shared_translation_min_m'] if shared_translation
                          else c['base_translation_min_m'])
        common_planar_distance = np.linalg.norm(signal.common_displacement[:2])
        planar_speed = np.linalg.norm(common[:2])
        # The filtered episode excludes old, reversed motion; the clutch
        # anchor also prevents asymmetric small out-and-back arcs adding up.
        shared_xy = (enabled.all() and self.positional_reach.all()
                     and np.min(hand_xy_travel) >= distance_floor)
        planar_intent = bool(shared_xy and common_planar_distance >= distance_floor
                             and planar_speed >= max(speed_floor, c['planar_intent_xy_ratio']*abs(common[2])))
        turning = orbit is not None or facing.active
        rotation = true_rotation or facing.active
        # Facing is not a measured input circle: real common translation
        # remains available while the chassis turns toward the work sector.
        rotation_only = orbit is not None and not orbit.mixed
        planar_intent &= not rotation_only
        hand_velocity = deltas/sample_dt
        hand_velocity[~enabled | (rising & (not first))] = 0.
        translating = np.linalg.norm(hand_velocity, axis=1) >= speed_floor
        fast_input = np.zeros(3)
        fast_source = None
        if continuous:
            if translating.all() and not rotation_only:
                fast_input, fast_source = signal.raw_common_velocity, 'both'
            elif translating.any() and not turning:
                side = int(np.flatnonzero(translating)[0])
                fast_input, fast_source = hand_velocity[side], side
        fast_planar = np.linalg.norm(fast_input[:2])
        if fast_planar < max(speed_floor, c['planar_intent_xy_ratio']*abs(fast_input[2])):
            fast_source = None
        speed_assist = self.fast.update(fast_input, fast_source, sample_dt)
        predictive = self.predictor.update(self.history, base_xy, orbit, sample_dt)
        # A rotation residual can assist in XY only after the same minimum
        # common travel as the ordinary two-hand translation branch.
        speed_assist &= self.fast.source != 'both' or planar_intent
        predictive &= self.predictor.source != (0, 1) or planar_intent
        fast_active = speed_assist or predictive
        fast_velocity = self.fast.velocity if speed_assist else self.predictor.share*self.predictor.velocity
        shared_fast = (self.fast.source == 'both' if speed_assist
                       else self.predictor.source == (0, 1))
        fast_share = c['shared_fast_base_share'] if shared_fast else c['fast_base_share']
        vertical_velocity = self._vertical_velocity(positions, actual, common, enabled, rotation, stroke)
        if vertical_velocity is not None:
            # Planar intent can coexist with a clear descent. Brake the planar
            # chassis and keep one height request until the stroke exits.
            fast_active = predictive = False
            self.facing_follow = False
            self.facing_follow_targets = None
            facing_catchup = False

        reach_enabled = self.positional_reach.copy()
        if vertical_velocity is not None or turning:
            reach_enabled[:] = False
        reach_enabled &= np.linalg.norm(stroke, axis=1) >= c['reach_stall_min_travel_m']
        planar_reach = (reach_enabled & (hand_xy_travel >= c['reach_stall_min_travel_m']) &
                        (hand_xy_travel >= c['planar_intent_xy_ratio']*np.abs(stroke[:, 2])))
        self.held &= reach_enabled
        self.rescued &= self.held
        gap = previous_positions - actual
        stalled = self.stall.evaluate(actual, previous_positions, stroke, hand_velocity,
                                      reach_enabled & ~self.held & (not fast_active), sample_dt)
        probe_sides = np.flatnonzero(reach_enabled & ~self.rescued &
                                     (np.linalg.norm(stroke, axis=1) >= c['base_translation_min_m']))
        reach_state = dict(measured_q=measured_q, measured_poses=measured_poses) if use_continuity else {}
        ratios = self.reach.evaluate(targets, sides=probe_sides, dt=dt, include_rotation=False, **reach_state)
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
        rescue = self._reach_rescue(planar_reach)
        large_common = planar_intent and (
            common_planar_distance >= c['common_distance_threshold_m'] or
            (common_planar_distance >= c['jerk_min_distance_m'] and
             signal.common_jerk >= c['common_jerk_threshold_m_s3']))
        aligned = bool(planar_intent and signal.aligned)
        mixed_orbit = bool(orbit is not None and orbit.engaged and orbit.mixed
                           and (aligned or large_common or fast_active))
        single_rescue = (self.rescued & ~translating[::-1] & ~self.positional_reach[::-1])
        base_active = rotation or fast_active or aligned or large_common or rescue or facing_catchup
        torso_active = vertical_velocity is not None
        mode = ('common-rotation' if rotation else 'fast-translation' if fast_active
                else 'common-translation' if aligned
                else 'mixed-base' if large_common else 'reach-base' if base_active
                else 'torso' if torso_active else 'arms')
        if vertical_velocity is not None:
            base_active, torso_active = False, True
            mode = ('common-vertical' if len(self.vertical_origin[0]) == 2 else 'single-vertical')
            self.settle_armed = False
        elif base_active:
            self.settle_armed = True
        elif not self.wrist_only and not moving.any() and self.settle_armed:
            # Keep the current chest height while the planar chassis brakes.
            mode = 'settle'

        ramp = r.chassis_ramp
        self.constraints = []
        if not torso_active:
            if use_continuity:
                waist_stop = r.arm_continuity.stop_velocity(dt, slice(14, None))
                self.stop_torso.prepare(waist_stop, dt, 0.)
                self.constraints.append(self.stop_torso)
            else:
                self.constraints.append(self.freeze_torso)
        # Allocation can remove a request immediately, but the resulting base
        # velocity must roll down within the same hard envelope used to start.
        if not base_active:
            stop = ramp.stop_all.prepare(dt)
        elif rotation and not mixed_orbit and not facing.active:
            stop = ramp.stop_xy.prepare(dt)
        elif not rotation:
            stop = ramp.stop_yaw.prepare(dt)
        else:
            stop = None
        self.braking_constraints = (stop,) if stop is not None else ()
        self.constraints.extend(self.braking_constraints)

        if use_continuity and not torso_active and not base_active and ramp.stopped():
            # Small pose noise may hold joint angles only with a stationary
            # body. A released wrist follows its world anchor during body motion.
            history = r.arm_continuity
            waist_still = np.max(np.abs(waist_stop)) < 1e-8
            held = []
            for side, (target, planned) in enumerate(zip(targets, planned_poses)):
                ids = slice(side * 7, (side + 1) * 7)
                at_rest = (np.max(np.abs(history.velocity[ids])) < 1e-4
                           and np.max(np.abs(history.acceleration[ids])) < .01
                           and np.max(history.lower[ids]) <= 0. and np.min(history.upper[ids]) >= 0.)
                close = (np.linalg.norm(target.position-planned.position) <= ARM_HOLD_POSITION_M
                         and abs(target.quaternion @ planned.quaternion) >= ARM_HOLD_MIN_QUAT_DOT)
                held.append(waist_still and at_rest and close)
            r.held_arms = tuple(held)
            self.constraints.extend(task for task, hold in zip(r._arm_freeze, held) if hold)

        self._prepare_tools(targets, planned_poses, dt, enabled, moving, torso_active, rotation,
                            continuous=use_continuity)

        current_cost = np.zeros(r.model.nv)
        current_cost[r.dids] = c['arm_current_cost']
        current_cost[r.torso_dids[:3]] = c['torso_current_cost'] if torso_active else 0.
        self.current.set_cost(current_cost)
        self.current.set_target(r.configuration.q)
        shape_cost = np.zeros(r.model.nv)
        # One chassis translation cannot preserve two diverging arm shapes.
        # Leave the differential motion to the arms instead of trading EEF
        # accuracy for two incompatible handoff postures.
        divergent_hold = (self.held.all() and np.dot(self.hold_direction[0], self.hold_direction[1])
                          < np.cos(np.radians(c['signal_alignment_angle_deg'])))
        handoff_cost = c['arm_current_cost'] if divergent_hold else c['arm_shape_hold_cost']
        for side in range(2):
            if self.held[side]:
                shape_cost[r.dids[7*side:7*(side+1)]] = handoff_cost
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
        desired_common = (c['shared_base_share']*common if vertical_velocity is None and not rotation and (aligned or large_common)
                          else np.zeros(3))
        if mixed_orbit:
            desired_common = np.r_[orbit.translation_velocity, common[2]]
        desired_common[2] = 0.
        self.body_velocity.prepare(desired_common, dt,
                                   c['body_velocity_cost'] if np.any(desired_common) else 0.)
        height_tasks, height_constraints = self.height_only.prepare(
            dt, None if vertical_velocity is None else float(vertical_velocity[2]),
            continuous=use_continuity)
        self.constraints.extend(height_constraints)
        base_desired = np.r_[desired_common[:2], 0.]
        base_cost = np.full(3, c['base_velocity_cost'])
        yaw_reference = facing.yaw_velocity if facing.active else (orbit.yaw_velocity if true_rotation else 0.)
        if rotation:
            base_cost[2] = c['base_yaw_velocity_cost']*c['rotation_priority_ratio']
            to_body = ramp.sdk_jacobian(r.configuration)[:2, r.base_dids[:2]]
            yaw_rate = self._base_plan(dt, np.r_[0., 0., yaw_reference], stopped_axes=(0, 1)
                                       if not mixed_orbit and not facing.active else ())[2]
            remaining = np.sqrt(max(0., 1.-(abs(yaw_rate)/c['orbit_max_rate_rad_s'])**2))
            if facing.active:
                # Share the existing XY/yaw velocity envelope before ramping.
                # Saturating yaw first would starve the translation needed to
                # put both world-space tools in front of the new heading.
                following_xy = (fast_share*fast_velocity[:2] if fast_active
                                else common[:2] if planar_intent else np.zeros(2))
                if self.positional_reach.any():
                    # Sector membership alone does not imply arm reachability.
                    # Retain bounded world-position catch-up after input stops;
                    # each hand keeps its original world target in the IK.
                    error = np.mean((positions-actual)[enabled, :2], axis=0)
                    following_xy = following_xy + error/(4.*ramp.provenance['rise_time_s'])
                reference = np.r_[to_body@(facing.translation_velocity+following_xy), yaw_reference]
                budget = np.linalg.norm(reference / np.array([
                    c['base_assist_speed_m_s'], c['base_assist_speed_m_s'],
                    c['orbit_max_rate_rad_s']]))
                if r.native_chassis_speed is None:
                    reference /= max(1., budget)
                planned = self._base_plan(dt, reference)
                base_desired[:2] = to_body.T@planned[:2]
                yaw_rate = planned[2]
                # Keep a confirmed body-facing correction from being traded
                # against wrist tracking near joint boundaries. Only balance
                # fallback may relinquish this planned, rate-limited velocity.
                self.handoff_base_yaw.prepare([yaw_rate], dt, 0.)
                self.constraints.append(self.handoff_base_yaw)
                self.handoff_base_xy.prepare(base_desired[:2], dt, 0.)
                self.constraints.append(self.handoff_base_xy)
            elif mixed_orbit:
                shared_xy = desired_common[:2]
                if fast_active:
                    shared_xy = fast_share*fast_velocity[:2]
                reference = (to_body@shared_xy if r.native_chassis_speed is not None else
                             _bounded(to_body@shared_xy, c['base_assist_speed_m_s']*remaining))
                planned = self._base_plan(dt, np.r_[reference, orbit.yaw_velocity])
                yaw_rate = planned[2]
                base_desired[:2] = to_body.T@planned[:2]
                # As with speed/reach handoff, EEF tracking must not exceed
                # the planned XY velocity to compensate for an arm's lag.
                # The balance solver can drop this task to verify braking.
                self.handoff_base_xy.prepare(base_desired[:2], dt, 0.)
                self.constraints.append(self.handoff_base_xy)
            base_desired[2] = yaw_rate
        elif facing_catchup:
            # Completing the heading/cone is not the same as reaching the EEF
            # targets. Finish only this already-confirmed position request;
            # Grip/A/B/gaps or a new request cancel the cached goal. Input
            # noise cannot move that goal or inherit its base authorization.
            self._plan_base_translation(facing_error/(4.*ramp.provenance['rise_time_s']), dt)
        elif fast_active:
            self._plan_base_translation(fast_share*fast_velocity[:2], dt)
        elif base_active and (aligned or large_common):
            # A confirmed common stroke belongs to the chassis. Keep its
            # planned, rate-limited share rather than letting arm tracking
            # trade it away. Balance fallback can still relinquish this task.
            self._plan_base_translation(c['shared_base_share']*common[:2], dt)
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
        self.base_velocity.prepare(base_desired, dt, base_cost)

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
            yaw_reference, *self.wrist_weights,
            float(orbit is not None), np.degrees(orbit.angle) if orbit is not None else 0.,
            float(facing.active), float(facing.source), *facing.position_angles_deg,
            *facing.forward_angles_deg, float(facing.conflict), float(facing_catchup)]
        native_temporal = (use_continuity and not r.arm_continuity.enforced)
        self.arm_temporal.prepare(r.arm_continuity.velocity[:14] if native_temporal else np.zeros(14),
                                  dt, .05 if native_temporal else 0.)
        tasks = [self.current, self.shape, self.arm_temporal, self.arm_room, self.base_velocity,
                 self.body_velocity, self.smoothing]
        self.home_active = enabled.any() or mode == 'settle'
        self.home_torso_active = False
        self.home_body_tasks = [self.arm_room, self.body_velocity, *height_tasks]
        return tasks + height_tasks
