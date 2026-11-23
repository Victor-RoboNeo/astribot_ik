"""Hand-only whole-body allocation: arms first, directional torso assistance.

Inspired by HoMMI's pinned rby1-wbc task stack (nominal/current posture and
base frame tasks). Balance constraints are supplied independently by balance.py;
no head/look-at task, torso coupling equality or collision constraint is imported.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
import mink
from scipy.spatial.transform import Rotation


def _activation(ratio):
    # Smooth preference, not a joint bound or a stop threshold.
    square = float(ratio) ** 2
    return square * square / (1.0 + square * square)


class ChassisAlignedMotionTask(mink.RelativeFrameTask):
    """Express directional waist costs in the chassis frame, even after yaw/lean."""
    def _error_and_jacobian(self, configuration):
        error, jacobian = super()._error_and_jacobian(configuration)
        rotation = configuration.get_transform(
            self.frame_name, self.frame_type, self.root_name, self.root_type).rotation().as_matrix()
        return (np.r_[rotation @ error[:3], rotation @ error[3:]],
                np.vstack((rotation @ jacobian[:3], rotation @ jacobian[3:])))


class ArmsFirstMotion:
    def __init__(self, robot, config_path=None):
        self.robot = r = robot
        source = Path(config_path or Path(__file__).parent / "config/arms_first.json")
        content = source.read_bytes()
        self.cfg = json.loads(content)
        # Soft spring settings; older custom preference files remain usable.
        for key, value in {
            'elastic_horizontal_cost': .35, 'elastic_orientation_cost': .3,
            'elastic_relaxation_s': 1.5, 'elastic_stillness_s': .5,
            'elastic_motion_scale_m_s': .025, 'elastic_reach_scale_m': .12,
            'elastic_yaw_scale_rad': .35, 'elastic_base_cost': .12,
            'elastic_torso_motion_cost': .06,
            'eef_spring_horizontal_cost': .3, 'eef_spring_vertical_cost': .9,
            'eef_spring_softness_m': .025, 'eef_spring_relaxation_s': .7,
            'eef_spring_relief_scale_m': .04, 'elbow_spring_cost': .25,
            'elbow_spring_relaxation_s': .8,
        }.items():
            self.cfg.setdefault(key, value)
        if not all(isinstance(v, (float, int)) and np.isfinite(v) and v > 0
                   for v in self.cfg.values()):
            raise ValueError("motion preference values must be finite and positive")
        self.provenance = {
            "profile": "arms-first", "config": self.cfg, "config_source": str(source.resolve()),
            "config_sha256": hashlib.sha256(content).hexdigest(), "head_task": False,
            "head_tracking_input": False, "additional_motion_limits": False,
            "reference": {"hommi_commit": "2c002aaf211637d1f6fe98331ce3a444e7f57a8b",
                          "rby1_wbc_commit": "aa9e6aef05af067fe0ca016cda166f8eea668239",
                          "source": "https://github.com/real-stanford/rby1-wbc/blob/aa9e6aef05af067fe0ca016cda166f8eea668239/rby1/whole_body_ik.py"},
            "weight_semantics": "larger cost penalizes motion; costs are squared by Mink",
            "assistance": "smooth arm excursion/arms-only residual scheduling; no hard activation threshold",
            "elastic_return": "balanced simulation only; horizontal torso/relative upright spring; no return to original world base pose; B/A cancel settling",
            "eef_spring": "3D EEF position relative to startup torso; soft Cartesian spring and elbow posture preference; world EEF targets unchanged; no extra joint bounds",
        }
        self.current = r.mink.PostureTask(r.model, cost=0.)
        self.probe_regularizer = r.mink.PostureTask(r.model, cost=0.)
        cost = np.zeros(r.model.nv); cost[r.dids] = self.cfg['arm_current_cost']
        self.probe_regularizer.set_cost(cost)
        self.arm_freeze = r.mink.DofFreezingTask(
            r.model, dof_indices=sorted(set(range(r.model.nv)) - set(r.dids)))
        self.probe_configuration = r.mink.Configuration(r.model)
        self.base = r.mink.FrameTask('chassis_base', 'body',
            position_cost=self.cfg['base_translation_cost'],
            orientation_cost=self.cfg['base_yaw_cost'], lm_damping=0.) if r.with_base else None
        self.torso = ChassisAlignedMotionTask(
            frame_name='astribot_torso_link_4', frame_type='body',
            root_name='chassis_base', root_type='body',
            position_cost=1., orientation_cost=1., lm_damping=0.) if r.with_torso else None
        self.spring = ChassisAlignedMotionTask(
            frame_name='astribot_torso_link_4', frame_type='body',
            root_name='chassis_base', root_type='body',
            position_cost=[self.cfg['elastic_horizontal_cost']]*2+[0.],
            orientation_cost=self.cfg['elastic_orientation_cost'], lm_damping=0.) if r.with_torso else None
        from .eef_spring import EEFRelativeSpring
        self.eef_springs = [EEFRelativeSpring(r.model,f'arm_{side}_tool','astribot_torso_link_4',
            [self.cfg['eef_spring_horizontal_cost']]*2+[self.cfg['eef_spring_vertical_cost']],
            self.cfg['eef_spring_softness_m']) for side in ('left','right')] if r.with_torso else []
        self.elbow_spring = r.mink.PostureTask(r.model,cost=0.)
        self.elbow_indices = np.array([3,10])
        spans = r.model.jnt_range[[r.model.joint(n).id for n in r.joint_names]]
        self.arm_comfort = (spans[:, 1] - spans[:, 0]) * self.cfg['arm_comfort_range_fraction']
        self.elbow_mid = spans[self.elbow_indices].mean(axis=1)
        self.elbow_half_span = np.diff(spans[self.elbow_indices],axis=1).ravel()/2
        if np.any(self.arm_comfort <= 0):
            raise ValueError("arms-first allocation requires finite scalar arm ranges")
        self.set_reference(r.configuration.q)

    def set_reference(self, q):
        self.reference_q = np.array(q, copy=True)
        self.robot.posture.set_target(q)
        self.assistance = 0.
        self.intent = np.zeros(4)  # chassis-local x, y, z, yaw motion energy
        self.last_targets = None
        self.diagnostics = np.zeros(6)
        self.elastic_diagnostics = np.zeros(4)
        self.eef_spring_diagnostics = np.zeros((2,5))
        self.cancel_elastic()
        if self.spring is not None:
            self.probe_configuration.update(q)
            self.spring_reference = self.probe_configuration.get_transform(
                'astribot_torso_link_4', 'body', 'chassis_base', 'body')
            self.spring.set_target(self.spring_reference)
            for spring in self.eef_springs:spring.set_reference(self.probe_configuration)
        elbow_reference=np.array(q,copy=True)
        ids=self.robot.qids[self.elbow_indices]
        # Choose a comfortable spring rest angle even if startup was nearly
        # straight/folded. This changes only a soft target, never the joint range.
        elbow_reference[ids]=np.clip(elbow_reference[ids],self.elbow_mid-.5*self.elbow_half_span,
                                    self.elbow_mid+.5*self.elbow_half_span)
        self.elbow_spring.set_target(elbow_reference)
        self.provenance['eef_relative_reference_m']=[spring.reference.tolist() for spring in self.eef_springs]
        self.provenance['elbow_spring_reference_rad']=elbow_reference[ids].tolist()

    def cancel_elastic(self):
        self.elastic_armed = False
        self.stillness = 0.
        self.eef_activation = 0.
        self.eef_relief = np.zeros(3)

    def can_settle(self, calibrated):
        return bool(calibrated and self.elastic_armed and self.base is not None
                    and self.spring is not None and getattr(self.robot, 'balance', None))

    def sync_targets(self, targets):
        self.last_targets = tuple(targets)
        self.intent[:] = 0.
        self.diagnostics[:] = 0.
        self.elastic_diagnostics[:] = 0.
        self.eef_spring_diagnostics[:] = 0.

    def prepare(self, targets, dt, hand_enabled):
        r, cfg = self.robot, self.cfg
        current_q = r.configuration.q.copy()
        self.current.set_target(current_q)
        self.probe_regularizer.set_target(current_q)

        # Geometric arms-only preview is never sent. Ignore velocity bounds in
        # this preview so fast hand input alone cannot masquerade as poor reach.
        probe_velocity = r.mink.solve_ik(r.configuration, r.tasks + [self.probe_regularizer],
            dt, 'daqp', limits=r.limits[:1], constraints=[self.arm_freeze])
        probe_q = current_q.copy()
        r.mj.mj_integratePos(r.model, probe_q, probe_velocity, dt)
        self.probe_configuration.update(probe_q)
        excursion = np.max(np.abs(probe_q[r.qids] - self.reference_q[r.qids]) / self.arm_comfort)
        probe_errors = np.array([task.compute_error(self.probe_configuration) for task in r.tasks])
        residual = np.max(np.sqrt(np.sum(probe_errors[:, :3] ** 2, axis=1) +
            cfg['rotation_equivalent_length_m'] ** 2 * np.sum(probe_errors[:, 3:] ** 2, axis=1)))
        requested_assistance = max(_activation(excursion), _activation(residual / cfg['arm_residual_scale_m']))
        alpha = -np.expm1(-dt / cfg['weight_transition_s'])
        self.assistance += alpha * (requested_assistance - self.assistance)

        # Infer movement from enabled hand TARGET changes, never the HMD. Keep
        # the last direction while targets stand still so posture relief persists.
        previous = self.last_targets or r.poses()
        base = r.configuration.get_transform_frame_to_world('chassis_base', 'body')
        rotation = base.rotation().as_matrix().T
        energy = np.zeros(4)
        for enabled, old, target in zip(hand_enabled, previous, targets):
            if not enabled:
                continue
            delta = rotation @ (target.position - old.position)
            delta_rot = rotation @ (Rotation.from_quat(target.quaternion) *
                                    Rotation.from_quat(old.quaternion).inv()).as_rotvec()
            energy[:3] += delta ** 2
            energy[3] += (cfg['rotation_equivalent_length_m'] * delta_rot[2]) ** 2
        if energy.sum() > 1e-12:
            self.intent += alpha * (energy / energy.sum() - self.intent)
            self.elastic_armed = True
        self.last_targets = tuple(targets)
        direction = self.intent / self.intent.sum() if self.intent.sum() > 0 else np.zeros(4)

        # A virtual spring moves the chassis underneath a stretched upper body.
        # Only horizontal torso offset and relative orientation are restored:
        # a deliberate low hand target must still be able to lower the waist.
        # There is no world-space chassis Home target and no HMD reference.
        elastic = self.can_settle(True)
        engagement = 0.
        relief_axes = np.zeros(3)
        if elastic:
            self.eef_activation += -np.expm1(-dt/cfg['elastic_stillness_s'])*(1.-self.eef_activation)
            speed = np.sqrt(energy.sum())/dt
            quiet = 1./(1.+(speed/cfg['elastic_motion_scale_m_s'])**4)
            self.stillness += -np.expm1(-dt/cfg['elastic_stillness_s'])*(quiet-self.stillness)
            relative = base.inverse() @ r.configuration.get_transform_frame_to_world(
                'astribot_torso_link_4', 'body')
            offset = np.linalg.norm((relative.translation()-self.spring_reference.translation())[:2])
            angle = np.linalg.norm((self.spring_reference.rotation().inverse() @ relative.rotation()).log())
            stretch = max(_activation(offset/cfg['elastic_reach_scale_m']),
                          _activation(angle/cfg['elastic_yaw_scale_rad']))
            engagement = stretch*(.3+.7*self.stillness)
            self.spring.gain = -np.expm1(-dt/cfg['elastic_relaxation_s'])
            self.elastic_diagnostics[:] = [self.stillness, offset, angle, engagement]
            errors=np.array([spring.raw_error(r.configuration) for spring in self.eef_springs])
            common_error=errors.mean(axis=0)
            requested_relief=np.array([_activation(value/cfg['eef_spring_relief_scale_m']) for value in common_error])
            self.eef_relief += alpha*(requested_relief-self.eef_relief)
            relief_axes=self.eef_relief
            for spring in self.eef_springs:
                spring.gain=-np.expm1(-dt/cfg['eef_spring_relaxation_s'])*self.eef_activation
            # Increasing soft stiffness near either native elbow endpoint. The
            # URDF remains the only joint bound; no hand target is clamped.
            elbows=current_q[r.qids[self.elbow_indices]]
            edge=np.clip(np.abs((elbows-self.elbow_mid)/self.elbow_half_span),0.,1.)**8
            cost=np.zeros(r.model.nv)
            cost[r.dids[self.elbow_indices]]=cfg['elbow_spring_cost']*(.1+.9*edge)
            self.elbow_spring.set_cost(cost)
            self.elbow_spring.gain=-np.expm1(-dt/cfg['elbow_spring_relaxation_s'])*self.eef_activation
            self.eef_spring_diagnostics[:]=np.c_[errors,elbows,edge]
        else:
            self.elastic_diagnostics[:] = 0.
            self.eef_spring_diagnostics[:] = 0.

        nominal = np.zeros(r.model.nv)
        nominal[r.dids] = cfg['arm_nominal_cost'] + self.assistance * (
            cfg['arm_assisted_nominal_cost'] - cfg['arm_nominal_cost'])
        nominal[r.torso_dids] = cfg['torso_nominal_cost']
        r.posture.set_cost(nominal)
        current = np.zeros(r.model.nv)
        current[r.dids] = cfg['arm_current_cost']
        current[r.torso_dids] = cfg['torso_joint_current_cost']
        self.current.set_cost(current)
        result = [r.posture, self.current]
        if self.torso is not None:
            # Current-frame tasks penalize motion rather than returning the waist
            # to a head/view target. Vertical requests lower Z cost; fore/aft
            # requests lower X cost; sideways/yaw requests lower waist yaw cost.
            translation_cost = cfg['torso_translation_idle_cost'] * (
                cfg['torso_translation_assist_cost'] / cfg['torso_translation_idle_cost']) ** (
                    self.assistance * direction[:3])
            yaw_cost = cfg['torso_yaw_idle_cost'] * (
                cfg['torso_yaw_assist_cost'] / cfg['torso_yaw_idle_cost']) ** (
                    self.assistance * (direction[1] + direction[3]))
            if elastic:
                translation_cost=np.minimum(translation_cost,cfg['torso_translation_idle_cost']*(
                    cfg['torso_translation_assist_cost']/cfg['torso_translation_idle_cost'])**relief_axes)
                translation_cost[:2] *= (cfg['elastic_torso_motion_cost']/cfg['torso_translation_idle_cost'])**engagement
                yaw_cost *= (cfg['elastic_torso_motion_cost']/cfg['torso_yaw_idle_cost'])**engagement
            self.torso.set_position_cost(translation_cost)
            self.torso.set_orientation_cost([cfg['torso_tilt_cost'], cfg['torso_tilt_cost'], yaw_cost])
            self.torso.set_target(base.inverse() @ r.configuration.get_transform_frame_to_world(
                'astribot_torso_link_4', 'body'))
            result.append(self.torso)
            if elastic:
                result.extend([self.spring,*self.eef_springs,self.elbow_spring])
        if self.base is not None:
            fraction = r.balance.base_cost_fraction(r.configuration) if getattr(r, 'balance', None) else 1.
            assisted = r.balance.cfg['base_assist_cost'] if getattr(r, 'balance', None) else cfg['base_translation_cost']
            translation_cost = assisted*(cfg['base_translation_cost']/assisted)**fraction
            yaw_cost = assisted*(cfg['base_yaw_cost']/assisted)**fraction
            if elastic:
                # Reach-dependent soft allocation, never an extra velocity bound.
                translation_cost = min(translation_cost, cfg['base_translation_cost']*(
                    cfg['elastic_base_cost']/cfg['base_translation_cost'])**engagement)
                yaw_cost = min(yaw_cost, cfg['base_yaw_cost']*(
                    cfg['elastic_base_cost']/cfg['base_yaw_cost'])**engagement)
            self.base.set_position_cost(translation_cost)
            self.base.set_orientation_cost(yaw_cost)
            self.base.set_target(base)
            result.append(self.base)
        self.diagnostics = np.r_[self.assistance, excursion, residual, direction[:3]]
        return result
