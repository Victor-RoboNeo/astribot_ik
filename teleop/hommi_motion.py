"""HoMMI/rby1-wbc task stack adapted to Astribot; upstream source stays intact.

The pinned upstream task factory runs here. Robot-specific model loading,
RBY1 joint projections, head tracking and hardware publishing do not.
"""
import hashlib
import importlib.util
import json
from pathlib import Path

import mink
import numpy as np
import yaml

HOMMI_COMMIT = '2c002aaf211637d1f6fe98331ce3a444e7f57a8b'
WBC_COMMIT = 'aa9e6aef05af067fe0ca016cda166f8eea668239'
SOURCE_HASH = 'b26bd2f3f1a3ebeecf978d281d0b662a2e76e0d9bcc2dd8df9ae03e4a050e1fe'
CONFIG_HASH = 'b0533c8a6f93cf66a12a0af148de629277259ff17e72764787981a0f499373cd'


class TorsoPitchCoupling(mink.Task):
    """Astribot pitch joints 1+2+3 keep their calibrated sum; yaw remains free."""
    def __init__(self, robot):
        super().__init__(cost=np.ones(1))
        self.qids = robot.torso_qids[:3]
        self.jacobian = np.zeros((1, robot.model.nv))
        self.jacobian[0, robot.torso_dids[:3]] = 1.
        self.reference = 0.

    def compute_error(self, configuration):
        return np.array([configuration.q[self.qids].sum() - self.reference])

    def compute_jacobian(self, configuration):
        return self.jacobian


class BodyMotionRegularizer(mink.Task):
    """Soft command-acceleration/damping objective; never clips a command."""
    def __init__(self, robot, base_cost, torso_cost, decay_rate):
        self.ids = np.r_[robot.base_dids, robot.torso_dids]
        self.weights = np.r_[np.full(3, base_cost), np.full(4, torso_cost)]
        super().__init__(self.weights.copy())
        self.jacobian = np.eye(robot.model.nv)[self.ids]
        self.previous = np.zeros(len(self.ids))
        self.error = np.zeros(len(self.ids))
        self.decay_rate = decay_rate

    def prepare(self, dt):
        # Reference tuning is 30 Hz. Scale the acceleration penalty with dt;
        # damping decays in elapsed time rather than in a fixed frame count.
        self.cost[:] = self.weights/(30.*dt)
        self.error = -np.exp(-self.decay_rate*dt)*self.previous*dt

    def compute_error(self, configuration):
        return self.error

    def compute_jacobian(self, configuration):
        return self.jacobian


class HoMMIMotion:
    def __init__(self, robot, config_path=None):
        if not robot.with_base or not robot.with_torso:
            raise ValueError('hommi requires --with-base --with-torso')
        self.robot = robot
        source = Path(config_path or Path(__file__).parent/'config/hommi.json').resolve()
        self.cfg = json.loads(source.read_text())
        for key in ('base_translation_current_cost', 'base_yaw_current_cost', 'torso_current_cost',
                    'nominal_posture_cost', 'base_acceleration_cost', 'torso_acceleration_cost',
                    'body_velocity_decay_rate'):
            if key in self.cfg and (not isinstance(self.cfg[key], (int, float)) or
                                   not np.isfinite(self.cfg[key]) or self.cfg[key] <= 0):
                raise ValueError(f'{key} must be a finite positive soft cost')
        root = (source.parent / self.cfg['upstream_root']).resolve()
        module_path = root/'deps/rby1-wbc/rby1/whole_body_ik.py'
        yaml_path = root/'deps/rby1-wbc/config/wbik.yaml'
        for path, expected in [(module_path, SOURCE_HASH), (yaml_path, CONFIG_HASH)]:
            if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
                raise ValueError(f'HoMMI source missing or changed: {path}; see teleop/HOMMI.md')
        upstream_config = yaml.safe_load(yaml_path.read_text())
        spec = importlib.util.spec_from_file_location('_astribot_pinned_hommi', module_path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        upstream = module.RBY1WholeBodyIK.__new__(module.RBY1WholeBodyIK)
        self.upstream = upstream
        upstream.model = robot.model
        upstream.left_ee_name, upstream.right_ee_name = 'arm_left_tool', 'arm_right_tool'
        upstream.base_name, upstream.torso5_name = 'chassis_base', 'astribot_torso_link_4'
        # The upstream factory allocates this zero-cost object; it is deleted
        # immediately and never evaluated or included in any QP.
        upstream.head_name = '__head_tracking_disabled__'
        scale = 1. / float(upstream_config['ee_pos_cost'])
        for name in ['ee_pos_cost', 'ee_ori_cost', 'base_ground_position_cost',
                     'base_ground_orientation_cost']:
            setattr(upstream, name, np.asarray(upstream_config[name], dtype=float)*scale)
        # RBY1's very small body-motion penalties permit contact-exciting
        # corrections on Astribot's position-controlled chassis/torso. These
        # remain soft objective weights, not speed or acceleration bounds.
        upstream.base_ground_position_cost[:2] = self.cfg.get(
            'base_translation_current_cost', upstream.base_ground_position_cost[0])
        upstream.base_ground_orientation_cost[2] = self.cfg.get(
            'base_yaw_current_cost', upstream.base_ground_orientation_cost[2])
        nominal = np.zeros(robot.model.nv)
        nominal[robot.dids] = upstream_config['nominal_posture_cost_arm']*scale
        nominal[robot.torso_dids] = upstream_config['nominal_posture_cost_torso']*scale
        if 'nominal_posture_cost' in self.cfg:
            nominal[np.r_[robot.dids, robot.torso_dids]] = self.cfg['nominal_posture_cost']
        current = np.zeros(robot.model.nv)
        current[np.r_[robot.dids, robot.torso_dids]] = upstream_config['current_posture_cost_main']*scale
        current[robot.torso_dids] = self.cfg.get('torso_current_cost', upstream_config['current_posture_cost_main']*scale)
        upstream.nominal_posture_cost_vector = nominal
        upstream.current_posture_cost_vector = current
        upstream._build_reusable_tasks()
        del upstream._head_task
        robot.tasks = [upstream._left_ee_task, upstream._right_ee_task]
        # The base's z/roll/pitch DOFs are already frozen by the Astribot model
        # adapter. Use its measured ground height, not RBY1's hardcoded z=0.
        upstream._com_over_base_xy_task.set_position_cost(
            [upstream_config['com_over_base_pos_cost']*scale]*2 + [0.])
        self.pitch = TorsoPitchCoupling(robot)
        self.constraints = [self.pitch]
        self.body_motion = BodyMotionRegularizer(robot,
            self.cfg.get('base_acceleration_cost', 0.),
            self.cfg.get('torso_acceleration_cost', 0.),
            self.cfg.get('body_velocity_decay_rate', 0.))
        self.provenance = {
            'profile': 'hommi', 'head_task': False, 'head_tracking_input': False,
            'config_source': str(source), 'config': self.cfg,
            'config_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
            'hommi_commit': HOMMI_COMMIT, 'rby1_wbc_commit': WBC_COMMIT,
            'upstream_source': str(module_path), 'upstream_source_sha256': SOURCE_HASH,
            'upstream_config': str(yaml_path), 'upstream_config_sha256': CONFIG_HASH,
            'task_factory': 'RBY1WholeBodyIK._build_reusable_tasks (executed from clone)',
            'cost_scale': scale, 'upstream_costs': upstream_config,
            'effective_body_current_costs': {
                'base_translation': float(upstream.base_ground_position_cost[0]),
                'base_yaw': float(upstream.base_ground_orientation_cost[2]),
                'torso': float(current[robot.torso_dids[0]])},
            'effective_nominal_posture_cost': float(nominal[robot.dids[0]]),
            'body_regularization': 'soft accepted-command acceleration and velocity decay; no input filter or extra bounds',
            'adaptations': ['Astribot model/frames and measured initial posture',
                'no head task; head joints frozen',
                'torso pitch joints 1+2+3 coupled; torso yaw remains free',
                'native URDF limits; no RBY1 speed caps or 8cm torso box',
                'existing physical CoM/support/wrench constraints and verified braking',
                'RBY1 collision groups not transferred; no self-collision avoidance',
                'no arms-first scheduler or EEF/elbow spring overlay'],
            'com_task_semantics': 'upstream name denotes torso-frame XY over base, not actual center of mass',
        }
        self.set_reference(robot.configuration.q)

    def set_reference(self, q):
        r, u = self.robot, self.upstream
        self.reference_q = np.array(q, copy=True)
        u._nominal_posture_task.set_target(q)
        configuration = r.mink.Configuration(r.model, q)
        relative = configuration.get_transform('astribot_torso_link_4', 'body', 'chassis_base', 'body')
        target = np.eye(4)
        target[:2, 3] = relative.translation()[:2]
        u._com_over_base_xy_task.set_target(r.mink.SE3.from_matrix(target))
        self.pitch.reference = float(q[r.torso_qids[:3]].sum())
        self.provenance['nominal_qpos'] = self.reference_q.tolist()
        self.provenance['torso_xy_reference_m'] = target[:2, 3].tolist()
        self.provenance['torso_pitch_sum_reference_rad'] = self.pitch.reference
        self.diagnostics = np.zeros(4)
        self.last_targets = None
        self.cancel_elastic()

    def cancel_elastic(self):
        self.settle_armed = False
        self.body_motion.previous[:] = 0.

    def accept_velocity(self, velocity, *, brake=False):
        # Only the final, balance-verified solution becomes the next reference.
        self.body_motion.previous[:] = 0. if brake else velocity[self.body_motion.ids]

    def can_settle(self, calibrated):
        return bool(calibrated and self.settle_armed and getattr(self.robot, 'balance', None))

    def sync_targets(self, targets):
        self.last_targets = tuple(targets)
        self.diagnostics[:] = 0.

    def prepare(self, targets, dt, hand_enabled):
        r, u = self.robot, self.upstream
        previous = self.last_targets or r.poses()
        for enabled, target, old in zip(hand_enabled, targets, previous):
            if enabled and (np.linalg.norm(target.position-old.position) > 1e-8 or
                            abs(np.dot(target.quaternion, old.quaternion)) < 1.-1e-10):
                self.settle_armed = True
        self.last_targets = tuple(targets)
        self.body_motion.prepare(dt)
        u._current_posture_task.set_target(r.configuration.q)
        u._base_ground_task.set_target(r.configuration.get_transform_frame_to_world('chassis_base', 'body'))
        # The original RBY1 solver projects coupled pitch after solving. Here
        # correction occurs inside the constrained QP; no post-solve joint edits.
        self.pitch.gain = -np.expm1(-dt/.5)
        relative = r.configuration.get_transform('astribot_torso_link_4', 'body', 'chassis_base', 'body')
        self.diagnostics[:] = [*(relative.translation()[:2]-self.provenance['torso_xy_reference_m']),
            self.pitch.compute_error(r.configuration)[0],
            np.linalg.norm(r.configuration.q[r.qids]-self.reference_q[r.qids])]
        return [u._base_ground_task, u._com_over_base_xy_task,
                u._nominal_posture_task, u._current_posture_task, self.body_motion]
