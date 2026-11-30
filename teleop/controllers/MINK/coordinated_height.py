"""Height-only waist motion with a chest pose tied to the chassis.

Only the three waist pitch DOFs participate.  Chassis translation/yaw therefore
cannot be cancelled by the waist.  The two independent chest-shape equalities
leave one height DOF; a separate Z objective requests its motion.  Joint ranges,
velocity limits, command continuity and physical support remain owned by the
ordinary MINK solve.
"""
import math

import mink
import numpy as np
from scipy.spatial.transform import Rotation


DEFAULT_HEIGHT_CONFIG = {
    'height_velocity_cost': 20.,
    'height_geometry_gain': .35,
    # Numerical reference trust region, not a replacement for native limits.
    'height_joint_step_rad': .035,
}


class _ChestShape(mink.Task):
    def __init__(self, owner):
        self.owner = owner
        super().__init__(np.ones(2), gain=owner.cfg['height_geometry_gain'])

    def compute_error(self, configuration):
        h = self.owner
        position, rotation, _, _ = h._kinematics(configuration)
        angular = Rotation.from_matrix(rotation @ h.reference_rotation.T).as_rotvec()
        return np.array([h.horizontal @ (position-h.reference_position), h.axis @ angular])

    def compute_jacobian(self, configuration):
        h = self.owner
        _, _, linear, angular = h._kinematics(configuration)
        jacobian = np.zeros((2, configuration.model.nv))
        jacobian[:, h.dofs] = np.vstack((h.horizontal @ linear, h.axis @ angular))
        return jacobian


class _ChestHeightVelocity(mink.Task):
    def __init__(self, owner):
        self.owner = owner
        self.error = np.zeros(1)
        super().__init__(np.array([owner.cfg['height_velocity_cost']]))

    def prepare(self, velocity, dt):
        self.error[0] = -float(velocity)*dt

    def compute_error(self, configuration):
        return self.error

    def compute_jacobian(self, configuration):
        h = self.owner
        _, _, linear, _ = h._kinematics(configuration)
        jacobian = np.zeros((1, configuration.model.nv))
        jacobian[0, h.dofs] = linear[2]
        return jacobian


class HeightOnlyTorso:
    """Prepare a torso-only height objective and two chest-shape equalities.

    ``reset(q)`` captures the chest's position/orientation relative to the base,
    not a world point.  ``prepare(dt, vz)`` returns ``(tasks, constraints)``.
    For an inactive request (``vz is None``), it returns empty lists so the
    caller's existing freeze/smooth-stop policy remains authoritative.

    ``geometry`` is also exposed for a braking solve or null-space refinement.
    It preserves the pitch angle and horizontal chest coordinate in the actual
    waist motion plane.  Constraining both world X and Y separately would add
    a nearly dependent row: the T1's ~4e-6 rad mounting-axis rounding otherwise
    makes an exact XY lock eliminate the useful height DOF.  Full XY drift is
    measured by ``metrics``; the resulting transverse error is sub-micrometre
    for a 20 cm stroke on the installed model.
    """
    def __init__(self, robot, cfg=None):
        self.robot = r = robot
        if not r.with_torso or len(r.torso_dids) != 4:
            raise ValueError('height-only torso requires the four-joint T1 waist')
        self.cfg = DEFAULT_HEIGHT_CONFIG.copy()
        if cfg:
            self.cfg.update({k:cfg[k] for k in self.cfg if k in cfg})
        for key, value in self.cfg.items():
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value <= 0.):
                raise ValueError(f'{key} must be finite and positive')
        if self.cfg['height_geometry_gain'] > 1.:
            raise ValueError('height_geometry_gain must not exceed one')
        self.dofs = np.asarray(r.torso_dids[:3], dtype=int)
        self.base = r.model.body('chassis_base').id
        self.chest = r.model.body('astribot_torso_link_4').id
        self._reference = mink.Configuration(r.model)
        self.geometry = _ChestShape(self)
        self.height = _ChestHeightVelocity(self)
        self.requested_velocity = self.reference_velocity = 0.
        self.reset(r.configuration.q)

    def _kinematics(self, configuration):
        r, data = self.robot, configuration.data
        base_rotation = data.xmat[self.base].reshape(3, 3)
        rotation = base_rotation.T @ data.xmat[self.chest].reshape(3, 3)
        position = base_rotation.T @ (data.xpos[self.chest]-data.xpos[self.base])
        linear = np.zeros((3, r.model.nv))
        angular = np.zeros_like(linear)
        r.mj.mj_jacBody(r.model, data, linear, angular, self.chest)
        return position, rotation, base_rotation.T @ linear[:, self.dofs], base_rotation.T @ angular[:, self.dofs]

    def reset(self, q):
        self._reference.update(np.asarray(q, dtype=float))
        p, rotation, _, angular = self._kinematics(self._reference)
        axes = angular / np.maximum(np.linalg.norm(angular, axis=0), 1e-12)
        if np.max(np.linalg.norm(np.cross(axes.T, axes[:, 0]), axis=1)) > 1e-5:
            raise ValueError('height-only waist requires three parallel pitch axes')
        self.axis = axes[:, 0].copy()
        horizontal = np.cross(self.axis, [0., 0., 1.])
        length = float(np.linalg.norm(horizontal))
        if length < .1:
            raise ValueError('height-only waist pitch axis must be approximately horizontal')
        self.horizontal = horizontal/length
        self.reference_position = p.copy()
        self.reference_rotation = rotation.copy()
        self.requested_velocity = self.reference_velocity = 0.

    def prepare(self, dt, desired_velocity_z=None, *, continuous=False):
        if not np.isfinite(dt) or dt <= 0.:
            raise ValueError('height control dt must be finite and positive')
        if desired_velocity_z is None:
            self.requested_velocity = self.reference_velocity = 0.
            self.height.prepare(0., dt)
            return [], []
        if not np.isfinite(desired_velocity_z):
            raise ValueError('height velocity must be finite')
        self.requested_velocity = float(desired_velocity_z)
        configuration = self.robot.configuration
        shape_jacobian = self.geometry.compute_jacobian(configuration)[:, self.dofs]
        _, singular, vt = np.linalg.svd(shape_jacobian, full_matrices=True)
        if singular[-1] <= 1e-9:
            raise ValueError('waist chest-shape constraints lost rank')
        direction = vt[-1]
        _, _, linear, _ = self._kinematics(configuration)
        height_per_joint = abs(float(linear[2] @ direction))
        max_velocity = self.cfg['height_joint_step_rad']/dt*height_per_joint/max(np.max(np.abs(direction)), 1e-12)
        # The Z request vanishes smoothly at extension singularities instead of
        # asking the EEF solve to generate a large waist joint step.
        self.reference_velocity = float(np.clip(self.requested_velocity, -max_velocity, max_velocity))
        self.height.prepare(self.reference_velocity, dt)
        return [self.height], [self.geometry]

    def metrics(self, configuration=None):
        configuration = configuration or self.robot.configuration
        position, rotation, _, _ = self._kinematics(configuration)
        angle = Rotation.from_matrix(rotation @ self.reference_rotation.T).as_rotvec()
        return {
            'height_m': float(position[2]),
            'height_change_m': float(position[2]-self.reference_position[2]),
            'chest_xy_error_m': float(np.linalg.norm(position[:2]-self.reference_position[:2])),
            'chest_tilt_error_rad': float(np.linalg.norm(angle)),
            'requested_height_velocity_m_s': self.requested_velocity,
            'reference_height_velocity_m_s': self.reference_velocity,
        }
