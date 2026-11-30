"""The current MuJoCo wheel velocity servos define a chassis speed polytope.

The official omni mapping orders wheels RF/LF/RR/LR. Its actuator command
ranges are not interchangeable with the SDK URDF wheel velocity rating: this
T1 MJCF requests at most 6.2831 rad/s per wheel while its SDK URDF lists 20.
Only the model's velocity-servo command ranges define this limit. Contact,
force, acceleration and jerk limits remain independent.
"""
import math

import mink
import numpy as np
from qpsolvers import SolverError, solve_qp


WHEEL_ORDER = ('RF', 'LF', 'RR', 'LR')


class NativeChassisSpeedLimit(mink.Limit):
    """Bound wheel references instead of imposing an arbitrary base-speed box.

    ``axis_limits`` gives the largest symmetric speed on each *pure* body axis.
    Their Cartesian product is not feasible: use ``project_velocity`` for a
    mixed XY/yaw reference. Projection scales the complete twist uniformly.
    """

    def __init__(self, robot, omni_config):
        self.robot = robot
        geometry = {}
        for name in ('wheel_radius', 'half_wheelbase', 'half_track'):
            try:
                value = float(omni_config[name])
            except (KeyError, TypeError, ValueError) as error:
                raise ValueError(f'official omni configuration requires {name}') from error
            if not math.isfinite(value) or value <= 0.:
                raise ValueError(f'{name} must be finite and positive')
            geometry[name] = value
        # Matches simu_utils.chassis_kinematics.OmniChassisKinematics._A.
        kt = math.cos(math.pi/4.)/geometry['wheel_radius']
        kr = kt*(geometry['half_wheelbase']+geometry['half_track'])
        self.wheel_matrix = np.array([[kt, kt, kr], [-kt, kt, kr],
                                      [kt, -kt, kr], [-kt, -kt, kr]])
        model, mj = robot.model, robot.mj
        bounds, gears, actuator_ids = [], [], []
        for side in WHEEL_ORDER:
            name = f'astribot_chassis_motor_{side}'
            aid = mj.mj_name2id(model, mj.mjtObj.mjOBJ_ACTUATOR, name)
            if aid < 0:
                raise ValueError(f'native chassis speed requires actuator {name}')
            jid = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, f'wheel_{side}_Joint')
            if (jid < 0 or model.actuator_trntype[aid] != int(mj.mjtTrn.mjTRN_JOINT)
                    or model.actuator_trnid[aid, 0] != jid
                    or model.jnt_type[jid] != int(mj.mjtJoint.mjJNT_HINGE)):
                raise ValueError(f'{name} must drive its scalar rotary wheel joint')
            gain, bias = model.actuator_gainprm[aid], model.actuator_biasprm[aid]
            if (model.actuator_dyntype[aid] != int(mj.mjtDyn.mjDYN_NONE)
                    or model.actuator_gaintype[aid] != int(mj.mjtGain.mjGAIN_FIXED)
                    or model.actuator_biastype[aid] != int(mj.mjtBias.mjBIAS_AFFINE)
                    or not np.isfinite(gain[0]) or gain[0] <= 0.
                    or not np.allclose(bias[:3], [0., 0., -gain[0]], rtol=1e-10, atol=1e-12)):
                raise ValueError(f'{name} is not a verified joint velocity actuator')
            gear = model.actuator_gear[aid]
            if (not np.isfinite(gear).all() or abs(gear[0]) <= 1e-12
                    or not np.allclose(gear[1:], 0., rtol=0., atol=1e-12)):
                raise ValueError(f'{name} must have a finite nonzero scalar gear')
            interval = model.actuator_ctrlrange[aid]
            if (not model.actuator_ctrllimited[aid] or not np.isfinite(interval).all()
                    or not interval[0] < 0. < interval[1]):
                raise ValueError(f'{name} needs finite native velocity controls spanning zero')
            actuator_ids.append(int(aid))
            bounds.append(interval.copy())
            gears.append(float(gear[0]))
        self.control_bounds = np.asarray(bounds)
        self.control_matrix = np.asarray(gears)[:, None]*self.wheel_matrix
        symmetric = np.minimum(-self.control_bounds[:, 0], self.control_bounds[:, 1])
        self.axis_limits = np.min(symmetric[:, None]/np.abs(self.control_matrix), axis=0)
        rate = robot.chassis_ramp
        if rate is None:
            raise ValueError('native chassis speed requires the chassis rate limiter')
        self.unload_time_s = float(np.max(rate.acceleration/rate.jerk))
        if not math.isfinite(self.unload_time_s) or self.unload_time_s <= 0.:
            raise ValueError('native chassis speed requires finite positive acceleration/jerk budgets')
        self.provenance = {
            'source': 'current MJCF wheel velocity-actuator control ranges and official omni mapping',
            'model_path': str(getattr(robot, 'model_path', '')),
            'wheel_order': list(WHEEL_ORDER), 'actuator_ids': actuator_ids,
            'omni_geometry': geometry, 'wheel_velocity_matrix': self.wheel_matrix.tolist(),
            'actuator_gear': gears, 'actuator_control_bounds': self.control_bounds.tolist(),
            'axis_limits_m_s_rad_s': self.axis_limits.tolist(),
            'axis_limit_semantics': 'symmetric pure-axis maxima, not a simultaneously feasible box',
            'projection': 'one nonnegative scale for complete body vx/vy/yaw twist',
            'urdf_semantics': 'URDF wheel velocity ratings do not override the current MJCF velocity-servo command envelope',
            'physical_scope': 'wheel command speeds and acceleration-unloading reserve; actual tracking, support and effort checked separately',
            'acceleration_unload_time_s': self.unload_time_s,
            'acceleration_reserve': 'both v and v+T*a lie inside the wheel envelope; T=max(axis_acceleration/axis_jerk)',
        }
        # Metadata may include the installed SDK rating, without requiring an
        # SDK client or confusing that rating with the active MJCF envelope.
        try:
            from .model_limits import load_urdf_limits
            limits, source = load_urdf_limits([f'wheel_{side}_Joint' for side in WHEEL_ORDER])
        except (FileNotFoundError, ModuleNotFoundError):
            pass
        else:
            self.provenance['urdf_wheel_velocity_rad_s'] = [
                limits[f'wheel_{side}_Joint'].get('velocity') for side in WHEEL_ORDER]
            self.provenance['urdf_source'] = source['source']
            self.provenance['urdf_source_sha256'] = source['sha256']

    def project_velocity(self, body_twist):
        """Preserve direction while fitting every asymmetric wheel interval."""
        velocity = np.asarray(body_twist, dtype=float)
        if velocity.shape != (3,) or not np.isfinite(velocity).all():
            raise ValueError('body_twist must contain finite body vx, vy and yaw velocity')
        control = self.control_matrix@velocity
        scale = 1.
        positive, negative = control > 0., control < 0.
        if positive.any():
            scale = min(scale, float(np.min(self.control_bounds[positive, 1]/control[positive])))
        if negative.any():
            scale = min(scale, float(np.min(self.control_bounds[negative, 0]/control[negative])))
        return velocity*scale

    def refresh_rate_budget(self):
        rate = self.robot.chassis_ramp
        value = float(np.max(rate.acceleration/rate.jerk))
        if not math.isfinite(value) or value <= 0.:
            raise ValueError('native chassis speed requires finite positive acceleration/jerk budgets')
        self.unload_time_s = value
        self.provenance['acceleration_unload_time_s'] = value

    def _velocity_constraints(self, dt):
        if not np.isfinite(dt) or dt <= 0.:
            raise ValueError('native chassis speed dt must be finite and positive')
        self.refresh_rate_budget()
        rows = np.vstack((self.control_matrix, -self.control_matrix))
        bounds = np.r_[self.control_bounds[:, 1], -self.control_bounds[:, 0]]
        ratio = self.unload_time_s/dt
        previous = self.robot.chassis_ramp.velocity
        # Besides the actual speed, reserve room to unload acceleration. With
        # a=(v-v_previous)/dt, require v+T*a in the same convex wheel polytope.
        # A future acceleration a2=max(0,1-dt/T)*a respects every A/J bound;
        # its new speed and endpoint stay between the prior v and v+T*a.
        return (np.vstack((rows, (1.+ratio)*rows)),
                np.r_[bounds, bounds+ratio*(rows@previous)])

    def plan_velocity(self, configuration, dt, reference, *, stopped_axes=()):
        """Project the ramp's next request inside one shared feasible 3D set.

        Scaling after the ramp could violate its acceleration/jerk bounds.
        Instead, the small QP intersects their box with the wheel speed and
        acceleration-unloading constraints also used by the whole-body QP.
        """
        rows, bounds = self._velocity_constraints(dt)
        rate = self.robot.chassis_ramp
        desired = rate.approach_velocity(dt, self.project_velocity(reference))
        lower, upper = rate.bounds(dt)
        G = np.vstack((rows, np.eye(3), -np.eye(3)))
        h = np.r_[bounds, upper, -lower]
        try:
            stopped = tuple(stopped_axes)
        except TypeError as error:
            raise ValueError('stopped_axes must contain unique body-axis indices') from error
        if (len(set(stopped)) != len(stopped)
                or any(not isinstance(axis, (int, np.integer)) or isinstance(axis, (bool, np.bool_))
                       or axis not in (0, 1, 2) for axis in stopped)):
            raise ValueError('stopped_axes must contain unique body-axis indices')
        if stopped:
            # Use exactly the same global stop as ChassisStopTask. Freeze only
            # its requested axes, then fit the remaining axes in the coupled
            # wheel envelope. Do not independently scale a partial stop.
            stop_desired = rate.approach_velocity(dt, np.zeros(3))
            stop = self._solve_projection(G, h, stop_desired, dt)
            fixed = np.eye(3)[list(stopped)]
            G = np.vstack((G, fixed, -fixed))
            h = np.r_[h, stop[list(stopped)], -stop[list(stopped)]]
        return self._solve_projection(G, h, desired, dt)

    @staticmethod
    def _solve_projection(G, h, desired, dt):
        try:
            result = solve_qp(np.eye(3), -desired, G, h, solver='daqp', primal_tol=1e-9)
        except SolverError as error:
            raise RuntimeError('native chassis speed/rate projection solver failed') from error
        if (result is None or not np.isfinite(result).all()
                or np.max(G@result-h, initial=0.) > 1e-7):
            raise RuntimeError(f'native chassis speed/rate projection has no feasible velocity (dt={dt:.6g})')
        return result

    def compute_qp_inequalities(self, configuration, dt):
        rows, bounds = self._velocity_constraints(dt)
        to_body = self.robot.chassis_ramp.sdk_jacobian(configuration)
        return mink.Constraint(G=rows@to_body, h=dt*bounds)
