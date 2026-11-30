"""Command rate limits for the dynamic T1 base, in SDK chassis coordinates."""
import math
from pathlib import Path
import json

import mink
import numpy as np

from .balance import WHEELS, yaw_frame


class ChassisStopTask(mink.Task):
    """A zero-velocity request may need several admissible braking steps."""

    def __init__(self, rate, axes):
        super().__init__(np.zeros(len(axes)))
        self.rate, self.axes = rate, np.asarray(axes, dtype=int)
        self.error = np.zeros(len(axes))

    def prepare(self, dt):
        self.error[:] = -self.rate.stop_velocity(dt)[self.axes] * dt
        return self

    def compute_error(self, configuration):
        return self.error

    def compute_jacobian(self, configuration):
        return self.rate.sdk_jacobian(configuration)[self.axes]


class ChassisRateLimit(mink.Limit):
    """Hard finite-difference acceleration/jerk bounds on accepted SDK velocity.

    Reserve at most the configured contact inset for chassis-only ZMP travel.
    g*inset/height is a conservative linear acceleration budget; the full
    whole-body contact/wrench guard still checks each command independently.
    The gravity/CoM-height time scale sets the acceleration rise time. Yaw uses
    the wheelbase + track lever in the official omni wheel velocity mapping.
    These are model-derived command bounds, not motor ratings.
    """

    def __init__(self, robot):
        self.robot = robot
        self.body = robot.model.body('chassis_base').id
        self.reference = robot.mj.MjData(robot.model)
        source = Path(__file__).parent/'config/balance.json'
        self.inset = float(robot.balance.cfg['contact_margin_m'] if robot.balance else
                           json.loads(source.read_text())['contact_margin_m'])
        self.provenance = {}
        self.stop_all = ChassisStopTask(self, [0, 1, 2])
        self.stop_xy = ChassisStopTask(self, [0, 1])
        self.stop_yaw = ChassisStopTask(self, [2])
        self.reset(robot.configuration.q)

    def reset(self, q):
        """Set once from initial feedback; grip, B, and A do not reset rates."""
        r, d = self.robot, self.reference
        d.qpos[:] = q
        r.mj.mj_forward(r.model, d)
        floor = r.mj.mj_name2id(r.model, r.mj.mjtObj.mjOBJ_GEOM, 'floor')
        z = d.geom_xpos[floor, 2] if floor >= 0 else 0.
        height = float(d.subtree_com[self.body, 2]-z)
        gravity = float(-r.model.opt.gravity[2])
        hubs = np.array([r.model.body(name).pos[:2] for name in WHEELS])
        lever = float(np.max(np.sum(np.abs(hubs), axis=1)))
        if min(height, gravity, lever, self.inset) <= 0 or not np.isfinite([height, gravity, lever, self.inset]).all():
            raise ValueError('invalid chassis rate geometry')
        accel = gravity*self.inset/height
        rise = math.sqrt(height/gravity)
        self.acceleration = accel * np.array([1/math.sqrt(2), 1/math.sqrt(2), 1/lever])
        self.jerk = self.acceleration/rise
        self.velocity = np.zeros(3)
        self.last_acceleration = np.zeros(3)
        self.provenance.update({
            'axes': ['sdk_vx', 'sdk_vy', 'sdk_yaw'],
            'source': 'official MJCF inertial and wheel layout, initial pose, configured contact inset',
            'com_height_m': height, 'mass_kg': float(r.model.body_subtreemass[self.body]),
            'gravity_m_s2': gravity, 'chassis_zmp_budget_m': self.inset,
            'omni_yaw_lever_m': lever, 'rise_time_s': rise,
            'acceleration_limits_m_s2_rad_s2': self.acceleration.tolist(),
            'jerk_limits_m_s3_rad_s3': self.jerk.tolist(),
            'nominal_dt_semantics': 'differences of successive accepted commands at the controller period',
            'hardware_ratings': False,
        })

        native = getattr(self.robot, 'native_chassis_speed', None)
        if native is not None:
            native.refresh_rate_budget()

    def sdk_jacobian(self, configuration):
        r = self.robot
        rows = np.eye(r.model.nv)[r.base_dids]
        rotation = yaw_frame(r.model, configuration.data, self.body)
        rows[:2] = rotation[:2, :2].T @ rows[:2]
        return rows

    def bounds(self, dt):
        lower = np.maximum(-self.acceleration, self.last_acceleration-self.jerk*dt)
        upper = np.minimum(self.acceleration, self.last_acceleration+self.jerk*dt)
        return self.velocity+dt*lower, self.velocity+dt*upper

    def compute_qp_inequalities(self, configuration, dt):
        low, high = self.bounds(dt)
        rows = self.sdk_jacobian(configuration)
        return mink.Constraint(np.vstack((rows, -rows)), dt*np.r_[high, -low])

    def accept(self, configuration, velocity, dt):
        value = self.sdk_jacobian(configuration) @ velocity
        acceleration = (value-self.velocity)/dt
        # Remove only floating point tolerance from the history (never change a
        # command). DAQP residuals must not make the next interval empty.
        self.last_acceleration = np.clip(acceleration, -self.acceleration, self.acceleration)
        self.velocity = value

    def stop_velocity(self, dt):
        native = getattr(self.robot, "native_chassis_speed", None)
        if native is not None:
            return native.plan_velocity(self.robot.configuration, dt, np.zeros(3))
        return self.approach_velocity(dt, np.zeros(3))

    def approach_velocity(self, dt, reference):
        """Move toward a velocity reference without driving through it at full acceleration.

        Reserve enough velocity error for successive jerk-limited steps toward
        zero acceleration. If already too late, unwind at maximum jerk.
        """
        low, high = self.bounds(dt)
        low, high = low-reference, high-reference
        result = np.zeros(3)
        for i, v in enumerate(self.velocity-reference):
            sign = 1 if v >= 0. else -1
            lo, hi = (low[i], high[i]) if sign > 0 else (-high[i], -low[i])
            v = abs(v)
            step = self.jerk[i]*dt

            def fits(next_v):
                decel = (v-next_v)/dt
                n = max(0, math.ceil(decel/step)-1)
                reserve = dt*n*(decel-.5*(n+1)*step)
                return next_v >= reserve

            if fits(lo):
                chosen = lo
            elif not fits(hi):
                chosen = hi
            else:
                for _ in range(32):
                    mid = (lo+hi)/2
                    if fits(mid):
                        hi = mid
                    else:
                        lo = mid
                chosen = hi
            result[i] = sign*chosen
        return reference+result

    def stopped(self):
        return np.max(np.abs(self.velocity)) < 1e-5 and np.max(np.abs(self.last_acceleration)) < 1e-4

    def stop_timeout(self, dt):
        # Jerk can initially point away from zero. Include time to unwind it,
        # reach braking acceleration, then ramp braking back down.
        return float(np.max(np.abs(self.velocity)/self.acceleration +
                            4*self.acceleration/self.jerk) + 4*dt)
