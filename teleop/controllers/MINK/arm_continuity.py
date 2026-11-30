"""Command history and acceleration bounds for last-command dual-arm IK."""
import numpy as np

ARM_COMMAND_ACCELERATION = 4.0  # Software defaults, not hardware specifications.
ARM_COMMAND_JERK = 80.0
ARM_TRACKING_RESPONSE_S = 0.08
ARM_COMMAND_POSITION_MARGIN = 0.01
ARM_LEAD_PLANNING_MARGIN = 0.02
ARM_MAX_CONTROL_STEP_S = 0.04
ARM_HOLD_POSITION_M = 0.001
ARM_HOLD_ROTATION_DEG = 0.5
ARM_HOLD_MIN_QUAT_DOT = np.cos(np.deg2rad(ARM_HOLD_ROTATION_DEG) / 2)


def arm_control_timestep(nominal_dt, elapsed_dt):
    """Use elapsed time for arm tracking, with bounded steps after a slow tick."""
    if not np.isfinite([nominal_dt, elapsed_dt]).all() or min(nominal_dt, elapsed_dt) <= 0:
        raise ValueError("arm control intervals must be finite and positive")
    return min(float(elapsed_dt), max(float(nominal_dt), ARM_MAX_CONTROL_STEP_S))


def _stopping_distance(velocity, acceleration):
    """Continuous S-curve braking distance from a nonnegative speed."""
    v = np.maximum(0., velocity)
    a = np.clip(acceleration, -ARM_COMMAND_ACCELERATION, ARM_COMMAND_ACCELERATION)
    jerk, maximum = ARM_COMMAND_JERK, ARM_COMMAND_ACCELERATION
    to_maximum = np.maximum(0., (a + maximum) / jerk)
    to_zero = (a + np.sqrt(np.maximum(0., a * a + 2 * jerk * v))) / jerk
    ramp = np.minimum(to_maximum, to_zero)
    distance = v * ramp + .5 * a * ramp**2 - jerk * ramp**3 / 6
    remaining = np.maximum(0., v + a * ramp - .5 * jerk * ramp**2)
    return np.maximum(0., distance + remaining**2 / (2 * maximum))


def _position_braking_cap(lower, upper, previous, distance, dt):
    """Largest next speed whose full jerk-limited stop fits before a boundary."""
    positive = upper > 0.
    low = np.maximum(0., lower)
    high = np.maximum(low, upper)
    def travel(candidate):
        acceleration = (candidate - previous) / dt
        # One additional held-velocity tick reserves discrete integration error.
        return 2 * dt * candidate + _stopping_distance(candidate, acceleration)
    needs_limit = positive & (travel(high) > distance)
    if not np.any(needs_limit):
        return upper.copy()
    feasible = travel(low) <= distance + 1e-12
    # Bisection is monotone in next speed and next acceleration.
    for _ in range(18):
        middle = .5 * (low + high)
        fits = travel(middle) <= distance
        low = np.where(fits, middle, low)
        high = np.where(fits, high, middle)
    # An unexpectedly moving feedback boundary can invalidate a previously
    # viable plan. Brake as strongly as the current dynamic box permits.
    cap = np.where(feasible, low, lower)
    return np.where(needs_limit, np.minimum(upper, cap), upper)


class ArmCommandPositionLimit:
    """Leave space for servo overshoot without changing measured-state limits."""

    def __init__(self, mink, model, qids, dofs):
        self.constraint = mink.Constraint
        self.qids = np.asarray(qids)
        axes = np.eye(model.nv)[dofs]
        self.projection = np.vstack((axes, -axes))
        joints = model.dof_jntid[dofs]
        ranges = model.jnt_range[joints]
        margin = np.minimum(ARM_COMMAND_POSITION_MARGIN, .05 * np.diff(ranges, axis=1)[:, 0])
        self.lower = ranges[:, 0] + margin
        self.upper = ranges[:, 1] - margin

    def compute_qp_inequalities(self, configuration, dt):
        current = configuration.q[self.qids]
        # A start already inside the buffer may hold or move inward; never snap.
        h = np.maximum(0., np.r_[self.upper - current, current - self.lower])
        return self.constraint(G=self.projection, h=h)


class ArmAccelerationBrakeLimit:
    """Keep the prepared acceleration box if balance requires a brake without jerk bounds."""

    def __init__(self, history):
        self.history = history

    def compute_qp_inequalities(self, configuration, dt):
        h = self.history
        return h.constraint(G=h.projection, h=dt * np.r_[h.brake_upper, -h.brake_lower])


class ArmCommandContinuity:
    """Constrain QP displacement; safety bounds take priority over smoothing."""

    def __init__(self, mink, nv, dofs, *, stop_groups=(), enforced=True):
        self.enforced = enforced
        self.stop_groups = tuple(np.asarray(group, dtype=int) for group in stop_groups)
        self.constraint = mink.Constraint
        self.dofs = np.asarray(dofs)
        self.axes = np.eye(nv)[self.dofs]
        self.projection = np.vstack((self.axes, -self.axes))
        self.acceleration_brake = ArmAccelerationBrakeLimit(self)
        self.reset()

    def reset(self):
        self.velocity = np.zeros(len(self.dofs))
        self.acceleration = np.zeros(len(self.dofs))
        self.jerk_relaxed = np.zeros(len(self.dofs), dtype=bool)
        self.acceleration_relaxed = np.zeros(len(self.dofs), dtype=bool)
        self.lower = self.upper = self.brake_lower = self.brake_upper = np.zeros(len(self.dofs))

    def stop_side(self, side):
        # A released clutch is a deliberate stop, not a tracking sample.
        ids = slice(side * 7, (side + 1) * 7)
        self.velocity[ids] = self.acceleration[ids] = 0.

    def prepare(self, configuration, dt, limits, held):
        n = len(self.dofs)
        lo, hi = np.full(n, -np.inf), np.full(n, np.inf)
        brake_lo, brake_hi = lo.copy(), hi.copy()
        dof_index = {int(d): i for i, d in enumerate(self.dofs)}
        for limit in limits:
            bound = limit.compute_qp_inequalities(configuration, dt)
            if bound.G is None:
                continue
            G = bound.G.toarray() if hasattr(bound.G, "toarray") else np.asarray(bound.G)
            for row, h in zip(G, bound.h):
                nz = np.flatnonzero(np.abs(row) > 1e-12)
                if len(nz) != 1 or int(nz[0]) not in dof_index:
                    continue
                dof = int(nz[0])
                i, a = dof_index[dof], row[dof]
                value = h / a / dt
                if a > 0:
                    hi[i] = min(hi[i], value)
                    if type(limit).__name__ != "VelocityLimit":
                        reserve = ARM_LEAD_PLANNING_MARGIN if type(limit).__name__ == "ArmReferenceLimit" else 0.
                        brake_hi[i] = min(brake_hi[i], max(0., value * dt - reserve))
                else:
                    lo[i] = max(lo[i], value)
                    if type(limit).__name__ != "VelocityLimit":
                        reserve = ARM_LEAD_PLANNING_MARGIN if type(limit).__name__ == "ArmReferenceLimit" else 0.
                        brake_lo[i] = max(brake_lo[i], min(0., value * dt + reserve))
        if not self.enforced:
            # Native mode keeps the model position/velocity box. Temporal
            # smoothness is an objective, without extra motor-speed or A/J caps.
            self.lower, self.upper = lo, hi
            self.brake_lower, self.brake_upper = lo.copy(), hi.copy()
            self.jerk_relaxed[:] = self.acceleration_relaxed[:] = False
            for side, is_held in enumerate(held):
                if is_held:
                    self.lower[side*7:(side+1)*7] = self.upper[side*7:(side+1)*7] = 0.
            return self
        accel, jerk = ARM_COMMAND_ACCELERATION, ARM_COMMAND_JERK
        accel_lo = np.maximum(lo, self.velocity - accel * dt)
        accel_hi = np.minimum(hi, self.velocity + accel * dt)
        self.acceleration_relaxed = accel_lo > accel_hi + 1e-12
        # Only a true position/speed/feedback-bound conflict can override
        # acceleration. An optional braking envelope must never cause a jump.
        nearest = np.clip(self.velocity, lo, hi)
        accel_lo = np.where(self.acceleration_relaxed, nearest, accel_lo)
        accel_hi = np.where(self.acceleration_relaxed, nearest, accel_hi)
        self.brake_lower, self.brake_upper = accel_lo, accel_hi
        low_accel = np.maximum(-accel, self.acceleration - jerk * dt)
        high_accel = np.minimum(accel, self.acceleration + jerk * dt)
        lower = np.maximum(accel_lo, self.velocity + low_accel * dt)
        upper = np.minimum(accel_hi, self.velocity + high_accel * dt)
        self.jerk_relaxed = lower > upper + 1e-12
        lower = np.where(self.jerk_relaxed, accel_lo, lower)
        upper = np.where(self.jerk_relaxed, accel_hi, upper)
        # First reserve acceleration ramp-down room at the velocity envelope.
        room_up = np.maximum(0., hi - self.velocity)
        room_down = np.maximum(0., self.velocity - lo)
        ramp_up = np.sqrt((jerk * dt)**2 + 2 * jerk * room_up) - jerk * dt
        ramp_down = np.sqrt((jerk * dt)**2 + 2 * jerk * room_down) - jerk * dt
        planned_lo = np.maximum(lower, self.velocity - ramp_down * dt)
        planned_hi = np.minimum(upper, self.velocity + ramp_up * dt)
        plan_feasible = planned_lo <= planned_hi + 1e-12
        lower = np.where(plan_feasible, planned_lo, lower)
        upper = np.where(plan_feasible, planned_hi, upper)
        # A velocity-only stopping formula brakes too late when acceleration
        # itself needs time to change. Include the complete jerk-limited stop.
        self.upper = _position_braking_cap(lower, upper, self.velocity, brake_hi, dt)
        self.lower = -_position_braking_cap(-self.upper, -lower, -self.velocity, -brake_lo, dt)
        # Remove floating-point inversions at an exactly active boundary.
        midpoint = .5 * (self.lower + self.upper)
        inverted = self.lower > self.upper
        self.lower = np.where(inverted, midpoint, self.lower)
        self.upper = np.where(inverted, midpoint, self.upper)
        for side, is_held in enumerate(held):
            if is_held:
                ids = slice(side * 7, (side + 1) * 7)
                self.lower[ids] = self.upper[ids] = 0.
        return self

    def stop_velocity(self, dt, joints):
        """Brake to rest inside the prepared per-joint acceleration/jerk box."""
        if not self.enforced:
            return np.clip(np.zeros_like(self.velocity[joints]), self.lower[joints], self.upper[joints])
        velocity = self.velocity[joints]
        sign = np.where(velocity != 0., np.sign(velocity),
                        np.where(self.acceleration[joints] < 0., -1., 1.))
        speed = velocity * sign
        lower, upper = self.lower[joints], self.upper[joints]
        low, high = np.where(sign > 0, lower, -upper), np.where(sign > 0, upper, -lower)
        step = ARM_COMMAND_JERK * dt

        def can_stop(next_speed):
            deceleration = (speed - next_speed) / dt
            ticks = np.maximum(0., np.ceil(deceleration / step) - 1.)
            reserve = dt * ticks * (deceleration - .5 * (ticks + 1.) * step)
            return next_speed >= reserve

        best = np.clip(0., low, high)
        required = ~can_stop(best) & (high > best)
        if required.any():
            lo, hi = best.copy(), high.copy()
            for _ in range(24):
                middle = (lo + hi) / 2.
                fits = can_stop(middle)
                lo = np.where(fits, lo, middle)
                hi = np.where(fits, middle, hi)
            best = np.where(required, hi, best)
        result = sign * best
        selected = np.arange(len(self.dofs))[joints]
        for group in self.stop_groups:
            if not np.isin(group, selected).all():
                continue
            ids = np.flatnonzero(np.isin(selected, group))
            # Parallel T1 waist pitch axes must decelerate together. Preserve
            # zero chest pitch rate where the existing A/J box permits it.
            # Only delay an independently planned stop: never brake a joint
            # faster than its already reserved jerk-limited stopping curve.
            lo, hi = lower[ids].copy(), upper[ids].copy()
            lo = np.where(sign[ids] > 0., np.maximum(lo, result[ids]), lo)
            hi = np.where(sign[ids] < 0., np.minimum(hi, result[ids]), hi)
            resting = (np.abs(velocity[ids]) < 1e-12) & (np.abs(self.acceleration[joints][ids]) < 1e-12)
            lo[resting] = hi[resting] = result[ids][resting]
            total = np.clip(0., lo.sum(), hi.sum())
            left, right = float(np.min(result[ids]-hi)), float(np.max(result[ids]-lo))
            for _ in range(48):
                middle = (left+right)/2.
                if np.clip(result[ids]-middle, lo, hi).sum() > total:
                    left = middle
                else:
                    right = middle
            result[ids] = np.clip(result[ids]-(left+right)/2., lo, hi)
        return result

    def compute_qp_inequalities(self, configuration, dt):
        return self.constraint(G=self.projection,
                               h=dt * np.r_[self.upper, -self.lower])

    def accept(self, velocity, dt):
        new = np.asarray(velocity)[self.dofs].copy()
        acceleration = (new - self.velocity) / dt
        if self.enforced:
            self.jerk_relaxed |= np.abs(acceleration - self.acceleration) > ARM_COMMAND_JERK * dt + 1e-6
        self.acceleration = acceleration
        self.velocity = new
