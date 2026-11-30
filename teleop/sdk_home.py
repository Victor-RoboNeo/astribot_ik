"""Rate-limited return to the SDK Home for coordinated and dual-arm MINK."""

import numpy as np


def _duration(delta, speed):
    # 1.875 is the peak derivative of the quintic blend on [0, 1].
    return max(2., 1.875 * np.max(np.abs(delta) / speed))


def _blend(u):
    return u**3 * (10. + u * (-15. + 6. * u))


class SDKHomeReturn:
    PHASES = ('idle', 'braking', 'returning', 'home', 'incomplete')

    def __init__(self, robot, joint_positions):
        joints = []
        for name in robot.controlled_joint_names:
            j = robot.model.joint(name)
            if j.dofadr[0] not in robot.frozen:
                joints.append((name, j))
        self.qids = np.array([j.qposadr[0] for _, j in joints], dtype=int)
        self.dids = np.array([j.dofadr[0] for _, j in joints], dtype=int)
        self.goal = np.array([joint_positions[n] for n, _ in joints])
        # This is a return speed, not an override of the native limits. Use
        # the same velocity limits as the IK and leave room for tracking lag.
        self.speed = .25 * np.array([robot.joint_velocity_limits[n] for n, _ in joints])
        for goal, (name, j) in zip(self.goal, joints):
            if not np.isfinite(goal) or (robot.model.jnt_limited[j.id] and not
                                       j.range[0] <= goal <= j.range[1]):
                raise ValueError(f'SDK Home outside joint limits: {name}={goal}')
        self.clear()

    @property
    def in_progress(self):
        return self.phase in ('braking', 'returning')

    def clear(self):
        self.phase = 'idle'

    def request(self, measured):
        if self.in_progress or self.phase == 'home':
            return False
        self.phase = 'braking'
        self.start = measured.copy()
        return True

    def target(self, measured, velocity, dt, chassis_stopped, *, command_q=None):
        # In continuous MINK the brake QP is seeded with the last accepted
        # command. Build its joint target from that same state; feeding back a
        # one-step measured target makes physical lag consume the return step.
        origin = measured if command_q is None else command_q
        if self.phase == 'braking':
            if not chassis_stopped:
                return self.start
            self.start = origin.copy()
            self.delta = self.goal - self.start[self.qids]
            self.duration = _duration(self.delta, self.speed)
            self.elapsed = self.settled = 0.
            self.phase = 'returning'

        if self.phase == 'incomplete':
            return self.start

        current = measured[self.qids]
        if self.phase == 'returning':
            u = min(1., self.elapsed / self.duration)
            reference = self.start[self.qids] + _blend(u) * self.delta
            if u == 1.:
                close = (np.max(np.abs(self.goal - current)) <= .03 and
                         np.max(np.abs(velocity[self.dids])) <= .08)
                if command_q is not None:
                    close = close and np.max(np.abs(self.goal - origin[self.qids])) <= .01
                self.settled = self.settled + dt if close else 0.
                if self.settled >= .2:
                    self.phase = 'home'
                elif self.elapsed >= self.duration + 6.:
                    # The verified solver can reject progress. Keep the stop
                    # instead of forcing the target or locking out A forever.
                    self.phase = 'incomplete'
                    self.start = measured.copy()
                    return self.start
            self.elapsed += dt
        else:
            reference = self.goal

        target = measured.copy()
        error = reference - origin[self.qids]
        if command_q is not None:
            # Ease the command toward the ramp so continuity limits can bring
            # it to rest without repeatedly crossing Home at full return speed.
            error *= -np.expm1(-dt / .12)
        target[self.qids] = origin[self.qids] + np.clip(error, -self.speed * dt, self.speed * dt)
        return target


class SDKArmHomeReturn(SDKHomeReturn):
    """Freeze the last target, then return both arms without relatching feedback."""

    def __init__(self, robot, joint_positions, lower, upper, velocity):
        if robot.with_torso or robot.with_base:
            raise ValueError('Dual-arm Home cannot command the torso or chassis')
        super().__init__(robot, joint_positions)
        lower, upper, velocity = map(np.concatenate, (lower, upper, velocity))
        model_limits = np.array([robot.model.joint(n).range for n in robot.joint_names])
        self.lower = np.maximum(lower, model_limits[:, 0])
        self.upper = np.minimum(upper, model_limits[:, 1])
        self.speed = np.minimum(self.speed, .25 * velocity)
        if not all(np.isfinite(v).all() for v in (lower, upper, velocity, self.speed)) or (
                np.any(self.lower >= self.upper) or np.any(self.speed <= 0)):
            raise ValueError('Invalid SDK joint limits for dual-arm Home')
        outside = np.flatnonzero((self.goal < self.lower) | (self.goal > self.upper))
        if outside.size:
            raise ValueError(f'SDK Home outside live arm limits: {robot.joint_names[outside[0]]}')

    def request(self, last_target):
        if self.in_progress or self.phase == 'home':
            return False
        self.start = np.clip(last_target, self.lower, self.upper)
        self.command = self.start.copy()
        self.phase = 'braking'
        self.waited = self.settled = self.elapsed = 0.
        return True

    def arm_target(self, measured, velocity, dt):
        before = self.command
        error = np.max(np.abs(before - measured))
        stopped = np.max(np.abs(velocity)) <= .08
        if self.phase == 'braking':
            self.settled = self.settled + dt if stopped and error <= .05 else 0.
            self.waited += dt
            if self.settled >= .2:
                self.delta = self.goal - self.start
                self.duration = _duration(self.delta, self.speed)
                self.phase = 'returning'
                self.waited = self.settled = 0.
            elif self.waited >= 2.:
                self.phase = 'incomplete'
        elif self.phase == 'returning':
            if self.elapsed < self.duration and error <= .05:
                self.elapsed = min(self.duration, self.elapsed + dt)
                self.command = (self.goal.copy() if self.elapsed == self.duration else
                                self.start + _blend(self.elapsed / self.duration) * self.delta)
                self.waited = 0.
            else:
                at_goal = self.elapsed >= self.duration
                self.settled = self.settled + dt if at_goal and stopped and error <= .03 else 0.
                self.waited += dt
                if self.settled >= .2:
                    self.phase = 'home'
                elif self.waited >= (6. if at_goal else 2.):
                    self.phase = 'incomplete'
        # Never integrate measured tracking error into the commanded position.
        return self.command.copy(), (self.command - before) / dt
