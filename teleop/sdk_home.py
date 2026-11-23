"""Return to the SDK's joint Home through the simulation's balanced brake solve."""

import numpy as np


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
        self.phase = 'braking'
        self.start = measured.copy()

    def target(self, measured, velocity, dt, chassis_stopped):
        if self.phase == 'braking':
            if not chassis_stopped:
                return self.start
            self.start = measured.copy()
            self.delta = self.goal - self.start[self.qids]
            # 1.875 is the peak derivative of the quintic blend on [0, 1].
            self.duration = max(2., 1.875 * np.max(np.abs(self.delta) / self.speed))
            self.elapsed = self.settled = 0.
            self.phase = 'returning'

        if self.phase == 'incomplete':
            return self.start

        current = measured[self.qids]
        if self.phase == 'returning':
            u = min(1., self.elapsed / self.duration)
            reference = self.start[self.qids] + (u**3 * (10. + u * (-15. + 6. * u))) * self.delta
            if u == 1.:
                close = (np.max(np.abs(self.goal - current)) <= .03 and
                         np.max(np.abs(velocity[self.dids])) <= .08)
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
        target[self.qids] += np.clip(reference - current, -self.speed * dt, self.speed * dt)
        return target
