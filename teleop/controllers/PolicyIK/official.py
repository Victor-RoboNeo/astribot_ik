"""Bridge the trained policy to official T1 MuJoCo feedback and SDK commands."""
import math
import time
from types import SimpleNamespace

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
import torch

from teleop.sdk_backend import rot2
from teleop.simulation_state import BalanceFault, WHEELS

from . import features as f
from .world import ARM, BASE, BASE_ACCEL, BASE_SPEED, DT, WAIST, Targets, World
from .wrist_policy import KIND, WristOnlyController


def tensor(x, dtype=torch.float32):
    return torch.as_tensor(x, dtype=dtype, device='cpu')


def cap_norm(x, cap):
    return x * min(1., cap / max(1e-9, np.linalg.norm(x)))


def compact_base(data, body):
    r = data.xmat[body].reshape(3, 3)
    return np.r_[data.xpos[body, :2], math.atan2(r[1, 0], r[0, 0])]


def tool_pose(data, sites):
    return np.c_[data.site_xpos[sites], Rotation.from_matrix(data.site_xmat[sites].reshape(-1, 3, 3)).as_quat()]


def error_tools(target, actual):
    p = np.linalg.norm(target[..., :3] - actual[..., :3], axis=-1)
    dots = np.abs(np.sum(target[..., 3:] * actual[..., 3:], axis=-1))
    return p * 1000, np.degrees(2*np.arccos(np.clip(dots, 0., 1.)))


class OfficialWorld(World):
    """Use the trained observation/reference updates over official SDK feedback."""

    def __init__(self, r, snapshot, manifest, *, apply_command=None):
        self.robot, self.apply_command = r, apply_command
        self.command = None
        self.n, self.device, self.stage, self.settling = 1, torch.device('cpu'), 3, False
        self.data = mujoco.MjData(r.model)
        self.sites = [r.model.site('arm_'+side+'_tool').id for side in ('left', 'right')]
        body = r.model.body('chassis_base').id
        robot_bodies = {body}
        for i in range(body+1, r.model.nbody):
            if r.model.body_parentid[i] in robot_bodies:
                robot_bodies.add(i)
        wheels = [r.model.body(name).id for name in WHEELS]
        wheel_ancestor = {k:k for k in wheels}
        for i in range(body+1, r.model.nbody):
            j = int(r.model.body_parentid[i])
            if j in wheel_ancestor:
                wheel_ancestor[i] = wheel_ancestor[j]
        jnames = r.torso_joint_names+r.joint_names
        qadr = np.r_[r.torso_qids, r.qids]
        dadr = np.r_[r.torso_dids, r.dids]
        lo, hi = r.model.jnt_range[[r.model.joint(n).id for n in jnames]].T
        geom = SimpleNamespace(base=body, qadr=r.base_qadr, dadr=r.base_dadr, robot_bodies=robot_bodies,
                               wheel_ancestor=wheel_ancestor, wheels=wheels, home_q=r.model.qpos0.copy())
        home = np.r_[[0., 0., 0.], [manifest['home'][n] for n in jnames]]
        audit = dict(base_velocity_m_s=.3, base_yaw_velocity_rad_s=.5, base_acceleration_m_s2=.6,
                     base_yaw_acceleration_rad_s2=1., penetration_m=.003)
        audit.update(manifest.get('balance', {}))
        audit.update(manifest.get('audit', {}).get('thresholds', {}))
        self.a = SimpleNamespace(m=r.model, geometry=geom, manifest=manifest, thresholds=audit, home=home,
                                 names=['x','y','yaw']+jnames, joint_qadr=qadr, joint_dadr=dadr,
                                 joint_lo=lo, joint_hi=hi, tensor=tensor)
        self.targets = Targets(self.a)
        self.ee, self.parent = self.targets.ee, self.targets.parent
        self.waist_ids = [r.model.joint(n).id for n in jnames[:2]]
        self.offset, self.qoff = tensor(self.targets.offset)[None], tensor(self.targets.qoff)[None]
        self.lower, self.upper, self.home = tensor(lo), tensor(hi), tensor(home)
        self.active = torch.ones(21, dtype=torch.bool)
        self.active[5:7] = False  # The trained T1 policy always locks torso joints 3 and 4.
        self.alive = torch.ones(1, dtype=torch.bool)
        self.lock_drift = self.measured_drift = 0.
        self.last_base_vel = np.zeros(3)
        self.command_fraction, self.command_counts = 1., dict(full=0, reduced=0, refused=0)
        self.refresh(snapshot)
        geom.home_q[:] = self.data.qpos
        self.start = self.ref = tensor(np.r_[compact_base(self.data, body), home[3:]])[None]
        self.goal = self.ref.clone()
        self.delta = torch.zeros_like(self.ref)
        self.prev = torch.zeros((1, 2, 7))
        self.gp, self.gr = self.tcp()
        self.hist = self.best = self.errors()[2]
        wrist_position, wrist_rotation = self.wrists()
        tool = self.tool()
        wt, wr = f.relative_pose(wrist_position, wrist_rotation, tensor(tool[:, :3])[None],
                                 tensor(tool[:, [6, 3, 4, 5]])[None])
        self.wrist_to_tool = wt, wr

    def wrists(self):
        return self.a.views['xpos'][:, self.ee], self.xquat[:, self.ee]

    def tool(self):
        return tool_pose(self.data, self.sites)

    def tool_to_wrist(self, tool):
        p, r = tensor(tool[:, :3])[None], tensor(tool[:, [6, 3, 4, 5]])[None]
        wt, wr = self.wrist_to_tool
        wrist_r = f.quat_multiply(r, f.quat_conjugate(wr))
        wrist_p = p - f.quat_apply(wrist_r, wt)
        return wrist_p, wrist_r

    def wrist_to_sdk_tool(self, wrist):
        p, r = tensor(wrist[:, :3])[None], tensor(wrist[:, 3:])[None]
        wt, wr = self.wrist_to_tool
        tool_p, tool_r = f.compose_pose(p, r, wt, wr)
        return np.c_[tool_p[0].numpy(), tool_r[0][:, [1, 2, 3, 0]].numpy()]

    def refresh(self, snap):
        self.snapshot = snap
        if set(snap['support_wheels']) != set(WHEELS):
            raise BalanceFault(f"wheel support lost: {snap['support_wheels']}")
        d, a = self.data, self.a
        d.qpos[:], d.qvel[:] = snap['qpos'], snap['qvel']
        mujoco.mj_forward(a.m, d)
        self.robot.balance.set_measured(d.qpos, d.qvel, snap['support_world'], snap['ground_z'])
        self.margin = self.robot.balance.diagnostics['measured_margin_m']
        self.tilt = self.robot.balance.diagnostics['tilt_rad']
        bad = (d.qpos[a.joint_qadr] < a.joint_lo-.003) | (d.qpos[a.joint_qadr] > a.joint_hi+.003)
        # Official feedback tolerates physical-stop deflection; record it for diagnosis.
        self.joint_limit_feedback = int(bad.sum())
        self.xquat, self.xanchor = tensor(d.xquat)[None], tensor(d.xanchor)[None]
        a.views = {k:tensor(getattr(d, k))[None] for k in ('qpos','qvel','xpos','xaxis')}
        a.views['xmat'] = tensor(d.xmat.reshape(-1,3,3))[None]

    def chassis_mapping(self):
        control = self.snapshot.get('chassis_control') or {}
        gain, lead = float(control.get('vel_scale', 0.)), float(control.get('command_position_lead_s', -1.))
        accumulator = np.asarray(self.snapshot['chassis_sdk_position'], dtype=float)
        if (gain != 3.0 or any(control[k] != 0 for k in ('vel_ff_scale', 'kd', 'pos_deadband', 'yaw_deadband'))
                or not np.isfinite(lead) or not 0 <= lead < 1/gain
                or accumulator.shape != (3,) or not np.isfinite(accumulator).all()):
            raise RuntimeError(f'Incompatible T1 simulator chassis profile: {control}')
        return gain, lead, accumulator

    def _slew_base(self, requested):
        v = np.r_[cap_norm(requested[:2], BASE_SPEED[0]), np.clip(requested[2], -BASE_SPEED[1], BASE_SPEED[1])]
        dv = v - self.last_base_vel
        return self.last_base_vel + np.r_[cap_norm(dv[:2], DT*BASE_ACCEL[0]),
                                         np.clip(dv[2], -DT*BASE_ACCEL[1], DT*BASE_ACCEL[1])]

    def _physics(self, before, after, change):
        gain, _, _ = self.chassis_mapping()
        e = after[0, BASE].numpy() - compact_base(self.data, self.a.geometry.base)
        e[2] = math.atan2(math.sin(e[2]), math.cos(e[2]))
        self._prepare_command(before, change, self._slew_base(gain * e), braking=False)

    def brake(self, hold_q):
        """Decelerate the chassis and converge to a fixed posture on grip release/B."""
        before = self.ref.clone()
        before[:, BASE] = tensor(compact_base(self.data, self.a.geometry.base))
        target = self.data.qpos if hold_q is None else hold_q
        qref = before[:, 3:]
        limits = tensor([self.robot.joint_velocity_limits[n] for n in self.a.names[3:]])
        desired = (tensor(target[self.a.joint_qadr]) - qref).clamp(-DT*limits, DT*limits)
        accel = tensor([.00022]*4 + [.009]*14)
        prev = self.delta[:, 3:]
        dq = (prev + (desired-prev).clamp(-accel, accel)).clamp(-DT*limits, DT*limits)
        after = before.clone()
        bounded = (qref+dq).clamp(self.lower+.003, self.upper-.003)
        after[:, 3:] = torch.where(self.active[3:], bounded, qref)
        self.delta, self.ref = after-before, after
        self._prepare_command(before, self.delta, self._slew_base(np.zeros(3)), braking=True)
        self.goal = self.ref.clone()
        self.prev = self.delta[:, ARM].reshape(-1, 2, 7)/.04

    def _prepare_command(self, before, change, vbase, *, braking):
        a, d = self.a, self.data
        gain, lead, accumulator = self.chassis_mapping()
        base = compact_base(d, a.geometry.base)
        q0, dq = before[0, 3:].numpy().copy(), change[0, 3:].numpy().copy()
        full = np.zeros(a.m.nv)
        good = False
        self.command = None
        for fraction in (1., .5, .25, 0.):
            base_v = vbase*fraction
            qd = dq*fraction/DT
            full[a.joint_dadr] = qd
            full[self.robot.base_dids] = base_v
            q_candidate = d.qpos.copy()
            mujoco.mj_integratePos(a.m, q_candidate, full, DT)
            good, guard = self.robot.balance.validate(q_candidate, full, DT)
            if good:
                break
        self.command_fraction = fraction if good else 0.
        if not good:
            self.command_counts['refused'] += 1
            self.alive[:] = False
            raise BalanceFault(f'official balance rejected PolicyIK and zero-motion command: {guard}')
        self.robot.balance.diagnostics.update(guard, braking=braking)
        self.command_counts['full' if fraction == 1. else 'reduced'] += 1
        if fraction < 1.:
            self.delta.mul_(fraction)
            self.ref.copy_(before + self.delta)
        q = q0+dq*fraction
        sdk_v = np.r_[rot2(base[2]).T@base_v[:2], base_v[2]]
        sdk_base = accumulator + (1./gain-lead)*sdk_v
        self.command = ([q[4:11], q[11:18], q[:4], sdk_base],
                        [qd[4:11], qd[11:18], qd[:4], sdk_v])
        self.last_base_vel = base_v
        if self.apply_command is not None:
            self.apply_command(*self.command)


class StreamingWristController(WristOnlyController):
    """Keep references and motion history while replacing the two moving targets."""

    def __init__(self, world, policy, replan_s, *, max_tier=len(KIND)-1, chunk=None):
        super().__init__(world, policy)
        self.max_tier = max_tier
        self.chunk = chunk
        self.preferred = False
        self.chunk_velocity = np.zeros(3)
        self.chunk_confidence = np.zeros(2)
        self.tick = 0
        self.tier = -1
        self.interval = replan_s
        self.last_plan_t = -math.inf
        self.last_goal = self.last_check = None
        self.plan_ms = []

    def follow(self, now, tool, *, wrist=None):
        w = self.world
        if wrist is None:
            self.position, self.rotation = w.tool_to_wrist(tool)
        else:
            self.position, self.rotation = self._wrist_targets(wrist[None, :, :3], wrist[None, :, 3:])
        if self.chunk is not None:
            anchor = self.position + f.quat_apply(self.rotation,w.wrist_to_tool[0])
            self.chunk_velocity, self.chunk_confidence = self.chunk.update(
                now,self.position[0].numpy(),w.base_state()[0][0].numpy(),anchors=anchor[0].numpy())
        moving = bool(self.chunk_velocity.any())
        w.gp, w.gr = self.tcp_targets(self.position, self.rotation)
        if self.last_goal is None:
            w.best = w.hist = w.errors()[2]
        else:
            motion_p, motion_r = error_tools(tool, self.last_goal)
            if motion_p.max() > .5 or motion_r.max() > .25:
                w.best = w.hist = w.errors()[2]
        self.last_goal = tool
        due = self.last_check is None
        if not due and now-self.last_plan_t >= self.interval-1e-6:
            dp, dr = error_tools(tool, self.last_check)
            due = moving or self.preferred or self.tier < 0 or dp.max() > 2. or dr.max() > .6
        if due:
            start = time.monotonic()
            measured = torch.cat((w.base_state()[0],w.joints()[0]),dim=-1).double().numpy()
            gp, gr = w.gp.double().numpy(), w.gr.double().numpy()
            alloc = None
            if moving:
                waypoint = w.ref[0, BASE].double().numpy() + .67*self.chunk_velocity
                alloc = self.allocator.allocate_preferred(measured[0],gp[0],gr[0],waypoint)
            self.preferred = alloc is not None
            if alloc is None:
                alloc = self.allocator.allocate(measured,gp,gr,np.ones(1,bool),max_tier=self.max_tier)
            self.plan_ms.append((time.monotonic()-start)*1000)
            self.allocation, self.tier = alloc, int(alloc.kind[0])
            self.last_check, self.last_plan_t = tool, now
            w.goal = w.ref.clone()
            if self.tier == 2:
                w.goal[:, BASE] = tensor(alloc.base)
            if self.tier >= 1:
                w.goal[:, WAIST] = tensor(alloc.waist)
            self.control_mask = torch.zeros_like(w.ref, dtype=torch.bool)
            self.control_mask[:, ARM] = self.tier >= 0
            self.control_mask[:, WAIST] = self.tier >= 1
            self.control_mask[:, BASE] = self.tier == 2
            self.routes = [] if self.tier < 0 else [(self.tier, torch.zeros(1,dtype=torch.long))]
        self.observation = w.observe()
        if self.preferred:
            self.observation['live_chassis_tracking'] = w.ref.new_ones(w.n)
        self.step()
        return self.tier
