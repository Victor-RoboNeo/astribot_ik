"""Fresh T1 pose tasks and closed-loop physics for staged training."""
import json
import math
from pathlib import Path

import mujoco
import numpy as np
import torch
from . import features as f

DT = 1 / 30
ARM = slice(7, 21)
ARM_J = slice(4, 18)
WAIST = slice(3, 5)
BASE = slice(0, 3)
PARTS = ('left_arm', 'right_arm')
BAND_RAD = np.array([.15, .30, .48, .68])
BASE_MODES = ('forward_backward', 'lateral', 'yaw', 'translation_and_yaw')
BASE_DISTANCE = np.array([[.075, .105], [.105, .150], [.150, .200], [.200, .260]])
BASE_TURN = np.array([[.13, .185], [.185, .260], [.260, .350], [.350, .465]])
BASE_SPEED = (.085, .18)  # m/s, rad/s; planar rate is a vector norm
BASE_ACCEL = (.095, .20)  # m/s², rad/s² for the commanded reference
SWEEP = np.array([1., 1., 1., .9, .95, .95, 1.1] * 2)
WARM_FAILURES = {'tipping', 'self_collision', 'nonsupport_ground_collision',
                 'nonfinite_simulation_state', 'actual_joint_position_limit'}
ANG_WEIGHT = .25
ARM_SOFT_LIMIT_RAD = .035


def configuration(root, physics_hz):
    manifest = json.loads((Path(root)/'configs/experiment.json').read_text())
    manifest['audit'] = dict(manifest['audit'], physics_dt=1/physics_hz)
    return manifest


def quaternion_exp(v):
    a = v.norm(dim=-1, keepdim=True)
    return torch.cat(((a/2).cos(), .5*v*torch.sinc(a/(2*math.pi))), dim=-1)


def wrap_angle(x):
    return torch.atan2(x.sin(), x.cos())


def planar_rotate(x, yaw):
    c, s = yaw.cos(), yaw.sin()
    return torch.stack((c*x[..., 0]-s*x[..., 1], s*x[..., 0]+c*x[..., 1]), dim=-1)


def base_delta(target, current):
    d = target-current
    return torch.cat((d[..., :2], wrap_angle(d[..., 2:3])), dim=-1)


def clip_norm(v, cap):
    return v*(cap/v.norm(dim=-1, keepdim=True).clamp_min(1e-9)).clamp_max(1.)


def initial_layout(a):
    expected = [f'policyik_base_{k}' for k in ('x', 'y', 'yaw')]
    expected += [f'astribot_torso_joint_{i}' for i in range(1, 5)]
    expected += [name for part in PARTS for name in a.manifest['parts'][part]['joint_names']]
    if a.names != expected or a.geometry.substeps < 2:
        raise RuntimeError('Unexpected full model coordinate order or physics rate')


class Targets:
    """Draw new initial/target configurations without original pools or weights."""

    def __init__(self, a):
        self.a, self.m = a, a.m
        self.d = mujoco.MjData(self.m)
        self.lo = np.array(a.joint_lo) + .06
        self.hi = np.array(a.joint_hi) - .06
        self.part = [a.manifest['parts'][name] for name in PARTS]
        self.ee = [self.m.body(s['ee_body']).id for s in self.part]
        self.parent = {self.m.body(s['parent_body']).id for s in self.part}.pop()
        if any(self.m.body(s['parent_body']).id != self.parent for s in self.part):
            raise ValueError('Expected a common moving chest frame')
        self.offset = np.array([s['ee_pos'] for s in self.part])
        self.qoff = np.array([s.get('ee_quat_wxyz', [1., 0., 0., 0.]) for s in self.part])
        self.aj = np.array([[self.m.joint(j).id for j in s['joint_names']] for s in self.part])
        self.rb = np.isin(self.m.geom_bodyid, list(a.geometry.robot_bodies))
        self.wb = np.isin(self.m.geom_bodyid, list(a.geometry.wheel_ancestor))
        self.margin = a.thresholds['support_margin_m']

    def _set(self, q, mobile=False):
        self.d.qpos[:] = self.a.geometry.home_q
        self.d.qpos[self.a.joint_qadr] = q[3:]
        if mobile:
            addr = self.a.geometry.qadr
            self.d.qpos[addr:addr+2] = q[:2]
            self.d.qpos[addr+3:addr+7] = [math.cos(q[2]/2), 0., 0., math.sin(q[2]/2)]

    def poses(self):
        d = self.d
        p, r = [], []
        for b, o, qr in zip(self.ee, self.offset, self.qoff):
            p.append(d.xpos[b] + d.xmat[b].reshape(3, 3)@o)
            out = np.empty(4)
            mujoco.mju_mulQuat(out, d.xquat[b], qr)
            r.append(out)
        return np.asarray(p), np.asarray(r)

    def _static_feasible(self, q, mobile=False):
        a, d, g = self.a, self.d, self.a.geometry
        self._set(q, mobile)
        mujoco.mj_fwdPosition(self.m, d)
        for c in d.contact:
            u, v = c.geom
            if c.dist < -a.thresholds['penetration_m'] and (
                (self.rb[u] and self.rb[v]) or (self.rb[u] != self.rb[v] and not (self.wb[u] or self.wb[v]))
            ):
                return False
        # Broad static prefilter only. Safety of realized trajectories is measured in Warp.
        wheelxy = d.xpos[g.wheels, :2]
        com = d.subtree_com[g.base, :2]
        if mobile:
            # The broad static check is in the chassis frame, even with a rotated start.
            c, s = math.cos(q[2]), math.sin(q[2])
            axes = np.array([[c, -s], [s, c]])
            wheelxy, com = (wheelxy-q[:2])@axes, (com-q[:2])@axes
        if (np.minimum(com-wheelxy.min(0), wheelxy.max(0)-com) < self.margin+.005).any():
            return False
        return True

    def tasks(self, n, seed, stage, *, max_band=3, waist_style='balanced'):
        rng = np.random.default_rng(seed)
        starts, goals, pp, rr, bands = [], [], [], [], []
        rejected = 0
        mobile = stage == 3
        num_bands = max_band+1
        strata = num_bands*len(BASE_MODES) if mobile else num_bands
        modes = []
        for cell in rng.permutation(np.arange(n) % strata):
            bucket, mode = cell % num_bands, cell // num_bands
            for _ in range(250):
                start = self.a.home.copy()
                # Sample different redundant arm postures and both goal directions.
                start[ARM] += rng.uniform(-.53, .53, 14)*SWEEP
                start[3:] = np.clip(start[3:], self.lo, self.hi)
                target = start.copy()
                if mobile:
                    start[:2] += rng.uniform(-.15, .15, 2)
                    start[2] += rng.uniform(-.45, .45)
                    target[BASE] = start[BASE]
                    if mode != 2:
                        heading = 0. if mode == 0 else math.pi/2 if mode == 1 else rng.uniform(-math.pi, math.pi)
                        heading += start[2]
                        distance = rng.uniform(*BASE_DISTANCE[bucket])*rng.choice((-1., 1.))
                        target[:2] += distance*np.array([math.cos(heading), math.sin(heading)])
                    if mode >= 2:
                        target[2] += rng.uniform(*BASE_TURN[bucket])*rng.choice((-1., 1.))
                target[ARM] += rng.uniform(-BAND_RAD[bucket], BAND_RAD[bucket], 14)*SWEEP
                if stage >= 2:
                    magnitude = rng.uniform(.08 + .02*bucket, .15 + .03*bucket, 2)
                    delta = magnitude*rng.choice((-1, 1), 2)
                    if waist_style == 'balanced':
                        # Opposing folds move the waist while keeping the trunk from
                        # starting with two unchecked, same-direction pitch demands.
                        delta[1] = -1.30*delta[0] + rng.uniform(-.035, .035)
                    elif waist_style != 'independent':
                        raise ValueError(f'Unknown waist task style {waist_style}')
                    target[WAIST] += delta
                target[3:] = np.clip(target[3:], self.lo, self.hi)
                if not all(self._static_feasible(q, mobile) for q in (start, (start+target)*.5, target)):
                    rejected += 1
                    continue
                pos, rot = self.poses()  # Last screened configuration was target.
                starts.append(start); goals.append(target); pp.append(pos); rr.append(rot); bands.append(bucket)
                if mobile:
                    modes.append(mode)
                break
            else:
                raise RuntimeError(f'Could not generate valid stage {stage} target in band {bucket}')
        result = dict(start=np.array(starts, np.float32), goal=np.array(goals, np.float32),
                      gp=np.array(pp, np.float32), gr=np.array(rr, np.float32),
                      band=np.array(bands, np.int64), rejected=rejected, seed=int(seed))
        if mobile:
            result['mode'] = np.array(modes, np.int64)
        return result

    def jacobians(self, n, seed, *, spread=1.):
        """TCP-frame Jacobians from fresh native FK for supervised initialization only."""
        rng = np.random.default_rng(seed)
        states = np.broadcast_to(self.a.home, (n, len(self.a.home))).copy()
        states[:, ARM] += rng.uniform(-spread, spread, (n, 14))*SWEEP
        states[:, 3:] = np.clip(states[:, 3:], self.lo, self.hi)
        result = np.empty((n, 2, 6, 7), dtype=np.float32)
        for i, q in enumerate(states):
            self._set(q)
            mujoco.mj_kinematics(self.m, self.d)
            points, rs = self.poses()
            for hand in range(2):
                ids = self.aj[hand]
                axes = self.d.xaxis[ids]
                offset = points[hand] - self.d.xanchor[ids]
                rot = np.empty(9)
                mujoco.mju_quat2Mat(rot, rs[hand])
                r = rot.reshape(3, 3)
                result[i, hand, :3] = (np.cross(axes, offset)@r).T
                result[i, hand, 3:] = (axes@r).T*ANG_WEIGHT
        arm_q = states[:, ARM].reshape(n, 2, 7) - self.a.home[ARM].reshape(1, 2, 7)
        return self.a.tensor(arm_q), self.a.tensor(result)


class World:
    def __init__(self, root, worlds, device, physics_hz=60):
        from policyik_parts.warp_audit import WarpAuditor
        from graph_native import enable_graph

        self.a = a = WarpAuditor(configuration(root, physics_hz), root, DT, worlds, device)
        initial_layout(a)
        self.n, self.device = worlds, a.device
        self.targets = Targets(a)
        self.ee = self.targets.ee
        self.parent = self.targets.parent
        self.xquat = a.wp.to_torch(a.dw.xquat)
        self.xanchor = a.wp.to_torch(a.dw.xanchor)
        self.offset = a.tensor(self.targets.offset)[None].expand(worlds, -1, -1)
        self.qoff = a.tensor(self.targets.qoff)[None].expand(worlds, -1, -1)
        self.lower, self.upper = a.tensor(a.joint_lo), a.tensor(a.joint_hi)
        self.home = a.home_compact_gpu
        self.reason_keys = None
        self.lock_drift = self.measured_drift = 0.
        self.failure_first = []
        self.record_rejections = False
        self.rejections = []
        self.waist_ids = [a.m.joint(name).id for name in a.names[WAIST]]
        # Graph preserves the full native Step+Forward and force sampling.
        enable_graph(a)

    def joints(self):
        a = self.a
        return a.views['qpos'][:, a.joint_qadr], a.views['qvel'][:, a.joint_dadr]

    def tcp(self):
        return f.compose_pose(self.a.views['xpos'][:, self.ee], self.xquat[:, self.ee], self.offset, self.qoff)

    def local(self, p, r):
        parentp = self.a.views['xpos'][:, self.parent, None].expand_as(p)
        parentr = self.xquat[:, self.parent, None].expand_as(r)
        return f.relative_pose(parentp, parentr, p, r)

    def reset(self, tasks, stage):
        a = self.a
        if len(tasks['start']) != self.n or stage not in (1, 2, 3):
            raise ValueError('Invalid batch or stage')
        self.stage = stage
        self.start = a.tensor(tasks['start'])
        self.goal = a.tensor(tasks['goal'])
        self.gp, self.gr = a.tensor(tasks['gp']), a.tensor(tasks['gr'])
        self.active = torch.zeros(21, dtype=torch.bool, device=self.device)
        self.active[ARM] = True
        if stage >= 2:
            self.active[WAIST] = True
        if stage == 3:
            self.active[BASE] = True
        if torch.any(self.start[:, ~self.active] != self.goal[:, ~self.active]):
            raise ValueError('A target changes a locked coordinate')
        self.lock_drift = self.measured_drift = 0.
        self.failure_first.clear()
        self.rejections.clear()
        self.alive = torch.ones(self.n, dtype=torch.bool, device=self.device)
        a._live = self.alive
        a.reset(self.start)
        self.ref = self.start.clone()
        self.delta = torch.zeros_like(self.ref)
        self.prev = self.ref.new_zeros(self.n, 2, 7)
        self.best = self.ref.new_zeros(self.n, 2)
        self.hist = self.best.clone()
        self.settling = True
        for _ in range(round(a.thresholds['initial_settle_s']/DT)):
            self._physics(self.ref, self.ref, self.delta)
        self.settling = False
        self.initial_safe = self.alive.clone()
        self.initial_q = self.joints()[0].clone()
        self.initial_base = self.base_state()[0] if stage == 3 else None
        self.initial_ep, self.initial_er = (x.clone() for x in self.errors()[:2])
        self.best = self.errors()[2]
        self.hist = self.best.clone()
        return self.observe()

    def _physics(self, before, after, change):
        a = self.a
        for j in range(1, a.geometry.substeps+1):
            ref = before + (after-before)*(j/a.geometry.substeps)
            controls = a.controls(ref, change/DT, base_reference=ref if self.stage == 3 else self.start)
            failures, metrics = a.checks(ref, a.physics_step())
            failures.update(controls)
            # Contacts need one finite impulse window at initialization.
            if self.settling and a.physics_ticks*a.m.opt.timestep < a.thresholds['contact_grace_s']:
                failures = {name: bad if name in WARM_FAILURES else torch.zeros_like(bad)
                            for name, bad in failures.items()}
            if self.reason_keys is None:
                self.reason_keys = tuple(failures)
            mask = torch.stack(tuple(failures.values()), dim=-1)
            bad = self.alive & mask.any(-1)
            reason = mask.int().argmax(-1)
            self.failure_first.append(torch.where(bad, reason+1, 0))
            if self.record_rejections and bool(bad.any()):
                columns = ('com_margin_m', 'zmp_margin_m', 'friction_margin_n',
                           'window_friction_margin_n', 'normal_force_n', 'tilt_rad')
                for i in bad.nonzero().flatten().tolist():
                    self.rejections.append(dict(world=i, reason=self.reason_keys[int(reason[i])],
                        time_s=float(a.physics_ticks*a.m.opt.timestep-a.thresholds['initial_settle_s']),
                        waist_target=(self.goal[i, WAIST]-self.start[i, WAIST]).tolist(),
                        waist_velocity=self.joints()[1][i, :2].tolist(),
                        **({'base_tracking_m': float(metrics['base_error_m'][i]),
                            'base_yaw_tracking_rad': float(metrics['base_yaw_error_rad'][i])}
                           if self.stage == 3 and bool(torch.isfinite(metrics['base_error_m'][i])) and
                           bool(torch.isfinite(metrics['base_yaw_error_rad'][i])) else {}),
                        **{name: (float(metrics[name][i]) if bool(torch.isfinite(metrics[name][i])) else None)
                           for name in columns}))
            self.alive = self.alive & ~bad
            a._live = self.alive
            a._reset_terminated(bad)

    def failure_report(self):
        ids = torch.stack(self.failure_first).amax(0).bincount(minlength=1+len(self.reason_keys)).tolist()
        return {key: count for key, count in zip(self.reason_keys, ids[1:]) if count}

    def errors(self):
        p, r = self.tcp()
        return f.task_error(p, r, self.gp, self.gr)[2:]

    def base_state(self):
        a, v = self.a, self.a.views
        g = a.geometry
        rot = v['xmat'][:, g.base]
        yaw = torch.atan2(rot[:, 1, 0], rot[:, 0, 0])
        pose = torch.cat((v['xpos'][:, g.base, :2], yaw[:, None]), dim=-1)
        linear = v['qvel'][:, g.dadr:g.dadr+2]
        # A MuJoCo free joint uses global translation and local angular velocity.
        wz = (rot[:, 2, :]*v['qvel'][:, g.dadr+3:g.dadr+6]).sum(-1, keepdim=True)
        return pose, torch.cat((linear, wz), dim=-1)

    def base_errors(self, current=None):
        if current is None:
            current = self.base_state()[0]
        d = base_delta(self.goal[:, BASE], current)
        return d[:, :2].norm(dim=-1), d[:, 2].abs()

    def base_compensated_goals(self, bq):
        # Undo the still outstanding goal-to-measured SE(2) displacement.
        yaw = wrap_angle(bq[:, 2]-self.goal[:, 2])
        zero = torch.zeros_like(yaw)
        turn = quaternion_exp(torch.stack((zero, zero, yaw), dim=-1))[:, None].expand_as(self.gr)
        xy = bq[:, None, :2] + planar_rotate(self.gp[:, :, :2]-self.goal[:, None, :2], yaw[:, None])
        return torch.cat((xy, self.gp[:, :, 2:]), dim=-1), f.quat_multiply(turn, self.gr)

    def projected_hand_goals(self, waist, pgoal=None, rgoal=None):
        # Apply the downstream hinge first so both rotations use the actual
        # measured axes; no idealized stationary chest frame during waist motion.
        v = self.a.views
        p, r = v['xpos'][:, self.parent].clone(), self.xquat[:, self.parent].clone()
        for column, j in reversed(list(enumerate(self.waist_ids))):
            anchor = self.xanchor[:, j]
            d = self.goal[:, WAIST][:, column] - waist[:, column]
            turn = quaternion_exp(v['xaxis'][:, j]*d[:, None])
            p = anchor + f.quat_apply(turn, p-anchor)
            r = f.quat_multiply(turn, r)
        pgoal = self.gp if pgoal is None else pgoal
        rgoal = self.gr if rgoal is None else rgoal
        return f.relative_pose(p[:, None].expand_as(pgoal), r[:, None].expand_as(rgoal), pgoal, rgoal)

    def observe(self):
        p, r = self.tcp()
        lp, lr = self.local(p, r)
        gp, gr = self.local(self.gp, self.gr)
        q, v = self.joints()
        lead_p, lead_r = self.projected_hand_goals(q[:, :2]) if self.stage >= 2 else (gp, gr)
        ob = dict(q=q[:, ARM_J].reshape(-1, 2, 7), v=v[:, ARM_J].reshape(-1, 2, 7),
                    rref=self.ref[:, ARM].reshape(-1, 2, 7).clone(), prev=self.prev.clone(),
                    p=lp, r=lr, gp=gp, gr=gr, lead_p=lead_p, lead_r=lead_r, best=self.hist.clone(),
                    wq=q[:, :2], wv=v[:, :2], wref=self.ref[:, WAIST].clone(), wg=self.goal[:, WAIST],
                    root=self.a.views['xmat'][:, self.a.geometry.base, :2, 2].clone())
        if self.stage == 3:
            bq, bv = self.base_state()
            bgp, bgr = self.base_compensated_goals(bq)
            blp, blr = self.projected_hand_goals(q[:, :2], bgp, bgr)
            bcp, bcr = self.local(bgp, bgr)
            ob.update(bq=bq, bv=bv, bg=self.goal[:, BASE], bref=self.ref[:, BASE].clone(),
                      bprev=self.delta[:, BASE]/DT, bcp=bcp, bcr=bcr, blp=blp, blr=blr)
        return ob

    def step(self, arm_delta, waist_delta, base_velocity=None, *, control_mask=None):
        a = self.a
        e0, r0, rho0 = self.errors()
        q0, v0 = self.joints()
        wd0 = (self.goal[:, WAIST]-q0[:, :2]).norm(dim=-1)
        before = self.ref
        change = torch.zeros_like(before)
        change[:, ARM] = arm_delta.flatten(1)
        margin = torch.full_like(self.lower, .003)
        if self.stage >= 2:
            change[:, WAIST] = waist_delta
            # The measured joints can coast beyond a command at the hard stop.
            # Give outward actions room to brake before native position limits.
            predicted = q0[:, ARM_J] + .065*v0[:, ARM_J]
            room = torch.where(change[:, ARM] > 0, self.upper[ARM_J]-predicted,
                               predicted-self.lower[ARM_J])
            change[:, ARM] *= ((room-ARM_SOFT_LIMIT_RAD)/.115).clamp(0, 1)
            margin[ARM_J] = ARM_SOFT_LIMIT_RAD
        accel = self.ref.new_tensor([0.]*3+[.00022]*4+[.009]*14)
        change = self.delta + (change-self.delta).clamp(-accel, accel)
        proposed = (before[:, 3:]+change[:, 3:]).clamp(self.lower+margin, self.upper-margin)
        # Prevent command windup against a native joint that has not caught up.
        proposed = proposed.clamp(q0-.17, q0+.17)
        bnext = before[:, BASE]
        if self.stage == 3:
            if base_velocity is None:
                raise ValueError('The mobile stage requires a base command')
            bp0, br0 = self.base_errors()
            speed = min(BASE_SPEED[0], a.thresholds['base_velocity_m_s'])
            yaw_speed = min(BASE_SPEED[1], a.thresholds['base_yaw_velocity_rad_s'])
            accel_xy = min(BASE_ACCEL[0], a.thresholds['base_acceleration_m_s2'])
            accel_yaw = min(BASE_ACCEL[1], a.thresholds['base_yaw_acceleration_rad_s2'])
            old_v = self.delta[:, BASE]/DT
            xy = clip_norm(base_velocity[:, :2], speed)
            yz = base_velocity[:, 2:3].clamp(-yaw_speed, yaw_speed)
            xy = old_v[:, :2] + clip_norm(xy-old_v[:, :2], DT*accel_xy)
            yz = old_v[:, 2:3] + (yz-old_v[:, 2:3]).clamp(-DT*accel_yaw, DT*accel_yaw)
            bnext = bnext + DT*torch.cat((xy, yz), dim=-1)
        elif base_velocity is not None:
            raise ValueError('The base is locked for this stage')
        proposed = torch.cat((bnext, proposed), dim=1)
        update = self.active & self.alive[:, None]
        if control_mask is not None:
            update = update & control_mask
        after = torch.where(update, proposed, before)
        self.lock_drift = max(self.lock_drift, float((after[:, ~self.active]-self.start[:, ~self.active]).abs().max()))
        self.delta = after-before
        self.ref = after
        was_live = self.alive.clone()
        self._physics(before, after, self.delta)
        q1 = self.joints()[0]
        inactive_joints = ~self.active[3:]
        if bool(self.alive.any()):
            self.measured_drift = max(self.measured_drift, float((q1[self.alive][:, inactive_joints]-
                self.start[self.alive, 3:][:, inactive_joints]).abs().max()))
        self.prev = self.delta[:, ARM].reshape(-1, 2, 7)/.04
        ep, er, rho = self.errors()
        old = e0/.01 + r0/math.radians(5)
        new = ep/.01 + er/math.radians(5)
        reward = (2*(torch.log1p(old)-torch.log1p(new)) + (-.24*new).exp()
                  + .35*(-rho/4).exp()).mean(1)
        reward += .35*((ep <= .01) & (er <= math.radians(2))).all(1)
        reward -= .015*(self.prev.square()).mean((1, 2))
        if self.stage >= 2:
            wd1 = (self.goal[:, WAIST]-q1[:, :2]).norm(dim=-1)
            reward += 1.2*(wd0-wd1)/.10 + .65*(-wd1/.04).exp()
        if self.stage == 3:
            bp1, br1 = self.base_errors()
            b0, b1 = bp0/.035+br0/.08, bp1/.035+br1/.08
            reward += 1.4*(torch.log1p(b0)-torch.log1p(b1)) + .65*(-b1).exp()
            reward -= .01*((self.delta[:, BASE]/DT).square()).sum(-1)
        self.hist = self.best
        self.best = torch.minimum(self.best, rho)
        failed = was_live & ~self.alive
        reward = torch.where(failed, -6., torch.where(was_live, reward, 0.))
        return self.observe(), reward, was_live, failed

    def jacobian_current(self):
        a = self.a
        ids = self.targets.aj.tolist()
        p, r = self.tcp()
        axis = torch.stack([a.views['xaxis'][:, j] for j in ids], 1)
        anchor = torch.stack([self.xanchor[:, j] for j in ids], 1)
        r_inv = f.quat_conjugate(r)[:, :, None].expand(-1, -1, 7, -1)
        jv = f.quat_apply(r_inv, torch.linalg.cross(axis, p[:, :, None]-anchor, dim=-1))
        jw = f.quat_apply(r_inv, axis)*ANG_WEIGHT
        return torch.cat((jv, jw), dim=-1).transpose(-1, -2)
