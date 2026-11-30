"""Two world-frame wrist poses in; safe whole-body skill commands out."""
from dataclasses import dataclass
import math

import mujoco
import numpy as np
import torch
from scipy.optimize import least_squares

from . import features as f
from .world import ARM, ARM_SOFT_LIMIT_RAD, BASE, DT, WAIST, SWEEP

KIND = ('arms', 'waist_arms', 'base_waist_arms')
TORSO_RATIO = 1.30
MAX_SHIFT, MAX_TURN = .26, .465
STARTUP_RAMP_S = .40


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


@dataclass
class Allocation:
    base: np.ndarray
    waist: np.ndarray
    kind: np.ndarray
    # The witness is only used for geometric auditing and future training labels.
    witness: np.ndarray

    @property
    def valid(self):
        return self.kind >= 0


class WristAllocator:
    """Solve for internal support goals with increasingly many degrees of freedom."""

    def __init__(self, targets):
        self.targets = targets
        self.m, self.d = targets.m, targets.d
        a = targets.a
        g = a.geometry
        self.dofs = np.r_[[g.dadr, g.dadr+1, g.dadr+5], a.joint_dadr]
        self.lo, self.hi = np.asarray(a.joint_lo), np.asarray(a.joint_hi)
        weights = np.zeros(21)
        weights[BASE] = [.042, .042, .019]
        weights[WAIST] = .013
        weights[ARM] = .004
        self.weights = weights
        self.jp = np.empty((3, self.m.nv))
        self.jr = np.empty_like(self.jp)

    def _coordinates(self, q, tier):
        # Remain inside the learned arm and waist motion envelopes.
        eyes = np.eye(len(q))
        arm_lo = np.maximum(self.lo[4:]+ARM_SOFT_LIMIT_RAD, q[ARM]-.80*SWEEP)-q[ARM]
        arm_hi = np.minimum(self.hi[4:]-ARM_SOFT_LIMIT_RAD, q[ARM]+.80*SWEEP)-q[ARM]
        axes = eyes[ARM].T
        lo, hi = arm_lo.tolist(), arm_hi.tolist()
        if tier >= 1:
            w1, w2 = q[WAIST]
            low = max(-.24, self.lo[0]+.05-w1, (w2-(self.hi[1]-.05))/TORSO_RATIO)
            high = min(.24, self.hi[0]-.05-w1, (w2-(self.lo[1]+.05))/TORSO_RATIO)
            if low < high-1e-5:
                axes = np.column_stack((axes, eyes[3]-TORSO_RATIO*eyes[4]))
                lo.append(low)
                hi.append(high)
        if tier >= 2:
            axes = np.column_stack((axes, eyes[BASE].T))
            lo.extend([-MAX_SHIFT, -MAX_SHIFT, -MAX_TURN])
            hi.extend([MAX_SHIFT, MAX_SHIFT, MAX_TURN])
        return axes, np.asarray(lo), np.asarray(hi)

    def _optimize(self, start, gp, gr, axes, lo, hi, warm=None):
        xcache, cache = None, None
        weight_jac = self.weights[:, None]*axes

        def calc(x):
            nonlocal xcache, cache
            if xcache is not None and np.array_equal(xcache, x):
                return cache
            delta = axes@x
            q = start+delta
            self.targets._set(q, mobile=True)
            mujoco.mj_kinematics(self.m, self.d)
            mujoco.mj_comPos(self.m, self.d)
            pos, rot = self.targets.poses()
            err, jac = [], []
            for i, body in enumerate(self.targets.ee):
                r = rot[i] if rot[i]@gr[i] >= 0. else -rot[i]
                mujoco.mj_jac(self.m, self.d, self.jp, self.jr, pos[i], body)
                rot_jac = .5*np.vstack((-r[1:], r[0]*np.eye(3)-skew(r[1:])))
                err.extend([pos[i]-gp[i], .5*(r-gr[i])])
                jac.extend([self.jp[:, self.dofs]@axes, .5*rot_jac@self.jr[:, self.dofs]@axes])
            err.append(self.weights*delta)
            jac.append(weight_jac)
            length = np.linalg.norm(delta[:2])
            err.append(np.array([.8*max(0., length-MAX_SHIFT)]))
            jac.append(.8*(delta[None, :2]@axes[:2])/length if length > MAX_SHIFT else np.zeros((1, len(x))))
            xcache, cache = x.copy(), (np.concatenate(err), np.vstack(jac))
            return cache

        x0 = np.zeros(len(lo)) if warm is None else np.linalg.lstsq(axes, warm-start, rcond=None)[0]
        fit = least_squares(lambda x: calc(x)[0], x0.clip(lo+1e-8, hi-1e-8),
                           jac=lambda x: calc(x)[1], bounds=(lo, hi), max_nfev=50,
                           xtol=1e-6, ftol=1e-6, gtol=1e-8)
        return start+axes@fit.x

    def _reachable(self, q, start, pos, rot):
        self.targets._set(q, mobile=True)
        mujoco.mj_kinematics(self.m, self.d)
        qp, qr = self.targets.poses()
        ae = 2*np.arccos(np.abs((rot*qr).sum(1)).clip(0., 1.))
        return (np.linalg.norm(qp-pos, axis=1).max() <= .002 and ae.max() <= math.radians(.45) and
                np.linalg.norm(q[:2]-start[:2]) <= MAX_SHIFT+.001 and
                all(self.targets._static_feasible(sample, mobile=True) for sample in ((q+start)*.5, q)))

    def allocate(self, measured, tcp_position, tcp_rotation, enabled, *, max_tier=len(KIND)-1):
        witness = measured.copy()
        kinds = np.full(len(measured), -1, dtype=np.int64)
        for i in np.flatnonzero(enabled):
            start, gp, gr = measured[i], tcp_position[i], tcp_rotation[i]
            warm = None
            for tier in range(max_tier+1):
                axes, lo, hi = self._coordinates(start, tier)
                fit = self._optimize(start, gp, gr, axes, lo, hi, warm)
                if self._reachable(fit, start, gp, gr):
                    witness[i], kinds[i] = fit, tier
                    break
                warm = fit
        return Allocation(witness[:, BASE].copy(), witness[:, WAIST].copy(), kinds, witness)

    def allocate_preferred(self, start, gp, gr, preferred_base):
        """Try a short chassis waypoint while keeping the two input wrist goals fixed."""
        db = preferred_base-start[BASE]
        db[2] = math.atan2(math.sin(db[2]), math.cos(db[2]))
        db[:2] *= min(1., .10/max(1e-9,np.linalg.norm(db[:2])))
        db[2] = np.clip(db[2],-.17,.17)
        for fraction in (1., .45):
            seed = start.copy()
            seed[BASE] += fraction*db
            axes, lo, hi = self._coordinates(seed, 1)
            fit = self._optimize(seed,gp,gr,axes,lo,hi)
            if self._reachable(fit,start,gp,gr):
                return Allocation(fit[None, BASE].copy(),fit[None, WAIST].copy(),np.array([2]),fit[None])
        return None


class WristOnlyController:
    """Caller supplies only left/right wrist poses, in world x/y/z and w/x/y/z."""

    def __init__(self, world, skills):
        self.world, self.skills = world, skills
        self.allocator = WristAllocator(world.targets)
        self.allocation = None

    def tcp_targets(self, position, rotation):
        return f.compose_pose(position, rotation, self.world.offset, self.world.qoff)

    def _wrist_targets(self, positions, quaternions):
        p, r = self.world.a.tensor(positions), self.world.a.tensor(quaternions)
        if p.shape != (self.world.n, 2, 3) or r.shape != (self.world.n, 2, 4):
            raise ValueError('Expected an XYZ position and a WXYZ quaternion for each of two world-frame wrists')
        norm = r.norm(dim=-1, keepdim=True)
        if not bool(p.isfinite().all() & r.isfinite().all() & (norm > 1e-8).all()):
            raise ValueError('The wrist targets must be finite poses with nonzero quaternions')
        return p, r/norm

    @torch.no_grad()
    def set_wrist_targets(self, positions, quaternions):
        """Plan using measured robot state; no goal configuration is passed in."""
        w = self.world
        if w.stage != 3 or w.settling:
            raise RuntimeError('Set wrist targets on a settled mobile world')
        self.position, self.rotation = self._wrist_targets(positions, quaternions)
        w.gp, w.gr = self.tcp_targets(self.position, self.rotation)
        base = w.base_state()[0]
        joint = w.joints()[0]
        measured = torch.cat((base, joint), dim=-1).cpu().numpy().astype(np.float64)
        self.allocation = a = self.allocator.allocate(measured, w.gp.cpu().numpy().astype(np.float64),
                w.gr.cpu().numpy().astype(np.float64), w.alive.cpu().numpy())
        # A fixed-support solution keeps the original hold reference, which
        # already compensates for small measured differences at rest.
        w.goal = w.ref.clone()
        w.goal[:, BASE] = torch.where(w.a.tensor(a.kind == 2, dtype=torch.bool)[:, None], a_tensor(w, a.base), w.ref[:, BASE])
        w.goal[:, WAIST] = torch.where(w.a.tensor(a.kind >= 1, dtype=torch.bool)[:, None], a_tensor(w, a.waist), w.ref[:, WAIST])
        tiers = w.a.tensor(a.kind, dtype=torch.long)
        self.routes = [(i, torch.nonzero(tiers == i, as_tuple=True)[0]) for i in range(len(KIND))]
        self.control_mask = torch.zeros_like(w.ref, dtype=torch.bool)
        self.control_mask[:, ARM] = (tiers >= 0)[:, None]
        self.control_mask[:, WAIST] = (tiers >= 1)[:, None]
        self.control_mask[:, BASE] = (tiers == 2)[:, None]
        self.initial_ref = w.ref.clone()
        self.tick = 0
        w.best = w.hist = w.errors()[2]
        self.observation = w.observe()
        return a

    @torch.no_grad()
    def step(self):
        if self.allocation is None:
            raise RuntimeError('Set wrist targets before advancing the controller')
        ob = self.observation
        arm, waist, base = (torch.zeros_like(ob[k]) for k in ('q', 'wq', 'bq'))
        for tier, indices in self.routes:
            if indices.numel() == 0:
                continue
            local = {k: x[indices] for k, x in ob.items()}
            if tier == 2:
                arm[indices], waist[indices], base[indices] = self.skills.run_mobile(local, deterministic=True)[0]
            else:
                arm[indices], waist[indices] = self.skills.run(local, deterministic=True, use_waist=tier == 1)[:2]
        self.tick += 1
        x = min(1., self.tick*DT/STARTUP_RAMP_S)
        self.observation = self.world.step(x*x*(3.-2.*x)*arm, waist, base, control_mask=self.control_mask)[0]


def a_tensor(world, x):
    return world.a.tensor(x, dtype=world.home.dtype)
