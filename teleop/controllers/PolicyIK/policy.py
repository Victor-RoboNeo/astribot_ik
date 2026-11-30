"""Trainable twin PolicyIK modules and the waist/hand subgoal hierarchy."""
import math

import torch
from torch import nn
from torch.distributions import Normal
from . import features as f

from .world import ANG_WEIGHT, ARM, DT, quaternion_exp

ARM_STEP = .04
WAIST_STEP = .0038


def mlp(in_dim, widths, out_dim, *, last_scale=1.):
    layers = []
    for width in widths:
        layers.extend((nn.Linear(in_dim, width), nn.ELU()))
        in_dim = width
    last = nn.Linear(in_dim, out_dim)
    with torch.no_grad():
        last.weight.mul_(last_scale)
        last.bias.mul_(last_scale)
    return nn.Sequential(*layers, last)


def arm_features(ob, gp=None, gr=None):
    n = len(ob['p'])
    gp = ob['gp'] if gp is None else gp
    gr = ob['gr'] if gr is None else gr
    d, rv, ep, er, _ = f.task_error(ob['p'], ob['r'], gp, gr)
    body_d = f.quat_apply(f.quat_conjugate(ob['r']), d)
    # Translation and rotation share a single scale; large errors retain direction.
    scale = torch.maximum(ep/.09, er/.40).clamp_min(1.)
    twist = torch.cat((body_d, ANG_WEIGHT*rv), -1)/scale.unsqueeze(-1)
    kp = f.keypoint_offsets(ob['p'].flatten(0, 1), ob['r'].flatten(0, 1),
                            gp.flatten(0, 1), gr.flatten(0, 1)).reshape(n, 2, 9)
    return twist, ep, er, torch.cat((
        ob['v']*.25, (ob['rref']-ob['q'])*3, ob['prev'], gp, kp*3,
        (body_d/.015).clamp(-1, 1), (rv/.12).clamp(-1, 1),
        (body_d/.001).clamp(-1, 1), (rv/math.radians(.2)).clamp(-1, 1),
        (ob['best']/20).clamp(0, 1).unsqueeze(-1)), -1)


def arm_action(jac, twist, vel, cap):
    # Learned local sensitivity, analytic generic damping (no robot FK at inference).
    jt = jac.transpose(-1, -2)
    lhs = jac @ jt + .027**2 * torch.eye(6, device=jac.device, dtype=jac.dtype)
    direction = (jt @ torch.linalg.solve_ex(lhs, twist.unsqueeze(-1)).result).squeeze(-1)
    return (.25*direction - .50*DT*vel)/cap.unsqueeze(-1)


class Arm(nn.Module):
    def __init__(self):
        super().__init__()
        self.jac = mlp(7, (192, 192, 128), 42, last_scale=.3)
        self.correction = mlp(53, (128, 128), 7, last_scale=.05)
        self.logstd = nn.Parameter(torch.full((7,), -3.5))

    def matrix(self, q):
        return self.jac(q/.65).unflatten(-1, (6, 7))

    def forward(self, q, twist, ep, er, feat, vel):
        cap = ARM_STEP*f.action_gain(ep, er)
        base = arm_action(self.matrix(q), twist, vel, cap)
        soft = (twist.norm(dim=-1, keepdim=True)/.025).clamp_max(1.)
        # Joint-state and multi-scale pose error feedback correct learned kinematics.
        residual = .22*self.correction(torch.cat((q/.65, feat), -1)).tanh()*soft
        mean = (base.clamp(-3.5, 3.5)+residual).clamp(-4., 4.)
        std = self.logstd.clamp(-5., -2.8).exp().expand_as(mean)
        return mean, std, cap


class Policy(nn.Module):
    def __init__(self, home, stage):
        super().__init__()
        self.stage = stage
        self.register_buffer('home_arms', home[ARM].reshape(1, 2, 7).clone())
        self.register_buffer('home_waist', home[3:5].clone())
        self.left = Arm()
        self.right = Arm()
        if stage == 2:
            self.waist = mlp(34, (128, 128), 2, last_scale=.05)
            self.upper = mlp(34, (192, 128), 14, last_scale=.05)
            self.logstd_upper = nn.Parameter(torch.tensor([-3.8]*2+[-1.7]*12+[-2.2]*2))
        self.critic = mlp(34, (256, 192, 128), 1)

    def global_features(self, ob):
        _, _, _, feat = arm_features(ob)
        return torch.cat(((ob['q']-self.home_arms).flatten(1),
                          feat[:, :, 33:39].flatten(1),
                          (ob['wq']-self.home_waist)*2, (ob['wg']-ob['wq'])*3,
                          (ob['wref']-ob['wq'])*3, ob['root']*10), dim=1)

    def upper_distribution(self, ob, glob):
        delta = ob['wg']-ob['wq']
        # The waist branch learns gains while tracking the requested participation.
        w = (.19*(1+.60*self.waist(glob).tanh())*delta - .4*DT*ob['wv'])/WAIST_STEP
        loc = torch.cat((w.clamp(-3.5, 3.5), self.upper(glob).clamp(-2., 2.)), dim=1)
        return Normal(loc, self.logstd_upper.clamp(-5., -1.3).exp().expand_as(loc))

    def subgoals(self, ob, upper):
        cmd = upper.tanh()
        offsets = cmd[:, 2:14].reshape(-1, 2, 6)
        # The upper layer predicts two corrections in the measured chest frame.
        # They vanish as the waist reaches its task so the final world goal is exact.
        weight = ((ob['wg']-ob['wq']).abs().amax(1)/.09).clamp_max(1.)
        weight = (weight[:, None, None]-.04).clamp_min(0)/.96
        projection = (.84+.15*cmd[:, 14:])[:, :, None]*weight
        p = ob['gp'] + projection*(ob['lead_p']-ob['gp']) + .040*weight*offsets[:, :, :3]
        rstep = projection*f.rotation_error(ob['gr'], ob['lead_r']) + .16*weight*offsets[:, :, 3:]
        r = f.quat_multiply(ob['gr'], quaternion_exp(rstep))
        return p, r, WAIST_STEP*cmd[:, :2]

    def arm_distribution(self, ob, gp=None, gr=None):
        twist, ep, er, feat = arm_features(ob, gp, gr)
        q = ob['q']-self.home_arms
        distributions = [m(q[:, i], twist[:, i], ep[:, i], er[:, i], feat[:, i], ob['v'][:, i])
                         for i, m in enumerate((self.left, self.right))]
        mean, std, cap = (torch.stack([g[k] for g in distributions], 1) for k in range(3))
        return Normal(mean, std), cap

    def run(self, ob, *, deterministic=False, recorded=None, use_waist=None):
        if use_waist is None:
            use_waist = self.stage == 2
        glob = self.global_features(ob)
        if use_waist:
            upper = self.upper_distribution(ob, glob)
            za = upper.mean if deterministic else upper.sample() if recorded is None else recorded[0]
            gp, gr, waist = self.subgoals(ob, za)
            logp, entropy = upper.log_prob(za).sum(-1), upper.entropy().sum(-1)
        else:
            gp = gr = None
            za = ob['q'].new_zeros((len(glob), 0))
            waist = ob['q'].new_zeros((len(glob), 2))
            logp = entropy = ob['q'].new_zeros(len(glob))
        arms, cap = self.arm_distribution(ob, gp, gr)
        zb = arms.mean if deterministic else arms.sample() if recorded is None else recorded[1]
        logp = logp + arms.log_prob(zb).sum((1, 2))
        entropy = entropy + arms.entropy().sum((1, 2))
        value = self.critic(glob).squeeze(-1)
        return cap.unsqueeze(-1)*zb.tanh(), waist, (za, zb), logp, entropy, value
