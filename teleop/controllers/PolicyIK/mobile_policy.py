"""Base coordinator driving the same trainable waist and two arm policies."""
import torch
from torch import nn
from torch.distributions import Normal
from . import features as f

from .policy import Policy, mlp
from .world import BASE_SPEED, base_delta, clip_norm, planar_rotate, quaternion_exp


def blend_rotation(q, to, weight, residual):
    return f.quat_multiply(q, quaternion_exp(weight*f.rotation_error(q, to) + residual))


class MobilePolicy(Policy):
    def __init__(self, home):
        super().__init__(home, stage=2)
        self.stage = 3
        self.base = mlp(46, (160, 128), 6, last_scale=.04)
        self.base_upper = mlp(46, (192, 128), 15, last_scale=.04)
        self.base_logstd = nn.Parameter(torch.tensor([-3.3]*3 + [-2.2]*12 + [-2.5]*3))
        self.critic_mobile = mlp(46, (192, 128), 1, last_scale=.04)

    def base_distribution(self, ob, glob):
        error = base_delta(ob['bg'], ob['bq'])
        remaining = base_delta(ob['bg'], ob['bref'])
        lag = base_delta(ob['bref'], ob['bq'])
        yaw = ob['bq'][:, 2]

        def local(x):
            return torch.cat((planar_rotate(x[:, :2], -yaw), x[:, 2:3]), dim=-1)

        limits = error.new_tensor([BASE_SPEED[0], BASE_SPEED[0], BASE_SPEED[1]])
        features = torch.cat((glob, local(error)*4, local(lag)*12, local(ob['bv'])/limits,
                              local(ob['bprev'])/limits), dim=-1)
        gains, offset = self.base(features).tanh().split(3, dim=-1)
        # As the reference reaches its goal, taper the exploration and residuals.
        xy = (remaining[:, :2].norm(dim=-1, keepdim=True)/.040).clamp_max(1.)
        turn = (remaining[:, 2:3].abs()/.080).clamp_max(1.)
        cap = limits*torch.cat((xy, xy, turn), dim=-1)
        base_mean = (2.2*(1+.45*gains)*local(remaining)/cap.clamp_min(1e-6) + .23*offset).clamp(-3.5, 3.5)
        loc = torch.cat((base_mean, self.base_upper(features).clamp(-2., 2.)), dim=-1)
        dist = Normal(loc, self.base_logstd.clamp(-5., -1.6).exp().expand_as(loc))
        return dist, cap, features, error

    def base_subgoals(self, ob, raw, cap, error):
        cmd = raw.tanh()
        local_v = cap*cmd[:, :3]
        xy = planar_rotate(clip_norm(local_v[:, :2], cap[:, :1]), ob['bq'][:, 2])
        velocity = torch.cat((xy, local_v[:, 2:3]), dim=-1)
        # Follow the pose rebased to the measured chassis until the base settles.
        # Then fade the correction away and keep targeting the exact world poses.
        outstanding = torch.maximum(error[:, :2].norm(dim=-1)/.024, error[:, 2].abs()/.065)
        fade = ((outstanding-.16)/.84).clamp(0, 1)
        active = fade[:, None, None]
        if 'live_chassis_tracking' in ob:
            # While the short chassis reference is updated from wrist motion, the
            # child policies should track the live world goals throughout travel.
            active = active * (1.-ob['live_chassis_tracking'][:,None,None])
        blend = (.98+.12*cmd[:, 15:17]).clamp(0., 1.)[:, :, None]*active
        dp, dr = cmd[:, 3:15].reshape(-1, 2, 6).split(3, dim=-1)
        dp, dr = .025*active*dp, .12*active*dr
        child = dict(ob, gp=ob['gp'] + blend*(ob['bcp']-ob['gp']) + dp,
                     gr=blend_rotation(ob['gr'], ob['bcr'], blend, dr),
                     lead_p=ob['lead_p'] + blend*(ob['blp']-ob['lead_p']) + dp,
                     lead_r=blend_rotation(ob['lead_r'], ob['blr'], blend, dr))
        waist_pace = 1. + .33*fade*cmd[:, 17]
        return child, velocity, waist_pace[:, None]

    def run_mobile(self, ob, *, deterministic=False, recorded=None):
        glob = self.global_features(ob)
        dist, cap, context, err = self.base_distribution(ob, glob)
        base = dist.mean if deterministic else dist.sample() if recorded is None else recorded[2]
        child, velocity, pace = self.base_subgoals(ob, base, cap, err)
        arm, waist, (upper, lower), logp, entropy, value = self.run(
            child, deterministic=deterministic, recorded=recorded, use_waist=True)
        return ((arm, pace*waist, velocity), (upper, lower, base), logp + dist.log_prob(base).sum(-1),
                entropy + dist.entropy().sum(-1), value + self.critic_mobile(context).squeeze(-1))
