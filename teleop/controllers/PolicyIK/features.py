"""Torch-only PolicyIK math, separated from the simulator for numerical checks.

Quaternion order is wxyz throughout this project.  Inputs are in one module's
parent frame; actions contain only that module's joints.
"""
from __future__ import annotations
import math
import torch


def quat_conjugate(q):
    return torch.cat((q[..., :1], -q[..., 1:]), dim=-1)


def quat_multiply(a, b):
    aw, av, bw, bv = a[..., :1], a[..., 1:], b[..., :1], b[..., 1:]
    return torch.cat((aw * bw - (av * bv).sum(-1, keepdim=True),
                      aw * bv + bw * av + torch.linalg.cross(av, bv, dim=-1)), dim=-1)


def quat_apply(q, v):
    twice_cross = 2 * torch.linalg.cross(q[..., 1:], v, dim=-1)
    return v + q[..., :1] * twice_cross + torch.linalg.cross(q[..., 1:], twice_cross, dim=-1)


def rotation_error(current, goal):
    rel = quat_multiply(quat_conjugate(current), goal)
    rel = rel / torch.linalg.vector_norm(rel, dim=-1, keepdim=True).clamp_min(1e-12)
    rel = torch.where(rel[..., :1] < 0, -rel, rel)
    vec = rel[..., 1:]
    length = torch.linalg.vector_norm(vec, dim=-1, keepdim=True)
    angle = 2 * torch.atan2(length, rel[..., :1].clamp_min(0))
    scale = torch.where(length > 1e-8, angle / length.clamp_min(1e-12),
                        torch.full_like(length, 2.0))
    return vec * scale


def compose_pose(pos_a, quat_a, pos_b, quat_b):
    return pos_a + quat_apply(quat_a, pos_b), quat_multiply(quat_a, quat_b)


def relative_pose(parent_pos, parent_quat, child_pos, child_quat):
    inv = quat_conjugate(parent_quat)
    return quat_apply(inv, child_pos - parent_pos), quat_multiply(inv, child_quat)


def task_error(position, rotation, goal_position, goal_rotation):
    delta = goal_position - position
    rotvec = rotation_error(rotation, goal_rotation)
    ep = torch.linalg.vector_norm(delta, dim=-1)
    er = torch.linalg.vector_norm(rotvec, dim=-1)
    rho = torch.maximum(ep / 0.001, er / math.radians(0.2))
    return delta, rotvec, ep, er, rho


def action_gain(position_error, orientation_error):
    pos = ((position_error - 0.0005) / (0.00931 - 0.0005)).clamp(0, 1)
    ori = ((orientation_error - math.radians(0.415)) /
           math.radians(2.328 - 0.415)).clamp(0, 1)
    return 0.1 + 0.9 * torch.maximum(pos, ori)


def advance_reference(reference, actions, scale, lower, upper, ep, er):
    """Accumulate on retained reference, rather than resetting to measured q."""
    return torch.clamp(reference + action_gain(ep, er).unsqueeze(-1) * actions * scale,
                       min=lower, max=upper)


def keypoint_offsets(position, rotation, goal_position, goal_rotation,
                     size=0.30, centered=False):
    offsets = torch.eye(3, device=position.device, dtype=position.dtype) * size
    if centered:
        offsets = offsets - offsets.mean(0, keepdim=True)
    n = position.shape[0]
    offsets = offsets.unsqueeze(0).expand(n, -1, -1)
    current = position[:, None] + quat_apply(rotation[:, None].expand(-1, 3, -1), offsets)
    goal = goal_position[:, None] + quat_apply(goal_rotation[:, None].expand(-1, 3, -1), offsets)
    return goal - current


def observations(q, qdot, q_default, reference, previous_action,
                 position, rotation, goal_position, goal_rotation, best_previous,
                 *, noise=False):
    q_obs, qdot_obs = q - q_default, qdot
    if noise:
        q_obs = q_obs + torch.empty_like(q_obs).uniform_(-0.01, 0.01)
        qdot_obs = qdot_obs + torch.empty_like(qdot_obs).uniform_(-0.01, 0.01)
    delta, rotvec, _, _, rho = task_error(position, rotation, goal_position, goal_rotation)
    body_error = quat_apply(quat_conjugate(rotation), delta)
    history = torch.stack(((best_previous / 20).clamp(0, 1),
                           ((rho - best_previous) / 20).clamp(0, 1)), dim=-1)
    return torch.cat((q_obs, qdot_obs, goal_position,
                      keypoint_offsets(position, rotation, goal_position, goal_rotation).flatten(1),
                      (body_error / 0.01).clamp(-1, 1),
                      (rotvec / math.radians(20)).clamp(-1, 1),
                      (body_error / 0.0005).clamp(-1, 1),
                      (rotvec / math.radians(0.25)).clamp(-1, 1),
                      history, reference - q, previous_action), dim=-1)


def reward_terms(*, position, rotation, goal_position, goal_rotation,
                 q, qdot, lower, upper, actions, previous_actions,
                 best_previous, potential_previous, fresh_goal, policy_step):
    """Published tracking/progress/dwell and motion/limit costs before dt scaling."""
    _, _, ep, er, rho = task_error(position, rotation, goal_position, goal_rotation)
    kp = keypoint_offsets(position, rotation, goal_position, goal_rotation,
                           size=0.45, centered=True).norm(dim=-1).mean(dim=-1)
    track = (-0.2 * ep + 0.1 * (1 - torch.tanh(ep / 0.1))
             + (1 - torch.tanh(kp / 0.20)) + (1 - torch.tanh(kp / 0.05)))
    best_before = torch.where(fresh_goal, rho, best_previous)
    potential = -rho.clamp(max=50)
    utility = 0.5 * (1 + torch.tanh(2 * (1 - rho)))
    previous_utility = 0.5 * (1 + torch.tanh(2 * (1 - best_before)))
    progress = 26.831 * (utility - previous_utility).clamp_min(0)
    shaping = 0.99 * potential - potential_previous
    backslide = -0.2 * (rho - best_before).clamp(0, 3)
    dwell = (rho <= 1).to(q.dtype)
    for_reset = torch.zeros_like(rho)
    progress = torch.where(fresh_goal, for_reset, progress)
    shaping = torch.where(fresh_goal, for_reset, shaping)
    backslide = torch.where(fresh_goal, for_reset, backslide)
    dwell = torch.where(fresh_goal, for_reset, dwell)
    # The original training resets this schedule at epochs 3500 and 8500.
    phase_start = max(x for x in (0, 3500 * 24, 8500 * 24) if x <= policy_step)
    large_cost = policy_step - phase_start > 4500
    wa, wv = (0.025, 0.005) if large_cost else (0.0005, 0.0005)
    motion = -wa * (actions - previous_actions).square().sum(-1) - wv * qdot.square().sum(-1)
    ranges = (upper - lower).clamp_min(1e-6)
    margin = (torch.minimum(q - lower, upper - q) / ranges).amin(-1)
    joint_margin = -(1 - margin / 0.05).clamp(0, 1) * (rho > 10)
    terms = {"track": track, "improvement": progress, "potential": shaping,
             "backslide": backslide, "dwell": dwell, "motion": motion,
             "joint_margin": joint_margin}
    state = {"ep": ep, "er": er, "rho": rho, "best_before": best_before,
             "best": torch.minimum(best_before, rho), "potential": potential}
    return terms, state
