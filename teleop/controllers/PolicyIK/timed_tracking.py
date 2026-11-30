"""Stage-2 FlashSAC tracking with the same reference law as the training run."""
from collections import deque
import math
import time

import numpy as np
import torch

from . import features as f
from .timed_reference import preview_targets, sample_poses
from .world import BASE, DT, WAIST
from .wrist_policy import WristOnlyController


class TimedWristController(WristOnlyController):
    """Only two wrists are external inputs; support goals remain internal.

    The live reference is delayed by five policy ticks. The newest received
    wrist sample then supplies a known preview for that delayed reference.
    No prediction of unseen input or target body joint values is used.
    """

    def __init__(self, world, kernel, replan_s, *, preview_ticks=5):
        if world.stage != 2 or preview_ticks != 5:
            raise ValueError('Expected the five-preview waist + dual-arm release')
        super().__init__(world, kernel)
        self.delay_s = preview_ticks * DT
        self.interval = replan_s
        self.history = deque()
        self.previous = self.planned = None
        self.last_plan_t = -math.inf
        self.tier = -1
        self.tick = 0
        self.preferred = False
        self.chunk_velocity = np.zeros(3)
        self.plan_ms = []
        self.reference_time_s = 0.
        self.target_tool = None

    def _delayed_reference(self, now, wrist):
        if not np.isfinite(now) or (self.history and now <= self.history[-1][0]):
            raise ValueError('Wrist input timestamps must be finite and strictly increasing')
        self.history.append((float(now), wrist.copy()))
        query = max(self.history[0][0], now - self.delay_s)
        # Keep the bracketing pair; the memory bound depends on time, not Hz.
        while len(self.history) > 2 and self.history[1][0] <= query:
            self.history.popleft()
        if len(self.history) == 1:
            current = wrist.copy()
        else:
            current = sample_poses(np.array([x[0] for x in self.history]),
                                   np.stack([x[1] for x in self.history]), np.array([query]))[0]
        self.reference_time_s = query
        return current, wrist

    def _allocate(self, now, true_p, true_r):
        w = self.world
        changed = self.planned is None
        if not changed:
            pp, pr = self.planned
            changed = bool((((true_p - pp).norm(dim=-1) > .003) |
                            (f.rotation_error(pr, true_r).norm(dim=-1) > .014)).any())
        if not changed or now - self.last_plan_t < self.interval - 1e-6:
            return
        start = time.monotonic()
        measured = torch.cat((w.base_state()[0], w.joints()[0]), dim=-1).double().numpy()
        alloc = self.allocator.allocate(measured, true_p.double().numpy(), true_r.double().numpy(),
                                        w.alive.numpy(), max_tier=1)
        self.plan_ms.append((time.monotonic() - start) * 1000.)
        self.allocation, self.tier = alloc, int(alloc.kind[0])
        self.planned = true_p.clone(), true_r.clone()
        self.last_plan_t = now
        # As in TrackingWorld, keep the last support goal if this sample has
        # no allocation. A valid arm-only solution holds the waist reference.
        if alloc.valid[0]:
            w.goal = w.goal.clone()
            w.goal[:, WAIST] = (w.a.tensor(alloc.waist) if self.tier >= 1 else w.ref[:, WAIST])
        w.goal[:, BASE] = w.start[:, BASE]

    @torch.inference_mode()
    def follow(self, now, tool, *, wrist=None):
        w = self.world
        if wrist is None:
            p, r = w.tool_to_wrist(tool)
        else:
            p, r = self._wrist_targets(wrist[None, :, :3], wrist[None, :, 3:])
        received = np.c_[p[0].numpy(), r[0].numpy()]
        current, future = self._delayed_reference(float(now), received)
        self.position, self.rotation = self._wrist_targets(current[None, :, :3], current[None, :, 3:])
        true_p, true_r = self.tcp_targets(self.position, self.rotation)
        fp, fr = self._wrist_targets(future[None, :, :3], future[None, :, 3:])
        future_p, future_r = self.tcp_targets(fp, fr)
        # Apply the exact training preview bounds after the wrist->TCP offset.
        plan = np.stack([np.c_[true_p[0].numpy(), true_r[0].numpy()],
                         np.c_[future_p[0].numpy(), future_r[0].numpy()]])
        guide = preview_targets(plan, 1)[0]
        w.gp, w.gr = true_p, true_r
        self._allocate(now, true_p, true_r)
        previous_p, previous_r = self.previous if self.previous is not None else (true_p, true_r)
        changed = ((true_p != previous_p).any(-1) | (true_r != previous_r).any(-1))
        rho = w.errors()[2]
        w.best, w.hist = torch.where(changed, rho, w.best), torch.where(changed, rho, w.hist)
        w.gp, w.gr = w.a.tensor(guide[None, :, :3]), w.a.tensor(guide[None, :, 3:])
        try:
            ob = w.observe()
        finally:
            w.gp, w.gr = true_p, true_r
        # Both current and previous targets use the CURRENT measured chest frame.
        ob['target_p'], ob['target_r'] = w.local(true_p, true_r)
        ob['previous_p'], ob['previous_r'] = w.local(previous_p, previous_r)
        arm, waist = self.skills(ob)
        if not bool(arm.isfinite().all() & waist.isfinite().all()):
            raise RuntimeError('FlashSAC returned nonfinite joint increments')
        w.step(arm, waist)
        self.previous = true_p.clone(), true_r.clone()
        self.target_tool = w.wrist_to_sdk_tool(current)
        self.tick += 1
        return self.tier
