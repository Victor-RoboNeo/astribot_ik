"""Causal dual-wrist motion features and learned chassis participation."""
from collections import deque
import math

import numpy as np
import torch
from torch import nn


HZ, STEPS = 30, 18
DT, SPAN = 1/HZ, STEPS/HZ
SEGMENT = 6
SPEED = (.085, .085, .18)  # also checked against the physical PolicyIK caps at hookup
CHUNK_VERSION = 1
ENTER, LEAVE = .65, .40
DEAD_V, DEAD_W = .008, .020


def rotate(x, theta):
    c, s = theta.cos(), theta.sin()
    return torch.stack((c*x[..., 0]-s*x[..., 1], s*x[..., 0]+c*x[..., 1]), -1)


def angle_between(x, y):
    cross = x[..., 0]*y[..., 1]-x[..., 1]*y[..., 0]
    valid = (x.norm(dim=-1) > .12) & (y.norm(dim=-1) > .12)
    return torch.where(valid, torch.atan2(cross, (x*y).sum(-1)), 0.)


def motion_features(p):
    """p: [batch, 19, left/right, xyz], relative to the current chassis frame."""
    xy = p[..., :2]
    center = xy.mean(-2)
    span = xy[..., 0, :]-xy[..., 1, :]
    length = span.norm(dim=-1)
    mid_rot = angle_between(span[:, :-1], span[:, 1:])
    heading = torch.cat((torch.zeros_like(mid_rot[:, :1]), mid_rot.cumsum(dim=1)), 1)
    distance = torch.cdist(center, center).amax(dim=(1, 2))
    hands = xy.transpose(1, 2)
    hand_distance = torch.cdist(hands, hands).amax(dim=(2, 3))
    extent = (center.amax(1)-center.amin(1))/.06
    extent_rot = (heading.amax(1)-heading.amin(1))/.12
    context = torch.cat((center[:, [0,-1]].flatten(1)/.55, span[:, [0,-1]].flatten(1)/.55,
                         extent, extent_rot[:, None], distance[:, None]/.06, hand_distance/.06), 1)
    dt = SEGMENT*DT
    past, now = center[:, :-SEGMENT:SEGMENT], center[:, SEGMENT::SEGMENT]
    turn = heading[:, SEGMENT::SEGMENT]-heading[:, :-SEGMENT:SEGMENT]
    displacement = now-past
    arc = rotate(past, turn)-past
    raw, linear = displacement/dt, (displacement-arc)/dt
    hands_v = (xy[:, SEGMENT::SEGMENT]-xy[:, :-SEGMENT:SEGMENT])/dt
    common = (hands_v[..., 0, :]*hands_v[..., 1, :]).sum(-1)/(hands_v.norm(dim=-1).prod(-1)+1e-5)
    arc_support = (displacement*arc).sum(-1)/(arc.square().sum(-1)+.001**2)
    radial = (length[:, SEGMENT::SEGMENT]-length[:, :-SEGMENT:SEGMENT])/dt
    z_speed = (p[:, SEGMENT::SEGMENT, :, 2]-p[:, :-SEGMENT:SEGMENT, :, 2])/dt
    intervals = torch.cat((raw/.10, linear/.10, (turn/dt/.22)[..., None], arc/dt/.10,
                           arc_support.clamp(-3, 3)[..., None], common[..., None], (radial/.10)[..., None],
                           hands_v.norm(dim=-1)/.10, z_speed/.10), -1)
    speed = torch.cat((raw/.10, linear/.10, (turn/dt/.22)[..., None]), -1)
    acceleration = (speed[:, 1:]-speed[:, :-1])  # changes of the three interval velocities
    recent = 3
    d = center[:, -1]-center[:, -1-recent]
    a = heading[:, -1]-heading[:, -1-recent]
    recent_dt = recent*DT
    latest = torch.cat((d/(recent_dt*.10), (d-rotate(center[:, -1-recent],a)+center[:, -1-recent])/(recent_dt*.10),
                        a[:, None]/(recent_dt*.22),
                        (xy[:, -1]-xy[:, -1-recent]).norm(dim=-1)/(recent_dt*.10)), 1)
    result = torch.cat((context, intervals.flatten(1), acceleration.flatten(1), latest), 1)
    return result.clamp(-8., 8.)


FEATURES = 14+3*14+2*5+7


class ChunkPolicy(nn.Module):
    """Predict activity and signed local velocity for translation and yaw separately."""

    def __init__(self):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(FEATURES,96),nn.SiLU(),nn.Linear(96,72),nn.SiLU(),nn.Linear(72,5))

    def forward(self, x):
        x = self.net(x)
        return x[:, :2], x[:, 2:].tanh()

    @classmethod
    def load(cls, path):
        ck = torch.load(path, weights_only=True, map_location='cpu')
        if (ck['version'], ck['features'], ck['history_ticks'], tuple(ck['speed'])) != (CHUNK_VERSION, FEATURES, STEPS, SPEED):
            raise ValueError('Incompatible chassis chunk checkpoint')
        model = cls()
        model.load_state_dict(ck['model'], strict=True)
        return model.eval()


class ChunkTracker:
    """Hold timestamped *input* poses. Inference never reads a later target or a base goal."""

    def __init__(self, model):
        self.model = model
        self.history = deque()
        self.active = np.zeros(2, dtype=bool)

    def window(self, now, positions, base, anchors):
        if self.history:
            elapsed = now-self.history[-1][0]
            if elapsed < 0. or elapsed > SPAN:
                self.history.clear()
                self.active[:] = False
            elif elapsed == 0.:
                self.history.pop()
        value = np.stack((positions, anchors)).astype(np.float64, copy=False)
        self.history.append((now,value))
        while len(self.history) > 2 and self.history[1][0] <= now-SPAN-1e-8:
            self.history.popleft()
        t, p = zip(*self.history)
        grid = now + np.arange(-STEPS, 1)*DT
        points = np.stack([np.interp(grid,t,coord) for coord in np.asarray(p).reshape(-1,12).T],-1).reshape(-1,2,2,3)
        c, s = math.cos(base[2]), math.sin(base[2])
        frame = np.array([[c,-s],[s,c]])
        points[..., :2] = (points[..., :2]-base[:2]) @ frame
        return points, frame

    @torch.inference_mode()
    def update(self, now, positions, base, *, anchors=None):
        points, frame = self.window(now,positions,base,positions if anchors is None else anchors)
        # The rigidly attached tool point is derived from the same wrist pose. A
        # spin around either point must not be mistaken for chassis translation.
        logits, v = self.model(motion_features(torch.from_numpy(points[:,1]).float().unsqueeze(0)))
        prob = logits[0].sigmoid().numpy().copy()
        v = v[0].numpy().astype(float)*SPEED
        self.active = prob >= np.where(self.active, LEAVE, ENTER)
        recent = points[-1,...,:2]-points[-4,...,:2]
        if np.linalg.norm(recent,axis=-1).max(axis=1).min() < .00060:
            self.active[:] = False
        if np.linalg.norm(v[:2]) < DEAD_V/2:
            self.active[0] = False
        if abs(v[2]) < DEAD_W/2:
            self.active[1] = False
        v *= self.active[[0,0,1]]
        v[:2] *= min(1., SPEED[0]/max(1e-9,np.linalg.norm(v[:2])))
        v[:2] = frame @ v[:2]
        return v, prob
