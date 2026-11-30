"""Timestamp interpolation and bounded preview, copied from the training snapshot."""
import numpy as np

def _quaternion(q):
    norm = np.linalg.norm(q, axis=-1, keepdims=True)
    if not np.isfinite(norm).all() or np.any(norm < 1e-8):
        raise ValueError('The sequence must contain finite, nonzero quaternions')
    return q / norm

def _rotation_angle(left, right):
    # Direct relative chord lengths are well conditioned near zero rotation.
    left, right = _quaternion(left), _quaternion(right)
    right = np.where((left * right).sum(-1, keepdims=True) < 0., -right, right)
    return 4. * np.arctan2(np.linalg.norm(left - right, axis=-1), np.linalg.norm(left + right, axis=-1))

def _targets(poses):
    poses = np.asarray(poses, dtype=np.float64)
    if poses.ndim < 3 or poses.shape[-2:] != (2, 7) or not len(poses) or not np.isfinite(poses).all():
        raise ValueError('Expected a finite sequence of two xyz + quaternion poses per sample')
    _quaternion(poses[..., 3:])
    return poses

def _times(time_s, count):
    t = np.asarray(time_s, dtype=np.float64)
    if t.shape != (count,) or not np.isfinite(t).all() or np.any(np.diff(t) <= 0.):
        raise ValueError('Target times must be finite and strictly increasing')
    return t

def _slerp(left, right, weight):
    left, right = _quaternion(left), _quaternion(right)
    right = np.where((left * right).sum(-1, keepdims=True) < 0., -right, right)
    angle = .5 * _rotation_angle(left, right)
    sinc = np.sinc(angle / np.pi)
    start = (1. - weight) * np.sinc((1. - weight) * angle / np.pi) / sinc
    finish = weight * np.sinc(weight * angle / np.pi) / sinc
    return _quaternion(start[..., None] * left + finish[..., None] * right)

def sample_poses(time_s, poses, query_s):
    """Read input poses by their timestamps, interpolating on the shortest arc."""
    poses = _targets(poses)
    t = _times(time_s, len(poses))
    query = np.asarray(query_s, dtype=np.float64)
    if poses.ndim != 3 or len(t) < 2 or query.ndim != 1 or not np.isfinite(query).all():
        raise ValueError('Need a single two-wrist plan and at least two timestamped samples')
    query = np.clip(query, t[0], t[-1])
    hi = np.searchsorted(t, query, side='right').clip(1, len(poses) - 1)
    a = ((query - t[hi-1]) / (t[hi] - t[hi-1]))[:, None]
    left, right = poses[hi-1], poses[hi]
    p = left[..., :3] + a[..., None] * (right[..., :3] - left[..., :3])
    return np.concatenate((p, _slerp(left[..., 3:], right[..., 3:], a)), axis=-1)

def preview_targets(poses, ticks, *, max_position_m=.055, max_rotation_deg=12.):
    """Guide the policy toward a known future sample, with a bound per wrist.

    The target used for scoring stays at the current sample. Supply zero preview
    for causal streams that do not provide future samples. Quaternion order is
    preserved (WXYZ for training; XYZW for SDK tool poses).
    """
    poses = _targets(poses)
    if not isinstance(ticks, (int, np.integer)) or ticks < 0 or max_position_m <= 0. or max_rotation_deg <= 0.:
        raise ValueError('Preview needs a nonnegative tick count and positive limits')
    if ticks == 0:
        return poses.copy()
    future = poses[np.minimum(np.arange(len(poses)) + ticks, len(poses) - 1)]
    delta = future[..., :3] - poses[..., :3]
    current_q, future_q = poses[..., 3:], future[..., 3:]
    angle = _rotation_angle(current_q, future_q)
    weight = np.minimum(1., max_position_m / np.maximum(np.linalg.norm(delta, axis=-1), 1e-10))
    weight = np.minimum(weight, np.deg2rad(max_rotation_deg) / np.maximum(angle, 1e-10))
    q = _slerp(current_q, future_q, weight)
    return np.concatenate((poses[..., :3] + weight[..., None] * delta, q), axis=-1)
