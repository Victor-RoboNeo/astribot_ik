"""PolicyIK-only correction of relative SDK teleop inputs."""
import numpy as np
from scipy.spatial.transform import Rotation


class TeleopAxes:
    """Flip horizontal translation and roll/pitch deltas about each grip anchor.

    D = Rz(pi) = diag(-1, -1, 1) acts on world translation increments and
    conjugates the world rotation increment. Absolute poses are never flipped.
    The shared Pico mapper, robot state and trained policy frames are unchanged.
    """

    def __init__(self, frame='world'):
        if frame not in ('world', 'flip_xy'):
            raise ValueError('PolicyIK teleop_frame must be world or flip_xy')
        self.frame = frame
        self.transform = np.diag([-1., -1., 1.])
        self.reset()

    def reset(self):
        self.anchors = [None, None]
        self.enabled = (False, False)

    def map(self, targets, actual, enabled):
        targets = np.asarray(targets, dtype=float)
        actual = np.asarray(actual, dtype=float)
        enabled = tuple(bool(x) for x in enabled)
        if targets.shape != (2, 7) or actual.shape != (2, 7) or len(enabled) != 2:
            raise ValueError('Expected left/right SDK tool poses and two grip states')
        if not (np.isfinite(targets).all() and np.isfinite(actual).all()):
            raise ValueError('Teleop poses must be finite')
        output = targets.copy()
        if self.frame == 'world':
            return output
        for hand, active in enumerate(enabled):
            if not active:
                # The shared mapper latches the MEASURED world pose on release.
                # Pass it through, including while the other hand keeps moving.
                self.anchors[hand] = None
                continue
            if not self.enabled[hand]:
                self.anchors[hand] = actual[hand].copy()
            anchor = self.anchors[hand]
            origin = Rotation.from_quat(anchor[3:]).as_matrix()
            desired = Rotation.from_quat(targets[hand, 3:]).as_matrix()
            delta = desired @ origin.T
            output[hand, :3] = anchor[:3] + self.transform @ (targets[hand, :3] - anchor[:3])
            output[hand, 3:] = Rotation.from_matrix(
                self.transform @ delta @ self.transform.T @ origin).as_quat()
        self.enabled = enabled
        return output
