"""Relative files and live XRoboToolkit controller targets for the same loop."""
from dataclasses import dataclass
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .relative_trajectory import RelativeTrajectory
from .trajectory import Pose

BUTTON_NAMES = ("A", "B", "X", "Y")
EVENT_A, EVENT_B, EVENT_X, EVENT_Y = 1, 2, 4, 8
GRIP_THRESHOLD = 0.5


class XRButtons:
    """A latches a calibrated control session; B always wins and disarms it."""
    def __init__(self):
        self.previous = (False,) * 4
        self.armed = False
        self.calibration_id = 0

    def update(self, buttons, accept=True, *, allow_arm=True):
        buttons = tuple(bool(b) for b in buttons)
        rising = tuple(b and not old for b, old in zip(buttons, self.previous))
        self.previous = buttons
        if not accept:
            self.armed = False
            return 0
        a, b, x, y = buttons
        events = 0
        if b:
            self.armed = False
            if rising[1]:
                events |= EVENT_B
        elif rising[0] and allow_arm:
            self.armed = True
            self.calibration_id += 1
            events |= EVENT_A
        if x:
            if rising[2]:
                events |= EVENT_X
        elif rising[3]:
            events |= EVENT_Y
        return events


@dataclass
class InputSample:
    targets: tuple
    raw: np.ndarray
    enabled: bool
    source_stamp_ns: int = 0
    grips: tuple = (0.0, 0.0)
    triggers: tuple = (0.0, 0.0)
    buttons: tuple = (False, False, False, False)
    events: int = 0
    calibration_id: int = 0
    hand_enabled: tuple = (True, True)
    calibrated: bool = True


class RelativeSource:
    def __init__(self, left, right, hz):
        self.trajectory = RelativeTrajectory.from_inputs(left, right, hz)
        self.duration = self.trajectory.duration
        for p in self.trajectory.sample(0):
            if np.linalg.norm(p.position) > 1e-8 or abs(p.quaternion[3]) < 1 - 1e-8:
                raise ValueError("SDK trajectory must start at zero relative translation/rotation")

    def bind(self, robot):
        self.to_world, _, self.resolved = self.trajectory.bind(robot)

    def sample(self, t, actual):
        return InputSample(self.to_world(t), np.array([p.as_list() for p in self.trajectory.sample(t)]), True)

    def close(self):
        pass


class ClutchMapper:
    """Map relative XR motion to measured EEF anchors; disabling clears them."""
    def __init__(self, rotation=None, scale=1):
        # XR: right/up/back; robot initial chassis: forward/left/up.
        self.rotation = np.array(rotation if rotation is not None else
                                 [[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float).reshape(3, 3)
        if not np.allclose(self.rotation.T @ self.rotation, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(self.rotation), 1):
            raise ValueError("XR calibration must be a proper rotation matrix")
        self.scale = scale
        self.reference = None

    def map(self, raw, actual, enabled):
        poses = [Pose.parse(p, "XR controller") for p in raw]
        if not enabled:
            self.reference = None
            return tuple(actual)
        if self.reference is None:
            self.reference = (poses, tuple(actual))
        refs, anchors = self.reference
        out = []
        c = self.rotation
        for pose, ref, anchor in zip(poses, refs, anchors):
            delta_r = Rotation.from_quat(pose.quaternion).as_matrix() @ Rotation.from_quat(ref.quaternion).as_matrix().T
            rotation = c @ delta_r @ c.T @ Rotation.from_quat(anchor.quaternion).as_matrix()
            out.append(Pose(anchor.position + c @ (pose.position - ref.position) * self.scale,
                            Rotation.from_matrix(rotation).as_quat()))
        return tuple(out)


class IndependentClutchMapper(ClutchMapper):
    """Each grip controls one EEF; released targets stay fixed in world space."""
    def __init__(self, rotation=None, scale=1):
        super().__init__(rotation, scale)
        self.reset()

    @staticmethod
    def copy_pose(pose):
        return Pose(pose.position.copy(), pose.quaternion.copy())

    def reset(self, actual=None):
        self.references = [None, None]
        self.held_targets = ([self.copy_pose(p) for p in actual] if actual is not None
                             else [None, None])
        self.previous_enabled = (False, False)

    def map(self, raw, actual, enabled):
        poses = [Pose.parse(p, "XR controller") for p in raw]
        targets = []
        for i, active in enumerate(enabled):
            if active:
                if not self.previous_enabled[i]:
                    self.references[i] = (self.copy_pose(poses[i]), self.copy_pose(actual[i]))
                ref, anchor = self.references[i]
                delta_r = (Rotation.from_quat(poses[i].quaternion).as_matrix()
                           @ Rotation.from_quat(ref.quaternion).as_matrix().T)
                c = self.rotation
                rotation = c @ delta_r @ c.T @ Rotation.from_quat(anchor.quaternion).as_matrix()
                target = Pose(anchor.position + c @ (poses[i].position-ref.position) * self.scale,
                              Rotation.from_matrix(rotation).as_quat())
            else:
                if self.previous_enabled[i] or self.held_targets[i] is None:
                    self.held_targets[i] = self.copy_pose(actual[i])
                self.references[i] = None
                target = self.copy_pose(self.held_targets[i])
            targets.append(target)
        self.previous_enabled = tuple(enabled)
        return tuple(targets)


class XRSource:
    allow_arm = True

    def __init__(self, timeout=0.25, rotation=None, scale=1):
        # load_toolkit() is called by the collector before this import.
        from xrobotoolkit_teleop.common.xr_client import XrClient
        self.client = XrClient()
        self.mapper = IndependentClutchMapper(rotation, scale)
        self.controls = XRButtons()
        self.timeout = timeout
        self.last_stamp = None
        self.changed_at = time.monotonic()
        self.duration = float("inf")

    def bind(self, robot):
        # Calibration maps to the initial chassis frame, then into episode world.
        self.mapper.rotation = robot.chassis.rotation().as_matrix() @ self.mapper.rotation
        factory = getattr(getattr(robot, 'motion_policy', None), 'create_input_mapper', None)
        if factory is not None:
            self.mapper = factory(self.mapper)

    def wait_ready(self, actual, timeout=15, poll=None):
        """Require advancing valid packets and released A/B/X/Y before readiness.

        This startup grace period never applies to the active control loop.
        ``poll`` keeps an optional viewer responsive while no lease is held.
        """
        deadline = time.monotonic() + timeout
        previous_stamp = None
        reason = "no controller packets"
        while time.monotonic() < deadline:
            if poll is not None:
                poll()
            try:
                sample = self.sample(0, actual, accept_buttons=False)
            except (TimeoutError, ValueError) as exc:
                reason = str(exc)
                previous_stamp = None
            else:
                released = not any(sample.buttons)
                advancing = previous_stamp is not None and sample.source_stamp_ns != previous_stamp
                if released and advancing:
                    self.mapper.reset(actual)
                    return sample
                previous_stamp = sample.source_stamp_ns
                reason = "release A/B/X/Y buttons" if not released else "waiting for advancing controller timestamps"
            time.sleep(min(0.02, max(0, deadline - time.monotonic())))
        self.mapper.reset(actual)
        raise TimeoutError(
            f"XR not ready after {timeout:g}s ({reason}). Start PC Service on this PC, "
            "connect PICO to the service (USB reverse: 127.0.0.1; LAN: PC IP), "
            "enable Controller + Send, release A/B/X/Y. "
            "Check with: bash scripts/check_xr_input.sh"
        )

    def sample(self, t, actual, accept_buttons=True):
        now = time.monotonic()
        stamp = int(self.client.get_timestamp_ns())
        if self.last_stamp is not None and stamp < self.last_stamp:
            raise RuntimeError("XR source timestamp went backwards")
        if stamp > 0 and stamp != self.last_stamp:
            self.changed_at, self.last_stamp = now, stamp
        if stamp <= 0 or now - self.changed_at > self.timeout:
            raise TimeoutError("XR input missing or stale; check PC Service and PICO Controller + Send")
        raw = np.array([self.client.get_pose_by_name(f"{s}_controller") for s in ("left", "right")])
        grips = tuple(float(self.client.get_key_value_by_name(f"{s}_grip")) for s in ("left", "right"))
        triggers = tuple(float(self.client.get_key_value_by_name(f"{s}_trigger")) for s in ("left", "right"))
        if not np.isfinite(grips + triggers).all() or any(v < 0 or v > 1 for v in grips + triggers):
            raise ValueError("invalid XR grip/trigger values")
        if raw.shape != (2, 7):
            raise ValueError(f"expected two XR xyz+xyzw poses, got {raw.shape}")
        # Validate poses before consuming an edge, so invalid input cannot arm.
        for pose in raw:
            Pose.parse(pose, "XR controller")
        buttons = tuple(bool(self.client.get_button_state_by_name(b)) for b in BUTTON_NAMES)
        events = self.controls.update(buttons, accept=accept_buttons, allow_arm=self.allow_arm)
        if events & (EVENT_A | EVENT_B) or not self.controls.armed:
            self.mapper.reset(actual)
        hands = tuple(self.controls.armed and grip >= GRIP_THRESHOLD for grip in grips)
        return InputSample(self.mapper.map(raw, actual, hands), raw, any(hands), stamp,
                           grips, triggers, buttons, events, self.controls.calibration_id,
                           hands, self.controls.armed)

    def close(self):
        self.client.close()
