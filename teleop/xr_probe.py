"""Inspect PICO controller input without importing Astribot or acquiring control."""
import argparse
import time

import numpy as np

from .sdk_inputs import XRSource
from .trajectory import Pose
from .xrobotoolkit_bridge import load_toolkit


def positive(value):
    number = float(value)
    if not np.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return number


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wait", type=positive, default=15, help="startup wait in seconds")
    parser.add_argument("--duration", type=positive, default=30, help="live observation seconds after readiness")
    parser.add_argument("--input-timeout", type=positive, default=0.25)
    parser.add_argument("--scale", type=positive, default=1)
    parser.add_argument("--xr-rotation", nargs=9, type=float)
    args = parser.parse_args(argv)
    source = None
    try:
        load_toolkit()
        source = XRSource(args.input_timeout, args.xr_rotation, args.scale)
        actual = (Pose.parse([0, 0, 0, 0, 0, 0, 1]),) * 2
        print("XR probe only: no robot client, no commands. Release A/B/X/Y for startup.", flush=True)
        initial = source.wait_ready(actual, args.wait)
        print("XR READY. Move each controller; test A/B/X/Y and grips/triggers. Ctrl-C exits; B only resets.", flush=True)
        print("mapped_delta is motion since probe startup in robot axes: +X forward, +Y left, +Z up (m).", flush=True)
        origin = initial.raw[:, :3].copy()
        start = last_report = time.monotonic()
        last_stamp = initial.source_stamp_ns
        updates = 0
        while time.monotonic() - start < args.duration:
            sample = source.sample(0, actual)
            if sample.source_stamp_ns != last_stamp:
                updates += 1
                last_stamp = sample.source_stamp_ns
            now = time.monotonic()
            if now - last_report >= 0.5:
                delta = (sample.raw[:, :3] - origin) @ source.mapper.rotation.T * args.scale
                print(f"updates~{updates / (now-last_report):.1f}Hz stamp={last_stamp} "
                      f"grip={np.round(sample.grips, 2)} trigger={np.round(sample.triggers, 2)} "
                      f"buttons_ABXY={sample.buttons} calibrated={sample.calibrated} hands_LR={sample.hand_enabled} events={sample.events}\n"
                      f"  left xyz={np.round(sample.raw[0, :3], 3)} mapped_delta={np.round(delta[0], 3)}\n"
                      f"  right xyz={np.round(sample.raw[1, :3], 3)} mapped_delta={np.round(delta[1], 3)}", flush=True)
                last_report, updates = now, 0
            time.sleep(0.01)
        print("XR probe completed; observed packet rate is capped by this 100 Hz polling loop.", flush=True)
        return 0
    except KeyboardInterrupt:
        print("XR probe stopped.", flush=True)
        return 0
    except Exception as exc:
        print(f"XR probe FAILED: {type(exc).__name__}: {exc}", flush=True)
        return 1
    finally:
        if source is not None:
            source.close()


if __name__ == "__main__":
    raise SystemExit(main())
