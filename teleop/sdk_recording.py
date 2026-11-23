"""Y/X episode recording, isolated from the feedback/control thread."""
import copy
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import queue
import shutil
import threading
import uuid

from .sdk_inputs import EVENT_A, EVENT_B, EVENT_X, EVENT_Y


class XRSessionWriter:
    """Keep control alive between recordings; publish episodes only on Y save.

    The worker owns HDF5 and chunk files. Queue overflow or a writer error fails
    the collector instead of silently dropping training frames.
    """
    def __init__(self, path, metadata, logger, episode_factory):
        self.path = Path(path)
        self.path.mkdir(parents=True, exist_ok=False)
        self.metadata = metadata
        self.metadata.update(schema="astribot-sdk-mink-session-v1", status="initializing",
                             frames=0, recordings=[], recording_controls="A confirm zero; independent grips follow/hold EEF; B reset/disarm; Y record/save; X discard")
        self.logger = logger
        self.episode_factory = episode_factory
        self.count = 0
        self.recording = False
        self.active = None
        self.active_start = 0.0
        self.active_id = None
        self.fault = None
        self.closed = False
        self.write_metadata()
        self.queue = queue.Queue(maxsize=max(32, int(metadata.get("control_hz", 50) * 2)))
        self.worker = threading.Thread(target=self._run, name="xr-episode-writer", daemon=True)
        self.worker.start()

    def write_metadata(self):
        pending = self.path / ".metadata.pending"
        pending.write_text(json.dumps(self.metadata, indent=2, ensure_ascii=False, allow_nan=False))
        pending.replace(self.path / "metadata.json")

    def check(self):
        if self.fault is not None:
            raise RuntimeError(f"XR recording worker failed: {self.fault}") from self.fault

    def add(self, values):
        self.check()
        if self.closed:
            raise RuntimeError("XR session writer is closed")
        # Snapshot mutable feedback buffers before the control loop reuses them.
        item = copy.deepcopy(values)
        item["time/session_frame"] = self.count
        try:
            self.queue.put_nowait(("frame", item))
        except queue.Full as exc:
            raise RuntimeError("XR recording queue full; stopping rather than dropping frames") from exc
        self.count += 1
        events = int(values.get("input/events", 0))
        if events & EVENT_X:
            self.recording = False
        elif events & EVENT_Y:
            self.recording = not self.recording

    def _start(self, values):
        self.active_id = f"{datetime.now(timezone.utc):%Y%m%dT%H%M%S}_{uuid.uuid4().hex[:8]}"
        pending = self.path / ".recording" / f"episode_{self.active_id}"
        metadata = copy.deepcopy(self.metadata)
        metadata.pop("recordings", None)
        self.active_start = float(values["time/elapsed_s"])
        metadata.update(status="recording", frames=0, session_path=str(self.path),
                        recording_start_session_s=self.active_start,
                        recording_start_session_frame=int(values["time/session_frame"]),
                        recording_end_reason=None, exit_hold_submitted=False,
                        cleanup_errors=[], time_origin="first Y press of this recording")
        self.active = self.episode_factory(pending, metadata, self.logger)
        # All paths are on the same dataset filesystem; never copy the 265 MB model
        # in the control loop or in response to a button press.
        os.link(self.path / "model.mjb", pending / "model.mjb")
        shutil.copytree(self.path / "provenance", pending / "provenance", copy_function=os.link)
        self.active.metadata["status"] = "recording"
        self.active.write_metadata()
        print(f"RECORDING started: {pending}", flush=True)

    def _finish(self, status, reason):
        active, self.active = self.active, None
        if active is None:
            return
        active.metadata["recording_end_reason"] = reason
        active.close(status, None if status in ("complete", "discarded") else reason)
        group, prefix = {"complete": ("episodes", "episode"),
                         "discarded": ("discarded", "discarded"),
                         "aborted": ("interrupted", "interrupted"),
                         "failed": ("failed", "failed")}[status]
        destination = self.path / group / f"{prefix}_{self.active_id}"
        destination.parent.mkdir(exist_ok=True)
        active.path.rename(destination)
        self.metadata["recordings"].append({"path": str(destination.relative_to(self.path)),
                                             "status": status, "frames": active.count,
                                             "reason": reason})
        self.write_metadata()
        print(f"RECORDING {status}: {destination} ({active.count} frames)", flush=True)

    def _frame(self, values):
        events = int(values.get("input/events", 0))
        if events:
            entry = {"session_s": float(values["time/elapsed_s"]),
                     "session_frame": int(values["time/session_frame"]),
                     "events": events, "armed": bool(values.get("input/calibrated", values["input/enabled"])),
                     "hand_enabled": [bool(v) for v in values.get("input/hand_enabled", (False, False))],
                     "calibration_id": int(values.get("input/calibration_id", 0))}
            with (self.path / "events.jsonl").open("a") as f:
                f.write(json.dumps(entry) + "\n")
        if events & EVENT_X:
            if self.active is not None:
                self._finish("discarded", "X")
            else:
                print("RECORDING discard ignored: no active recording", flush=True)
            return
        save_after_frame = bool(events & EVENT_Y and self.active is not None)
        if events & EVENT_Y and self.active is None:
            self._start(values)
        if self.active is not None:
            values["time/session_elapsed_s"] = values["time/elapsed_s"]
            values["time/elapsed_s"] = float(values["time/elapsed_s"]) - self.active_start
            self.active.add(values)
        if save_after_frame:
            self._finish("complete", "Y")

    def _run(self):
        try:
            while True:
                item = self.queue.get()
                if item[0] == "close":
                    _, status, error = item
                    # Ending the process is not a user's Y save operation.
                    self._finish("failed" if status == "failed" else "aborted",
                                 error or "session ended before Y save")
                    break
                self._frame(item[1])
        except BaseException as exc:
            self.fault = exc
            if self.active is not None:
                try:
                    self._finish("failed", f"writer failed: {exc}")
                except BaseException:
                    pass  # Leave incomplete files under .recording for recovery.

    def close(self, status, error=None):
        if self.closed:
            return
        self.closed = True
        # The collector performs hold/release before this drain.
        if self.worker.is_alive():
            try:
                self.queue.put(("close", status, error), timeout=5)
            except queue.Full:
                self.fault = RuntimeError("recording queue did not drain on shutdown")
            self.worker.join(timeout=15)
            if self.worker.is_alive():
                self.fault = RuntimeError("recording worker did not finish on shutdown; files remain pending")
        self.metadata.update(frames=self.count, status="failed" if self.fault else status,
                             error=str(self.fault) if self.fault else error)
        if not self.worker.is_alive():
            self.write_metadata()
        self.check()
