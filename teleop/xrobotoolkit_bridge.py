"""Use the official XRoboToolkit logger, with bounded buffering and atomic chunks."""
import copy
import hashlib
import importlib
import inspect
import os
from pathlib import Path
import pickle
import subprocess
import sys

XR_REVISION = "79e5cb8a56e3455515ce1b476e993c764ec58739"
XR_REPOSITORY = "https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python.git"


def file_sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def load_toolkit(root=None):
    root = Path(root or os.environ.get("XROBOTTOOLKIT_ROOT") or
                Path(__file__).resolve().parents[2] / "XRoboToolkit-Teleop-Sample-Python").resolve()
    source = root / "xrobotoolkit_teleop/common/data_logger.py"
    if not source.is_file():
        raise ImportError("XRoboToolkit is missing; run scripts/install_xrobotoolkit_collect.sh")
    revision = subprocess.check_output(["git", "-C", str(root), "rev-parse", "HEAD"], text=True).strip()
    if revision != XR_REVISION:
        raise ValueError(f"XRoboToolkit revision differs from the tested revision {XR_REVISION}; use a separate checkout via XROBOTTOOLKIT_ROOT")
    sys.path.insert(0, str(root))
    logger_module = importlib.import_module("xrobotoolkit_teleop.common.data_logger")
    image_module = importlib.import_module("xrobotoolkit_teleop.utils.image_utils")
    if Path(inspect.getfile(logger_module.DataLogger)).resolve() != source:
        raise ImportError("another XRoboToolkit installation shadows the configured checkout")
    provenance = {"repository": XR_REPOSITORY, "revision": revision, "path": str(root),
                  "logger_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
                  "image_utils_sha256": hashlib.sha256((root / "xrobotoolkit_teleop/utils/image_utils.py").read_bytes()).hexdigest()}
    return logger_module.DataLogger, image_module.compress_image_to_jpg, provenance


class XRChunkLogger:
    def __init__(self, directory, logger_class, chunk_size=250):
        if chunk_size < 1:
            raise ValueError("chunk_size must be positive")
        self.directory = Path(directory)
        self.directory.mkdir()
        self.staging = self.directory / ".pending"
        self.logger = logger_class(log_dir=str(self.staging))
        self.chunk_size = chunk_size
        self.chunks = []
        self.count = 0

    def add(self, entry):
        # Upstream add_entry retains references. Snapshot mutable robot arrays.
        self.logger.add_entry(copy.deepcopy(entry))
        if len(self.logger.log_data) >= self.chunk_size:
            self.flush()

    def flush(self):
        size = len(self.logger.log_data)
        if not size:
            return
        first = int(self.logger.log_data[0]["frame_index"])
        last = int(self.logger.log_data[-1]["frame_index"])
        self.logger.save()
        saved = getattr(self.logger, "log_file", None)
        if not saved or not Path(saved).is_file() or Path(saved).stat().st_size == 0:
            raise OSError("XRoboToolkit DataLogger failed to write its chunk")
        saved = Path(saved)
        # Upstream catches IOError, including failures partway through pickle.dump.
        # Read back only this just-created, trusted local chunk before publishing it.
        try:
            with saved.open("rb") as handle:
                recovered = pickle.load(handle)
            if len(recovered) != size or recovered[0]["frame_index"] != first or recovered[-1]["frame_index"] != last:
                raise ValueError("chunk frame count or boundaries do not match")
        except Exception as exc:
            raise OSError("XRoboToolkit DataLogger produced an incomplete chunk") from exc
        del recovered
        destination = self.directory / saved.name
        if destination.exists():
            raise FileExistsError(destination)
        os.replace(saved, destination)
        self.chunks.append({"file": str(Path("xrobotoolkit") / destination.name),
                            "first_frame": first, "last_frame": last, "frames": size,
                            "sha256": file_sha256(destination)})
        self.count += size
        self.logger.reset()
