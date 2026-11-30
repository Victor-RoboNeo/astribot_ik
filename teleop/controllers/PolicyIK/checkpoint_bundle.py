"""Locate a released PolicyIK bundle and verify weight bytes before loading."""
from hashlib import sha256
from io import BytesIO
import json
import os
from pathlib import Path


DEFAULT_CHECKPOINT_DIR = Path(__file__).resolve().parent / 'checkpoints'
WEIGHTS = ('policy_checkpoint.pt', 'chassis_chunk.pt')
TIMED_WEIGHTS = ('qualified.pt', 'runtime/waist_tracker.ts')


class CheckpointBundle:
    """Use an explicit directory, the environment override, or the installed release."""

    def __init__(self, directory=None, *, default_directory=None):
        if directory is None:
            directory = (os.environ.get('ASTRIBOT_POLICYIK_CHECKPOINT_DIR')
                         or default_directory or DEFAULT_CHECKPOINT_DIR)
        self.directory = Path(directory).expanduser().resolve()
        self._metadata = {name: (self.directory / name).read_bytes()
                          for name in ('release.json', 'experiment.json')}
        self.release = json.loads(self._metadata['release.json'])
        old = (self.release['stage'], self.release['mode'], self.release['wrist_only_gate_passed']) == (3, 'production', True)
        timed = (self.release['stage'] == 2 and self.release['mode'] == 'timed-flashsac'
                 and self.release.get('format') == 'policyik-timed-flashsac-v2'
                 and self.release['wrist_only_gate_passed'] is True
                 and self.release.get('preview_ticks') == 5)
        if not (old or timed):
            raise ValueError(f'Expected a verified dual-wrist PolicyIK release: {self.directory}')
        self.weights = TIMED_WEIGHTS if timed else WEIGHTS
        self.manifest = json.loads(self._metadata['experiment.json'])

    def copy_metadata(self, destination):
        """Record the exact configuration and release info used by this session."""
        for name, raw in self._metadata.items():
            (Path(destination) / name).write_bytes(raw)

    def open_weights(self, name):
        """Return the checked bytes that the model will actually deserialize."""
        if name not in self.weights:
            raise ValueError(f'Unknown PolicyIK checkpoint: {name}')
        path = self.directory / name
        raw = path.read_bytes()
        if sha256(raw).hexdigest() != self.release['sha256'][name]:
            raise ValueError(f'PolicyIK checkpoint SHA-256 mismatch: {path}')
        return BytesIO(raw)
