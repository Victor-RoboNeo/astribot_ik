"""Load the PolicyIK runtime settings without importing the solver."""
from dataclasses import dataclass
import json
import math
from pathlib import Path


DEFAULT_CONFIG = Path(__file__).resolve().parent / 'config' / 'teleop.json'


@dataclass(frozen=True)
class PolicyIKConfig:
    source: Path
    checkpoint_dir: Path | None
    replan_interval_s: float
    teleop_frame: str = 'world'


def load_config(path=None):
    source = Path(path).expanduser().resolve() if path is not None else DEFAULT_CONFIG
    data = json.loads(source.read_text())
    if not isinstance(data, dict) or data.keys() - {'checkpoint_dir', 'replan_interval_s', 'teleop_frame'}:
        raise ValueError(f'Invalid PolicyIK runtime settings in {source}')
    directory = None
    if 'checkpoint_dir' in data:
        value = data['checkpoint_dir']
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f'checkpoint_dir must be a nonempty path in {source}')
        directory = (source.parent / Path(value).expanduser()).resolve()
    interval = data.get('replan_interval_s', .20)
    if type(interval) not in (int, float) or not math.isfinite(interval) or interval <= 0:
        raise ValueError(f'replan_interval_s must be finite and positive in {source}')
    frame = data.get('teleop_frame', 'world')
    if frame not in ('world', 'flip_xy'):
        raise ValueError(f'teleop_frame must be world or flip_xy in {source}')
    return PolicyIKConfig(source, directory, float(interval), frame)
