"""Bounded recent control history for fault, cancellation and motion diagnostics."""
from collections import deque
import json
from pathlib import Path
import numpy as np


def json_value(value):
    if isinstance(value, np.ndarray):return value.tolist()
    if isinstance(value, np.generic):return value.item()
    if isinstance(value, dict):return {k:json_value(v) for k,v in value.items()}
    if isinstance(value, (list,tuple)):return [json_value(v) for v in value]
    return value


class DiagnosticBuffer:
    """Independent of Y/X demonstration recording; no image/video storage."""
    def __init__(self, hz, seconds=10):
        self.frames = deque(maxlen=max(1, int(hz*seconds)))

    def add(self, values, simulation_state=None):
        frame = {k:np.array(v, copy=True) for k,v in values.items()
                 if k.startswith(('time/', 'state/', 'action/', 'target/', 'tracking/', 'ik/', 'balance/', 'input/'))}
        if simulation_state:
            for key in ('ctrl','qacc','qfrc_actuator','chassis_sdk_position'):
                if simulation_state.get(key) is not None:
                    frame['physics/'+key] = np.array(simulation_state[key], copy=True)
        self.frames.append(frame)

    def save(self, directory, error, fault_state=None):
        directory = Path(directory)
        keys = set.intersection(*(set(frame) for frame in self.frames)) if self.frames else set()
        arrays = {key:np.stack([frame[key] for frame in self.frames]) for key in sorted(keys)
                  if len({frame[key].shape for frame in self.frames}) == 1}
        np.savez_compressed(directory/'fault_trace.npz', **arrays)
        details = {'schema':'astribot-fault-trace-v1', 'error':str(error),
                   'frames':len(self.frames), 'purpose':'diagnostic history, not a demonstration',
                   'fault_state':json_value(fault_state)}
        (directory/'fault_state.json').write_text(json.dumps(details, indent=2, allow_nan=False))
        return len(self.frames)
