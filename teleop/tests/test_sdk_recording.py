import json
from pathlib import Path
import pickle
import tempfile
import threading
import unittest

import h5py
import numpy as np

from teleop.sdk_collect import EpisodeWriter
from teleop.sdk_inputs import EVENT_A, EVENT_B, EVENT_X, EVENT_Y
from teleop.sdk_recording import XRSessionWriter
from teleop.inspect_sdk_episode import inspect_episode
from teleop.xrobotoolkit_bridge import file_sha256


class Logger:
    def __init__(self, log_dir):
        self.directory = Path(log_dir)
        self.directory.mkdir(parents=True)
        self.log_data = []
        self.saves = 0

    def add_entry(self, item):
        self.log_data.append(item)

    def save(self):
        self.saves += 1
        self.log_file = self.directory / f"chunk_{self.saves}.pkl"
        with self.log_file.open('wb') as f:
            pickle.dump(self.log_data, f)

    def reset(self):
        self.log_data = []


def frame(t, events=0, armed=False):
    pose = np.array([[0, 0, 0, 0, 0, 0, 1.]] * 2)
    return {'time/elapsed_s': float(t), 'time/read_start_ns': int(t * 1e9),
            'time/read_end_ns': int(t * 1e9) + 1, 'time/source_stamp_ns': np.ones(7, dtype=np.int64) * (int(t * 1e9) + 1),
            'time/submitted_ns': 0, 'state/sdk_position': np.zeros(25),
            'state/base_odometry': np.zeros(3), 'state/eef_pose': pose,
            'target/eef_pose': pose.copy(), 'action/sdk_position': np.zeros(14),
            'action/submitted': False, 'input/enabled': armed,
            'input/events': np.uint8(events), 'input/calibration_id': 1}


class RecordingTests(unittest.TestCase):
    def make_writer(self, tmp, logger=Logger):
        writer = XRSessionWriter(Path(tmp) / 'session', {'control_hz': 50, 'execute': False,
                                 'with_base': False}, logger, EpisodeWriter)
        (writer.path / 'model.mjb').write_bytes(b'test-model')
        (writer.path / 'provenance').mkdir()
        (writer.path / 'provenance/code.py').write_text('# test')
        writer.metadata['model_mjb_sha256'] = file_sha256(writer.path / 'model.mjb')
        return writer

    def test_no_recording_without_y(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = self.make_writer(tmp)
            writer.add(frame(0, EVENT_A, True))
            writer.add(frame(1, EVENT_B))
            writer.close('complete')
            self.assertFalse((writer.path / 'episode.h5').exists())
            self.assertFalse((writer.path / 'episodes').exists())
            self.assertEqual(writer.metadata['recordings'], [])

    def test_inspector_accepts_torso_and_base_command_layout(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = self.make_writer(tmp)
            writer.metadata.update(with_torso=True, with_base=True,
                                   command_names=['astribot_arm_left', 'astribot_arm_right',
                                                  'astribot_torso', 'astribot_chassis'])
            for t in range(2):
                values = frame(t, EVENT_Y)
                values['action/sdk_position'] = np.zeros(21)
                values['input/hand_enabled'] = np.array([t == 0, False])
                values['input/calibrated'] = True
                writer.add(values)
            writer.close('complete')
            saved = writer.path / writer.metadata['recordings'][0]['path']
            self.assertEqual(inspect_episode(saved)['frames'], 2)

    def test_y_save_x_discard_and_b_does_not_end_recording(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = self.make_writer(tmp)
            for t, event, armed in [(0, 0, False), (1, EVENT_Y, False), (2, EVENT_A, True),
                                    (3, EVENT_B, False), (4, EVENT_Y, False),
                                    (5, EVENT_X, False), (6, EVENT_Y, False), (7, EVENT_X, False),
                                    (8, EVENT_Y, False), (9, 0, False)]:
                writer.add(frame(t, event, armed))
            writer.close('aborted', 'operator exit')
            records = writer.metadata['recordings']
            self.assertEqual([r['status'] for r in records], ['complete', 'discarded', 'aborted'])
            self.assertEqual([r['frames'] for r in records], [4, 1, 2])
            saved = writer.path / records[0]['path']
            self.assertEqual(inspect_episode(saved)['frames'], 4)
            with h5py.File(saved / 'episode.h5') as f:
                np.testing.assert_array_equal(f['time/elapsed_s'][:], [0, 1, 2, 3])
                np.testing.assert_array_equal(f['input/events'][:], [EVENT_Y, EVENT_A, EVENT_B, EVENT_Y])
            self.assertEqual(len(list((writer.path / 'episodes').iterdir())), 1)
            self.assertTrue((writer.path / records[1]['path']).is_dir())
            self.assertTrue((writer.path / records[2]['path']).is_dir())

    def test_flush_failure_never_publishes_saved_episode(self):
        class BadLogger(Logger):
            def save(self):
                raise OSError('disk full')
        with tempfile.TemporaryDirectory() as tmp:
            writer = self.make_writer(tmp, BadLogger)
            writer.add(frame(0, EVENT_Y))
            writer.add(frame(1, EVENT_Y))
            with self.assertRaisesRegex(RuntimeError, 'disk full'):
                writer.close('complete')
            self.assertFalse((writer.path / 'episodes').exists())
            self.assertEqual(json.loads((writer.path / 'metadata.json').read_text())['status'], 'failed')

    def test_slow_save_does_not_block_feedback_thread(self):
        entered, release = threading.Event(), threading.Event()
        class SlowLogger(Logger):
            def save(self):
                entered.set()
                if not release.wait(3):
                    raise TimeoutError('test did not release save')
                super().save()
        with tempfile.TemporaryDirectory() as tmp:
            writer = self.make_writer(tmp, SlowLogger)
            writer.add(frame(0, EVENT_Y))
            writer.add(frame(1, EVENT_Y))
            try:
                self.assertTrue(entered.wait(2))
                # If this waits for disk flush, the test cannot reach release.set().
                writer.add(frame(2, EVENT_B))
                self.assertEqual(writer.count, 3)
            finally:
                release.set()
                writer.close('complete')


if __name__ == '__main__':
    unittest.main()
