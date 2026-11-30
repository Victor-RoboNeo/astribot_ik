"""Render SDK feedback in a process that never imports the vendor SDK.

SDK native libraries and GLFW/GLAD conflict when loaded into one process on the
tested host. A bounded mmap buffer also keeps rendering outside the control loop.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np


class SDKFeedbackViewer:
    def __init__(self, model_path, qpos, directory, balance_config=None):
        self.state_path = Path(directory) / '.viewer_state'
        self.log_path = Path(directory) / 'feedback_viewer.log'
        self.state = np.memmap(self.state_path, dtype='float64', mode='w+', shape=(len(qpos)+4,))
        self.state[:] = 0
        self.update(qpos)
        self.log = self.log_path.open('w')
        self.process = None
        self.model_path = model_path
        self.balance_config = balance_config

    def __enter__(self):
        env = dict(os.environ, MUJOCO_GL='glfw')
        try:
            command = [sys.executable, '-m', 'teleop.sdk_viewer',
                       '--model', str(self.model_path), '--state', str(self.state_path)]
            if self.balance_config is not None:
                command.extend(['--balance-config', str(self.balance_config)])
            self.process = subprocess.Popen(command,
                                            env=env, stdin=subprocess.DEVNULL, stdout=self.log, stderr=self.log)
            deadline = time.monotonic()+15
            while self.state[2] != 1:
                if self.process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f'feedback viewer failed to start; see {self.log_path}')
                time.sleep(.02)
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def update(self, qpos):
        self.state[0] += 1
        self.state[4:] = qpos
        self.state[0] += 1

    def is_running(self):
        if self.process.poll() is not None and self.state[1] != 1:
            raise RuntimeError(f'feedback viewer exited unexpectedly; see {self.log_path}')
        return self.state[1] != 1

    def __exit__(self, *args):
        self.state[3] = 1
        if self.process:
            try:
                self.process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                self.process.wait(timeout=4)
        self.log.close()
        self.state._mmap.close()
        self.state_path.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--state', type=Path, required=True)
    parser.add_argument('--balance-config', type=Path)
    args = parser.parse_args()
    import mujoco
    from types import SimpleNamespace
    from .viewer import managed_viewer, set_camera
    model = mujoco.MjModel.from_binary_path(str(args.model))
    data = mujoco.MjData(model)
    overlay = None
    if args.balance_config:
        from .controllers.MINK.balance_view import BalanceOverlay
        overlay = BalanceOverlay(model, args.balance_config)
    state = np.memmap(args.state, dtype='float64', mode='r+', shape=(model.nq+4,))
    original_rgba = model.geom_rgba.copy()
    transparent = False
    visual_meshes = model.geom_type == mujoco.mjtGeom.mjGEOM_MESH
    def transparency():
        model.geom_rgba[:] = original_rgba
        if transparent:
            model.geom_rgba[visual_meshes, 3] *= .42
    transparency()
    def key(k):
        nonlocal transparent
        if k in (27, ord('Q'), ord('q')):
            state[1] = 1
        elif k in (ord('T'), ord('t')):
            transparent = not transparent
            transparency()
    robot = SimpleNamespace(model=model, data=data)
    try:
        data.qpos[:] = state[4:]
        mujoco.mj_forward(model, data)
        with managed_viewer(robot, key) as viewer:
            set_camera(viewer.cam)
            if overlay:
                viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 3.2, 135, -20
            state[2] = 1
            while viewer.is_running() and not state[1] and not state[3]:
                sequence = state[0]
                q = state[4:].copy()
                if sequence == state[0] and int(sequence) % 2 == 0:
                    data.qpos[:] = q
                    mujoco.mj_forward(model, data)
                    if overlay:
                        with viewer.lock():
                            viewer.cam.lookat[:] = data.xpos[model.body('chassis_base').id]+[.1,0,.7]
                            overlay.draw(viewer.user_scn, data)
                    viewer.sync()
                time.sleep(1/30)
            state[1] = 1
    finally:
        state._mmap.close()


if __name__ == '__main__':
    main()
