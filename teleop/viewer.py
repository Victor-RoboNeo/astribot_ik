"""MuJoCo camera setup and viewer lifecycle shared by playback and SDK feedback."""
from contextlib import contextmanager
import threading

import numpy as np


def set_camera(camera, robot=None, paths=None):
    camera.lookat[:] = [-0.1, 0.0, 0.85]
    camera.distance, camera.azimuth, camera.elevation = 2.5, 165, -15
    if robot is not None and robot.with_base and paths is not None:
        points = np.concatenate([np.asarray(p) for p in paths])
        start = robot.seed[robot.base_qadr:robot.base_qadr + 3]
        xy = np.vstack([points[:, :2], start[:2]])
        camera.lookat[:2] = (xy.min(axis=0) + xy.max(axis=0)) / 2 + [0.1, 0]
        camera.distance = max(3.2, 2.5 + float(np.max(np.ptp(xy, axis=0))))
        camera.azimuth, camera.elevation = 125, -20


@contextmanager
def managed_viewer(robot, key_callback):
    """Wait for MuJoCo's rendering workers before Python finalizes GLFW.

    launch_passive creates daemon threads; Handle.close only requests shutdown.
    This standalone process has no other Python worker producers during launch.
    Joining the workers created by launch prevents a native shutdown race.
    """
    import mujoco.viewer

    previous = set(threading.enumerate())
    viewer = mujoco.viewer.launch_passive(
        robot.model, robot.data, key_callback=key_callback,
        show_left_ui=False, show_right_ui=False,
    )
    workers = [thread for thread in threading.enumerate() if thread not in previous]
    try:
        yield viewer
    finally:
        viewer.close()
        for thread in workers:
            thread.join()
