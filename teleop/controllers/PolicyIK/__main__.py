"""Run PolicyIK wrist targets in a fresh official T1 MuJoCo simulation."""
from argparse import ArgumentParser
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import torch

from teleop.simulation_state import BalanceFault

from .controller import (DT, HZ, PACKAGE, XYZW_TO_WXYZ, PolicyIKController,
                         normalized_poses, simulation_domain)
from .official import compact_base, error_tools
from .wrist_policy import KIND


@contextmanager
def start_simulation(root, run_dir, domain, *, viewer):
    with (root / '.tmp' / f'policyik-domain-{domain}.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f'PolicyIK is already using ROS domain {domain}') from exc
        command = [sys.executable, '-u', '-m', 'teleop.sdk_simulation', '--state-dir', str(run_dir)]
        if not viewer:
            command.append('--headless')
        log_path = run_dir / 'simulation.log'
        with log_path.open('w') as log:
            process = subprocess.Popen(command, cwd=root, stdout=log, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 30.
                while time.monotonic() < deadline and process.poll() is None:
                    try:
                        state = json.loads((run_dir / 'sdk_simulation_state.json').read_text())
                        if (state['pid'] == process.pid and state['simulation_time_s'] >= .5
                                and len(state['support_wheels']) == 4):
                            break
                    except FileNotFoundError:
                        pass
                    time.sleep(.10)
                else:
                    raise RuntimeError(f'Official T1 simulator did not become ready; see {log_path}')
                yield
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=5.)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()


def read_input(path):
    with np.load(path, allow_pickle=False) as data:
        ts = np.asarray(data['time_s'], dtype=float)
        if ts.ndim != 1 or len(ts) < 2 or not np.isfinite(ts).all() or abs(ts[0]) > 1e-7 or np.any(np.diff(ts) <= 0):
            raise ValueError('time_s must start at zero and be strictly increasing')
        keys = [name for name in ('target_wrist_wxyz', 'target_tool_xyzw') if name in data]
        if len(keys) != 1:
            raise ValueError('Supply target_wrist_wxyz or the archived MINK target_tool_xyzw array')
        sdk_tool = keys[0] == 'target_tool_xyzw'
        poses = normalized_poses(data[keys[0]][..., XYZW_TO_WXYZ] if sdk_tool else data[keys[0]])
        if poses.shape != (len(ts), 2, 7):
            raise ValueError('The target array must have shape (len(time_s), 2, 7)')
        return ts - ts[0], poses, sdk_tool


def demo_input(name, ctl):
    start = ctl.measured_wrists()
    if name == 'home':
        return np.array([0., 2.]), np.stack([start, start]), False
    ts = np.arange(0, 6 + DT/2, DT)
    progress = np.clip((ts - 1.) / 3.5, 0., 1.)
    smooth = progress**2 * (3. - 2.*progress)
    poses = np.tile(start, (len(ts), 1, 1))
    poses[:, :, :3] += smooth[:, None, None] * np.array([[0., .024, .036], [0., -.024, .036]])
    return ts, poses, False


def resample(ts, poses, settle_s):
    duration = ts[-1] + settle_s
    times = np.arange(int(np.floor(duration / DT + 1e-8)) + 1) * DT
    if times[-1] < duration - 1e-8:
        times = np.append(times, duration)
    query = times.clip(0., ts[-1])
    out = np.empty((len(times), 2, 7))
    for side in range(2):
        for axis in range(3):
            out[:, side, axis] = np.interp(query, ts, poses[:, side, axis])
        rotations = Rotation.from_quat(poses[:, side, [4, 5, 6, 3]])
        q = Slerp(ts, rotations)(query).as_quat()
        out[:, side, 3:] = q[:, [3, 0, 1, 2]]
    return times, out


def tracking_metrics(rows, initial_base, duration):
    p, r = error_tools(rows.get('tracking_target', rows['target']), rows['actual'])
    raw_p, raw_r = error_tools(rows['target'], rows['actual'])
    last = rows['time_s'] >= duration - 1. - 1e-8
    base = np.vstack((initial_base, rows['base_world']))
    yaw = np.unwrap(base[:, 2])
    return {'peak_position_mm': p.max(axis=0).tolist(), 'peak_rotation_deg': r.max(axis=0).tolist(),
            'raw_live_target_peak_position_mm': raw_p.max(axis=0).tolist(),
            'raw_live_target_peak_rotation_deg': raw_r.max(axis=0).tolist(),
            'last_second_mean_position_mm': p[last].mean(axis=0).tolist() if last.any() else None,
            'last_second_mean_rotation_deg': r[last].mean(axis=0).tolist() if last.any() else None,
            'last_second_max_position_mm': p[last].max(axis=0).tolist() if last.any() else None,
            'last_second_max_rotation_deg': r[last].max(axis=0).tolist() if last.any() else None,
            'base_peak_mm': float(np.linalg.norm(base[:, :2] - base[0, :2], axis=1).max() * 1000.),
            'yaw_peak_deg': float(np.degrees(np.abs(yaw - yaw[0]).max())),
            'min_support_wheels': int(rows['wheels'].min()),
            'min_com_margin_mm': float(rows['com_margin_m'].min() * 1000.),
            'locked_torso_max_ref_drift_rad': float(np.max(np.abs(rows['locked_torso_ref_rad'] - rows['locked_torso_ref_rad'][0]))),
            'simulated_duration_s': float(rows['simulation_time_s'][-1] - rows['simulation_time_s'][0]),
            'tier_frames': {k: int(np.count_nonzero(rows['tier'] == i)) for i, k in enumerate(KIND)}
                           | {'unallocated': int(np.count_nonzero(rows['tier'] < 0))},
            'chunk_preferred_frames': int(np.count_nonzero(rows['chunk_preferred']))}


def play(args, run_dir, source):
    ctl = PolicyIKController(state_dir=run_dir, checkpoint_dir=args.checkpoint_dir)
    rows = []
    report = {'state': 'complete', 'case': args.input.stem if args.input else args.demo,
              'ros_domain': ctl.domain, 'policy_hz': HZ}
    try:
        with ctl:
            ts, poses, sdk_tool = source if source is not None else demo_input(args.demo, ctl)
            times, wanted = resample(ts, poses, args.settle_s)
            step = ctl.step_sdk_tools if sdk_tool else ctl.step
            world = ctl.world
            origin = compact_base(world.data, world.a.geometry.base)
            report.update(checkpoint_step=ctl.release['step'], checkpoint_sha256=ctl.release['sha256'],
                          input_delay_s=ctl.release.get('input_delay_s', 0.),
                          duration_s=float(times[-1]), target_frame='sdk_tool' if sdk_tool else 'wrist_link_7',
                          nominal_ticks=len(times))
            i, t0 = 0, time.monotonic()
            while i < len(times):
                # Under load preserve source speed instead of stretching the motion.
                i = min(len(times) - 1, max(i, int((time.monotonic() - t0) / DT)))
                sample = step(*wanted[i])
                rows.append(dict(sample, time_s=times[i], target=wanted[i], tick=i))
                i += 1
    except BalanceFault as exc:
        report.update(state='balance_stop', failure=str(exc))
    except Exception as exc:
        report.update(state='error', failure=f'{type(exc).__name__}: {exc}')
    finally:
        report['ticks'] = len(rows)
        if ctl.world is not None:
            report['guard_commands'] = ctl.world.command_counts
        if rows:
            trace = {key: np.asarray([row[key] for row in rows]) for key in rows[0]}
            report.update(tracking_metrics(trace, origin, report['duration_s']))
            np.savez_compressed(run_dir / 'trace.npz', **trace)
        (run_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        print(json.dumps(report, indent=2, allow_nan=False), flush=True)
    return 0 if report['state'] == 'complete' else 1


def main():
    parser = ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--demo', choices=('home', 'dual-arm', 'mobile'), default='dual-arm')
    group.add_argument('--input', type=Path, help='Timed dual wrist track (.npz)')
    parser.add_argument('--settle-s', type=float, default=0., help='Seconds to hold the final target')
    parser.add_argument('--viewer', action='store_true', help='Show the official MuJoCo viewer on this host')
    parser.add_argument('--checkpoint-dir', type=Path, help='Verified release directory (default: teleop config)')
    args = parser.parse_args()
    if not np.isfinite(args.settle_s) or args.settle_s < 0.:
        parser.error('--settle-s must be finite and nonnegative')
    root = Path(os.environ['ASTRIBOT_SIMU_ROOT'])
    domain = simulation_domain()
    path = args.input if args.input else (PACKAGE / 'examples' / 'mobile.npz' if args.demo == 'mobile' else None)
    source = read_input(path) if path else None
    torch.set_num_threads(1)
    run_dir = Path(tempfile.mkdtemp(prefix='policyik-run.', dir=root / '.tmp'))
    print(f'PolicyIK run directory: {run_dir}', flush=True)
    with start_simulation(root, run_dir, domain, viewer=args.viewer):
        return play(args, run_dir, source)


if __name__ == '__main__':
    sys.exit(main())
