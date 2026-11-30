"""Atomic, simulation-only physics snapshots for balance and feedback rendering.

SDK planar chassis feedback cannot observe roll/pitch or wheel-ground contact.
This side channel is read-only; commands still go through the official SDK.
The writer runs on the physics thread after each env step, never on a competing
thread reading mutable MuJoCo arrays.
"""
import json
import hashlib
import os
from pathlib import Path
import time

import mujoco
import numpy as np

WHEELS = ('wheel_RF_Link', 'wheel_LF_Link', 'wheel_RR_Link', 'wheel_LR_Link')


class BalanceFault(RuntimeError):
    """No balance-verified command may be submitted for this state."""


CONTACT_DIAGNOSTIC_GAP_M = 0.0002  # Diagnostic classification only; never inhibits control.


def model_fingerprint(model):
    digest = hashlib.sha256()
    for name in ('body_mass', 'body_inertia', 'body_ipos', 'body_iquat', 'body_pos',
                 'body_quat', 'jnt_qposadr', 'jnt_dofadr', 'jnt_type'):
        digest.update(np.asarray(getattr(model, name)).tobytes())
    return digest.hexdigest()


class SimulationStateWriter:
    def __init__(self, model, path, chassis_control=None):
        self.model = model
        self.path = Path(path)
        self.sequence = 0
        self.chassis_control = chassis_control
        self.body = model.body('chassis_base').id
        self.floor = model.geom('floor').id
        if model.geom_type[self.floor] != mujoco.mjtGeom.mjGEOM_PLANE:
            raise BalanceFault('balance telemetry requires a planar floor')
        self.wheel_for_geom = {}
        wheel_ids = {model.body(name).id: name for name in WHEELS}
        for gid in range(model.ngeom):
            body = int(model.geom_bodyid[gid])
            while body:
                if body in wheel_ids:
                    self.wheel_for_geom[gid] = wheel_ids[body]
                    break
                body = int(model.body_parentid[body])
        self.pending = self.path.with_suffix('.pending')
        self.data = mujoco.MjData(model)
        self.fingerprint = model_fingerprint(model)

    def write(self, measured, chassis_position=None):
        m, d = self.model, self.data
        d.qpos[:] = measured.qpos; d.qvel[:] = measured.qvel
        mujoco.mj_forward(m, d)
        if not np.allclose(d.geom_xmat[self.floor].reshape(3, 3)[:, 2], [0, 0, 1]):
            raise BalanceFault('balance telemetry requires a horizontal floor')
        points, loads, gaps, wheels, loaded_wheels = [], [], [], set(), set()
        force_by_geom = {}
        force = np.zeros(6)
        for i, contact in enumerate(measured.contact):
            pair = (int(contact.geom1), int(contact.geom2))
            if self.floor not in pair:
                continue
            other = pair[1] if pair[0] == self.floor else pair[0]
            wheel = self.wheel_for_geom.get(other)
            if wheel is None:
                continue
            mujoco.mj_contactForce(m, measured, i, force)
            force_by_geom[other] = force_by_geom.get(other, 0.)+max(0., float(force[0]))
            if force[0] > .2:loaded_wheels.add(wheel)
        # Re-evaluate contact geometry at the same qpos as the snapshot. The
        # integrator's cached contacts can belong to the preceding substep.
        # Classify near-floor wheels for telemetry only. These measurements
        # do not reject snapshots or define the controller support polygon.
        # Keep cached loads separate from the coherent geometric distances.
        closest = np.zeros(6)
        min_gaps = {name:.01 for name in WHEELS}
        for gid, wheel in self.wheel_for_geom.items():
            if not m.geom_contype[gid] and not m.geom_conaffinity[gid]:continue
            distance = mujoco.mj_geomDistance(m, d, self.floor, gid, .01, closest)
            min_gaps[wheel] = min(min_gaps[wheel], float(distance))
            if distance <= CONTACT_DIAGNOSTIC_GAP_M and np.isfinite(closest).all():
                points.append(closest[:3].copy().tolist())
                loads.append(force_by_geom.get(gid, 0.));gaps.append(float(distance));wheels.add(wheel)
        self.sequence += 1
        value = {'schema': 'astribot-balance-state-v1', 'pid': os.getpid(),
                 'chassis_control': self.chassis_control,
                 'chassis_sdk_position': chassis_position,
                 'model_fingerprint': self.fingerprint,
                 'ros_domain_id': os.getenv('ROS_DOMAIN_ID'),
                 'monotonic_ns': time.monotonic_ns(), 'sequence': self.sequence,
                 'simulation_time_s': float(measured.time), 'nq': m.nq, 'nv': m.nv,
                 'qpos': d.qpos.tolist(), 'qvel': d.qvel.tolist(),
                 'ctrl': measured.ctrl.tolist(),
                 'qacc': measured.qacc.tolist(),
                 'qfrc_actuator': measured.qfrc_actuator.tolist(),
                 'com_world': d.subtree_com[self.body].tolist(),
                 'support_world': points, 'support_normal_forces_n': loads,
                 'support_gap_m': gaps, 'contact_gap_tolerance_m': CONTACT_DIAGNOSTIC_GAP_M,
                 'wheel_min_gap_m': min_gaps,
                 'support_wheels': sorted(wheels),
                 'loaded_wheels': sorted(loaded_wheels),
                 'ground_z': float(d.geom_xpos[self.floor, 2])}
        self.pending.write_text(json.dumps(value, allow_nan=False))
        self.pending.replace(self.path)


class SimulationStateReader:
    def __init__(self, path, model, timeout=.2):
        self.path, self.model, self.timeout = Path(path), model, timeout
        self.fingerprint = model_fingerprint(model)
        self.last_snapshot = None

    def read(self):
        try:
            value = json.loads(self.path.read_text())
            self.last_snapshot = value
            profile = json.loads((self.path.parent/'sdk_simulation_profile.json').read_text())
        except (FileNotFoundError, ValueError) as exc:
            raise BalanceFault('balance telemetry missing; restart with scripts/run_sdk_simulation.sh') from exc
        if (value.get('schema') != 'astribot-balance-state-v1' or value.get('pid') != profile.get('pid')
                or value.get('model_fingerprint') != self.fingerprint
                or str(value.get('ros_domain_id')) != os.getenv('ROS_DOMAIN_ID')
                or str(profile.get('ros_domain_id')) != os.getenv('ROS_DOMAIN_ID')):
            raise BalanceFault('balance telemetry identity/domain differs from running simulator')
        try:
            os.kill(int(value['pid']), 0)
        except (ProcessLookupError, PermissionError) as exc:
            raise BalanceFault('balance telemetry simulator is not alive') from exc
        age = (time.monotonic_ns()-value['monotonic_ns'])/1e9
        if not 0 <= age <= self.timeout:
            raise BalanceFault(f'balance telemetry stale ({age:.3f} s)')
        for name, length in (('qpos', self.model.nq), ('qvel', self.model.nv)):
            value[name] = np.asarray(value[name], dtype=float)
            if value[name].shape != (length,) or not np.isfinite(value[name]).all():
                raise BalanceFault(f'invalid simulation {name}')
        value['support_world'] = np.asarray(value['support_world'], dtype=float)
        if value['support_world'].shape == (0,):
            value['support_world'] = value['support_world'].reshape(0, 3)
        if value['support_world'].ndim != 2 or value['support_world'].shape[1] != 3 or not np.isfinite(value['support_world']).all():
            raise BalanceFault('invalid wheel contact coordinates')
        gaps = np.asarray(value.get('support_gap_m', []), dtype=float)
        if gaps.shape != (len(value['support_world']),) or not np.isfinite(gaps).all():
            raise BalanceFault('invalid wheel gap diagnostics')
        value['measured_contact_support_enforced'] = False
        value['age_s'] = age
        return value


def install_telemetry(factory_class, path):
    """Extend the existing launcher without modifying the vendor environment."""
    class ObservedFactory(factory_class):
        def simu_env_loop(self):
            wrapped = self.astribot_simu_env
            env = wrapped.unwrapped
            adapter = getattr(env, 'mecanum_adapter', None)
            controller = ({name: float(getattr(adapter, name)) for name in
                           ('vel_scale', 'vel_ff_scale', 'kd', 'pos_deadband', 'yaw_deadband')}
                          if adapter is not None else None)
            if controller is not None:
                controller['command_position_lead_s'] = float(env.control_dt)
            writer = SimulationStateWriter(env.model, path, controller)
            original_step = wrapped.step
            def observed_step(action):
                result = original_step(action)
                writer.write(env.data, adapter.read_chassis_pose() if adapter is not None else None)
                return result
            wrapped.step = observed_step
            super().simu_env_loop()
    return ObservedFactory
