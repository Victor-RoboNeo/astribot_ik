"""Run the official simulator from SDK Home with a teleop chassis profile."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path

_INSTANCE_LOCK = None


def sdk_home_initial_positions(config):
    """Read the installed T1 profile without constructing an SDK client."""
    import yaml

    from .sdk_backend import require_sdk_313

    distribution = require_sdk_313()
    source = Path(distribution.locate_file(
        'astribot_sdk/robot_config/astribot_t1_v3/profile/robot_profile.yaml'))
    raw = source.read_bytes()
    home = yaml.safe_load(raw)['poses']['home']
    expected = set(config['robot_list']) - {'astribot_chassis'}
    if set(home) != expected:
        raise ValueError(f'SDK Home parts differ from T1 simulation: {set(home) ^ expected}')
    initial = {}
    for part, joints in zip(config['robot_list'], config['joint_names_list']):
        if part == 'astribot_chassis':
            continue  # Virtual SDK chassis joints have no scalar MJCF qpos.
        values = home.get(part, [0.0] * len(joints))
        if len(values) != len(joints):
            raise ValueError(f'SDK Home dimensions differ for {part}')
        for joint, value in zip(joints, values):
            value = float(value)
            if not math.isfinite(value):
                raise ValueError(f'Nonfinite SDK Home value: {joint}')
            # SDK gripper aperture and the MJCF linkage joint use different
            # units. Their zero coincides; fail if a future profile changes it.
            if 'gripper' in part and value != 0:
                raise ValueError('Nonzero SDK gripper Home requires an explicit unit conversion')
            initial[joint] = value
    return initial, {'name': 'sdk-home', 'robot_profile': 'astribot_t1_v3',
                     'sdk_version': distribution.version, 'source': str(source),
                     'source_sha256': hashlib.sha256(raw).hexdigest(),
                     'sdk_home': home}


def main():
    global _INSTANCE_LOCK
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', choices=('mujoco',), default='mujoco')
    parser.add_argument('--factory-chassis', action='store_true',
                        help='use the original simulator chassis gains/feedforward')
    parser.add_argument('--initial-pose', choices=('sdk-home', 'model-zero'), default='sdk-home',
                        help='simulation startup posture; does not command a real robot')
    parser.add_argument('--print-profile', action='store_true',
                        help='print resolved configuration without starting simulation')
    parser.add_argument('--headless', action='store_true', help='disable the MuJoCo viewer')
    parser.add_argument('--state-dir', type=Path,
                        help='publish profile and telemetry in an isolated directory')
    args = parser.parse_args()
    from simu_utils.config_loader import load_config
    # The original wheel controller differentiates commanded positions. Its
    # default FF=1 amplifies small IK corrections in the dynamic contact model.
    # This profile uses position feedback with lower gain; no repository config
    # is edited, and neither the SDK transport nor motor interface is replaced.
    overrides = {} if args.factory_chassis else {'omni': {'vel_scale': 3.0, 'vel_ff_scale': 0.0}}
    config, _ = load_config('t1', backend=args.backend, cli_overrides=overrides, verbose=False)
    if args.headless:
        config['mode'] = config['display']['mode'] = ''
    initial_profile = {'name': 'model-zero'}
    if args.initial_pose == 'sdk-home':
        initial, initial_profile = sdk_home_initial_positions(config)
        overrides['initial_joint_positions'] = initial
        config['initial_joint_positions'] = initial
    else:
        config['initial_joint_positions'] = {}
        overrides['initial_joint_positions'] = {}
    config['_disabled_sensors'] = []
    config['sim_profile'] = 'realtime'
    state_dir = args.state_dir or Path(os.environ['ASTRIBOT_SIMU_ROOT']) / '.tmp'
    path = state_dir / 'sdk_simulation_profile.json'
    profile = {'pid': os.getpid(), 'ros_domain_id': os.environ.get('ROS_DOMAIN_ID'),
               'backend': args.backend, 'chassis_model': config['chassis_model'],
               'overrides': overrides, 'model_path': config['model_path'],
               'initial_pose': initial_profile}
    if args.print_profile:
        print(json.dumps(profile, indent=2))
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    # Telemetry/profile paths are shared: two physics publishers would race and
    # make both SDK timestamps and balance snapshots inconsistent.
    import fcntl
    _INSTANCE_LOCK = (path.parent/'sdk_simulation.lock').open('a')
    try:
        fcntl.flock(_INSTANCE_LOCK, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        raise RuntimeError('SDK simulator already running in this workspace; close it before restarting') from exc
    (path.parent/'sdk_simulation.pid').write_text(str(os.getpid())+'\n')
    path.write_text(json.dumps(profile, indent=2))
    print('SDK teleop simulation profile:', json.dumps(profile), flush=True)
    from astribot_envs.astribot_envs_factory import AstribotEnvsFactory
    from .simulation_state import install_telemetry
    telemetry = path.parent / 'sdk_simulation_state.json'
    telemetry.unlink(missing_ok=True)
    install_telemetry(AstribotEnvsFactory, telemetry)().create_simulation_env(config)


if __name__ == '__main__':
    main()
