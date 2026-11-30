#!/usr/bin/env python3
"""Verify a PolicyIK release or assemble one from independent gate results."""
from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path
import shutil
import sys

# This example also runs on the training machine without the teleop package.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from checkpoint_bundle import CheckpointBundle, WEIGHTS


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def read_json(path):
    return json.loads(path.read_text())


def verify(args):
    bundle = CheckpointBundle(args.directory)
    for name in bundle.weights:
        bundle.open_weights(name)
    print(f"step={bundle.release['step']} verified_weights={len(bundle.weights)} directory={bundle.directory}")


def assemble(args):
    base = read_json(args.stage3 / 'base_gate.json')
    wrist = read_json(args.wrist_eval / 'wrist_only_gate.json')
    cfg = read_json(args.stage3 / 'training_manifest.json')
    weight = args.stage3 / 'base_waist_arms_pass.pt'
    model_hash = digest(weight)
    if (model_hash != base['checkpoint_sha256'] or model_hash != wrist['sha256'] or
            base['update'] != wrist['update'] or wrist['task_set'] != 'fresh' or
            not wrist['wrist_only_qualified'] or not wrist['lower_stage_qualified'] or
            base['new_target_paths'] < 200_000 or cfg['stage'] != 3 or cfg['smoke']):
        raise ValueError('Require the same production checkpoint in both independent gate files')
    if digest(args.config) != cfg['robot_config_sha256']:
        raise ValueError('The T1 training configuration does not match this checkpoint')
    args.out.mkdir(parents=True, exist_ok=False)
    for src, name in ((weight, WEIGHTS[0]), (args.chunk, WEIGHTS[1]), (args.config, 'experiment.json')):
        shutil.copyfile(src, args.out / name)
    release = dict(step=base['update'], stage=3, mode='production',
                   training_trajectories=base['new_target_paths'],
                   accepted_trajectories=base['qualified_training_paths'], wrist_only_gate_passed=True,
                   sha256={name: digest(args.out / name) for name in WEIGHTS})
    (args.out / 'release.json').write_text(json.dumps(release, indent=2) + '\n')
    print(json.dumps(release, indent=2))


def main():
    parser = ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True)
    verify_cmd = commands.add_parser('verify')
    verify_cmd.add_argument('directory', type=Path, nargs='?', help='Defaults to the runtime bundle directory')
    verify_cmd.set_defaults(run=verify)
    create_cmd = commands.add_parser('assemble')
    create_cmd.add_argument('--stage3', type=Path, required=True)
    create_cmd.add_argument('--wrist-eval', type=Path, required=True)
    create_cmd.add_argument('--chunk', type=Path, required=True)
    create_cmd.add_argument('--config', type=Path, required=True)
    create_cmd.add_argument('--out', type=Path, required=True)
    create_cmd.set_defaults(run=assemble)
    args = parser.parse_args()
    args.run(args)


if __name__ == '__main__':
    main()
