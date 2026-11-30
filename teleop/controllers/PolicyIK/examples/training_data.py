#!/usr/bin/env python3
"""PolicyIK model import, task sampling, and binding a fresh stage-2 parent."""
from argparse import ArgumentParser
from hashlib import sha256
from importlib.metadata import version
import json
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory
from zipfile import ZipFile


EXPERIMENT = 'experiments/dual_arm_waist_fresh_20261122'
BASE_TRAIN_SHA = '20040a466c3dce3b56bf0ac84f51b7fde8e8f6793d7a763ee0eb5cabfc0047cd'
BASE_PARENT_SHA = 'beaa344a7064d04f039aed137506f0937c4b0e9443ab56b46a6c8a38fc7fa736'


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def read_json(path):
    return json.loads(path.read_text())


def import_model(args):
    import mujoco

    cfg = read_json(args.config)
    provenance = cfg['provenance']
    if cfg['robot'] != 'astribot_t1' or cfg['full_model'] != 'assets/full/scene.xml':
        raise ValueError('Use the Astribot T1 training experiment.json')
    if digest(args.wheel) != provenance['wheel_sha256']:
        raise ValueError('The wheel hash differs from the T1 training configuration')
    dest = args.out.resolve()
    if (dest / 'assets/full').exists() or (dest / 'configs/experiment.json').exists():
        raise FileExistsError('Use a new model workspace; existing assets/config are preserved')
    dest.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=dest, prefix='.model-') as scratch:
        assets = Path(scratch) / 'full'
        prefix = 'astribot_mujoco/assets/'
        with ZipFile(args.wheel) as wheel:
            for entry in wheel.infolist():
                if not entry.filename.startswith(prefix) or entry.is_dir():
                    continue
                relative = Path(entry.filename[len(prefix):])
                if relative.is_absolute() or '..' in relative.parts:
                    raise ValueError(f'Unsafe asset path: {entry.filename}')
                path = assets / relative
                path.parent.mkdir(parents=True, exist_ok=True)
                with wheel.open(entry) as src, path.open('xb') as dst:
                    shutil.copyfileobj(src, dst)
            home = json.loads(wheel.read('astribot_mujoco/config/sdk_home.json'))
            if home != cfg['home']:
                raise ValueError('SDK Home differs from the training configuration')
        scene = assets / 'scene.xml'
        if digest(scene) != provenance['full_xml_sha256']:
            raise ValueError('Native scene.xml hash mismatch')
        model = mujoco.MjModel.from_xml_path(str(scene))
        chassis = model.body('chassis_base')
        if chassis.jntnum.item() != 1 or model.jnt_type[chassis.jntadr.item()] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError('Native T1 chassis must have its free joint')
        for side in ('left', 'right'):
            part = cfg['parts'][side + '_arm']
            for name in part['joint_names']:
                model.joint(name)
            model.body(part['ee_body'])
            model.site(f'arm_{side}_tool')
        (dest / 'assets').mkdir(exist_ok=True)
        (dest / 'configs').mkdir(exist_ok=True)
        assets.rename(dest / 'assets/full')
        shutil.copyfile(args.config, dest / 'configs/experiment.json')
        print(json.dumps(dict(scene=str(dest / cfg['full_model']), nq=model.nq, nv=model.nv,
                              nu=model.nu, gravity=model.opt.gravity.tolist(), free_chassis=True), indent=2))


def sample(args):
    versions = (version('mujoco'), version('mujoco-warp'))
    if versions != ('3.16.0', '3.16.0'):
        raise RuntimeError(f'Use the matched training versions in TRAINING.md: got MuJoCo/Warp {versions}')
    import numpy as np
    import torch
    import warp as wp

    root = args.root.resolve()
    snapshot = root / EXPERIMENT / 'base_waist_arms_002/code'
    sys.path.insert(0, str(snapshot))
    from evaluation import evaluate
    from mobile_policy import MobilePolicy
    from world import World

    if args.worlds < 16 or args.worlds % 16 or args.ticks < 30:
        raise ValueError('Use worlds divisible by 16 and at least 30 policy ticks')
    if args.checkpoint is not None and args.stage != 3:
        raise ValueError('The physics replay example takes a stage-3 checkpoint')
    args.out.mkdir(parents=True, exist_ok=False)
    wp.config.kernel_cache_dir = str(root / 'experiments/composition_z_probe_20261116_001/runtime_cache/warp')
    torch.manual_seed(args.seed)
    world = World(root, args.worlds, args.device, physics_hz=210)
    tasks = world.targets.tasks(world.n, args.seed, args.stage)
    np.savez_compressed(args.out / 'tasks.npz', **tasks)
    summary = dict(stage=args.stage, seed=args.seed, cases=len(tasks['start']),
                   static_precheck_rejections=int(tasks['rejected']), physics_checked=False)
    if args.checkpoint is not None:
        saved = torch.load(args.checkpoint, map_location=world.device, weights_only=True)
        if (saved['stage'], saved['mode']) != (3, 'production'):
            raise ValueError('Use a validated stage-3 production checkpoint')
        model = MobilePolicy(world.home).to(world.device).eval()
        model.load_state_dict(saved['policy'], strict=True)
        trace = args.out / 'trace.npz'
        world.record_rejections = True
        evaluation = evaluate(world, model, tasks, 3, args.ticks, trace=trace)
        with np.load(trace, allow_pickle=False) as data:
            keep = data['accepted']
        kept = {key: value[keep] if np.ndim(value) > 0 else value for key, value in tasks.items()}
        np.savez_compressed(args.out / 'accepted_tasks.npz', source_index=np.flatnonzero(keep), **kept)
        summary.update(physics_checked=True, checkpoint_sha256=digest(args.checkpoint), evaluation=evaluation)
    result = json.dumps(summary, indent=2) + '\n'
    (args.out / 'report.json').write_text(result)
    print(json.dumps({key: summary[key] for key in ('stage', 'cases', 'static_precheck_rejections', 'physics_checked')}))
    if args.checkpoint is not None:
        print(json.dumps({key: evaluation[key] for key in ('safe', 'complete', 'strict_complete')}))


def bind_stage3(args):
    root = args.root.resolve()
    source = root / EXPERIMENT / 'base_waist_arms_002/code'
    parent = args.parent.resolve()
    checkpoint = parent / 'waist_arms_pass.pt'
    gate = read_json(parent / 'waist_gate.json')
    parent_hash = digest(checkpoint)
    if parent_hash != gate['checkpoint_sha256']:
        raise ValueError('Stage-2 checkpoint does not match its independent confirmation gate')
    if digest(source / 'train_mobile.py') != BASE_TRAIN_SHA:
        raise ValueError('Use the verified base_waist_arms_002 Trainer snapshot')
    fixed_path = "    root = (args.root/'experiments'/'dual_arm_waist_fresh_20261122').resolve()\n    if parent.parent != root or parent.name != 'waist_arms_002_braking':"
    bound_path = f'    if parent != Path({str(parent)!r}):'
    text = (source / 'train_mobile.py').read_text()
    if text.count(fixed_path) != 1 or text.count(BASE_PARENT_SHA) != 1:
        raise ValueError('Unexpected stage-3 source layout')
    text = text.replace(fixed_path, bound_path).replace(BASE_PARENT_SHA, parent_hash)
    compile(text, 'train_mobile.py', 'exec')
    args.out.mkdir(parents=True, exist_ok=False)
    for file in source.iterdir():
        if file.is_file() and file.suffix in ('.py', '.md'):
            shutil.copyfile(file, args.out / file.name)
    (args.out / 'train_mobile.py').write_text(text)
    receipt = dict(original_sha256=BASE_TRAIN_SHA, adapted_sha256=digest(args.out / 'train_mobile.py'),
                   parent=str(parent), parent_sha256=parent_hash)
    (args.out / 'parent_binding.json').write_text(json.dumps(receipt, indent=2) + '\n')
    print(json.dumps(receipt, indent=2))


def main():
    parser = ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    model = commands.add_parser('model', help='Extract and open the native free-chassis T1 model')
    model.add_argument('--wheel', type=Path, required=True)
    model.add_argument('--config', type=Path, required=True)
    model.add_argument('--out', type=Path, required=True)
    model.set_defaults(run=import_model)
    tasks = commands.add_parser('sample', help='Sample static tasks and optionally replay them in native physics')
    tasks.add_argument('--root', type=Path, required=True)
    tasks.add_argument('--out', type=Path, required=True)
    tasks.add_argument('--device', default='cuda:0')
    tasks.add_argument('--worlds', type=int, default=16)
    tasks.add_argument('--stage', type=int, choices=(1, 2, 3), default=3)
    tasks.add_argument('--seed', type=int, default=2026112317)
    tasks.add_argument('--ticks', type=int, default=210)
    tasks.add_argument('--checkpoint', type=Path)
    tasks.set_defaults(run=sample)
    bind = commands.add_parser('bind-stage3', help='Copy stage-3 code bound to a newly qualified stage-2 run')
    bind.add_argument('--root', type=Path, required=True)
    bind.add_argument('--parent', type=Path, required=True)
    bind.add_argument('--out', type=Path, required=True)
    bind.set_defaults(run=bind_stage3)
    args = parser.parse_args()
    args.run(args)


if __name__ == '__main__':
    main()
