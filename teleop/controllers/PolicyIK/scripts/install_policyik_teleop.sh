#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd)"
python_bin="${ASTRIBOT_COLLECT_PYTHON:-${MINK_TELEOP_ENV:-${root}/.venv}/bin/python}"
usage() {
    printf '%s\n' 'Usage: bash scripts/install_policyik_teleop.sh [--check]' \
        'Install PolicyIK in the shared Python 3.10 .venv.' \
        'Use --check to verify the environment and configured weights without installing.'
}
if [[ $# -gt 1 ]]; then usage >&2; exit 2; fi
case "${1:-}" in
    -h|--help) usage; exit 0 ;;
    --check|'') ;;
    *) usage >&2; exit 2 ;;
esac
if ! command -v "$python_bin" >/dev/null; then
    printf '%s\n' 'Install the shared SDK teleoperation environment first (see README.md).' >&2
    exit 1
fi
cd "$root"
export PYTHONNOUSERSITE=1
"$python_bin" - <<'CHECK'
from importlib.metadata import PackageNotFoundError, version
import sys

from teleop.controllers.PolicyIK.checkpoint_bundle import CheckpointBundle, WEIGHTS
from teleop.controllers.PolicyIK.configuration import load_config
from teleop.sdk_backend import require_sdk_313

if sys.version_info[:2] != (3, 10):
    raise SystemExit('PolicyIK SDK teleoperation requires the Python 3.10 SDK environment.')
require_sdk_313()
for package in ('mink', 'daqp', 'mujoco', 'scipy', 'xrobotoolkit-sdk', 'eclipse-zenoh'):
    try:
        version(package)
    except PackageNotFoundError:
        raise SystemExit(f'Missing {package}; follow the shared SDK teleoperation install in README.md.') from None
config = load_config()
bundle = CheckpointBundle(default_directory=config.checkpoint_dir)
for name in bundle.weights:
    bundle.open_weights(name)
print(f"Verified {len(bundle.weights)} PolicyIK weights (step {bundle.release['step']}): {bundle.directory}", flush=True)
CHECK
# Reuse an importable 2.6.0 build without resolving its CUDA dependencies again.
if [[ "${1:-}" != --check ]] && ! "$python_bin" -c \
    'import torch; raise SystemExit(torch.__version__.split("+", 1)[0] != "2.6.0")' >/dev/null 2>&1; then
    "$python_bin" -m pip install --disable-pip-version-check \
        --index-url https://download.pytorch.org/whl/cpu \
        -r "${root}/teleop/controllers/PolicyIK/requirements.txt"
fi
"$python_bin" - <<'CHECK'
import torch
from teleop.controllers.PolicyIK.sdk_ik import SDKPolicyIK

if torch.__version__.split('+', 1)[0] != '2.6.0':
    raise SystemExit('Expected PyTorch 2.6.0; run scripts/install_policyik_teleop.sh.')
print(f'PolicyIK ready: {SDKPolicyIK.__name__} with PyTorch {torch.__version__}')
CHECK
