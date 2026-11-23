#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
env_dir="${MINK_TELEOP_ENV:-${root}/.tmp/mink-teleop-venv}"
if [[ ! -x "${env_dir}/bin/python" ]]; then
    printf 'Run scripts/install_mink_teleop.sh and scripts/install_xrobotoolkit_collect.sh first.\n' >&2
    exit 1
fi
export PYTHONNOUSERSITE=1
export MUJOCO_GL="${MUJOCO_GL:-egl}"
exec "${env_dir}/bin/python" "${root}/astribot_collect.py" "$@"
