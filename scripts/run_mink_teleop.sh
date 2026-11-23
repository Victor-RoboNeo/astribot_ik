#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
env_dir="${MINK_TELEOP_ENV:-${root}/.tmp/mink-teleop-venv}"
if [[ ! -x "${env_dir}/bin/python" ]]; then
    printf 'Run first: conda activate astribot_simulation; bash %s/scripts/install_mink_teleop.sh\n' "${root}" >&2
    exit 1
fi
export PYTHONNOUSERSITE=1
exec "${env_dir}/bin/python" "${root}/astribot_teleop.py" "$@"
