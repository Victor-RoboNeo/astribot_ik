#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd)"
python_bin="${PYTHON:-python3}"
env_dir="${MINK_TELEOP_ENV:-${root}/.venv}"
if [[ ! -x "${env_dir}/bin/python" ]]; then
    "${python_bin}" -m venv --system-site-packages "${env_dir}"
fi
PYTHONNOUSERSITE=1 "${env_dir}/bin/python" -m pip install -r "${root}/teleop/controllers/MINK/requirements.txt"
printf 'Ready: %s/bin/python %s/astribot_teleop.py --robot t1 --loop\n' "${env_dir}" "${root}"
