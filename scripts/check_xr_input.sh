#!/usr/bin/env bash
set -e
collect_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$collect_root"
export PYTHONNOUSERSITE=1
exec "${ASTRIBOT_COLLECT_PYTHON:-${MINK_TELEOP_ENV:-${collect_root}/.venv}/bin/python}" -m teleop.xr_probe "$@"
