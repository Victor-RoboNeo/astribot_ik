#!/usr/bin/env bash
set -e
collect_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$collect_root"
export PYTHONNOUSERSITE=1
exec "${ASTRIBOT_COLLECT_PYTHON:-${collect_root}/.tmp/mink-teleop-venv/bin/python}" -m teleop.xr_probe "$@"
