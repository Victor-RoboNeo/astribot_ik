#!/usr/bin/env bash
set -e
collect_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${collect_root}/scripts/sdk_collect_env.sh" simulation
cd "$collect_root"
exec "$ASTRIBOT_COLLECT_PYTHON" -m teleop.sdk_simulation "$@"
