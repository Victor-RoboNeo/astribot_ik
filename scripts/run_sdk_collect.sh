#!/usr/bin/env bash
set -e
collect_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
collect_mode="${1:?Usage: run_sdk_collect.sh simulation|real [collect options]}"
shift
source "${collect_root}/scripts/sdk_collect_env.sh" "$collect_mode"
cd "$collect_root"
exec "$ASTRIBOT_COLLECT_PYTHON" astribot_sdk_collect.py --backend "$collect_mode" "$@"
