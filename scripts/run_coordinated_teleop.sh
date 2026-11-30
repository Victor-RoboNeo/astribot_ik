#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "${root}/teleop/controllers/MINK/scripts/run_coordinated_teleop.sh" "$@"
