#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../../../.."
exec bash scripts/run_sdk_collect.sh simulation --ik-backend mink --source xr \
  --with-base --with-torso --limit-policy urdf --motion-profile coordinated \
  --scale 0.5 --hz 30 --execute --viewer --xr-startup-timeout 3600 "$@"
