#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export ASTRIBOT_COLLECT_SIM_DOMAIN="${ASTRIBOT_POLICYIK_DOMAIN:-96}"
if [[ ! "$ASTRIBOT_COLLECT_SIM_DOMAIN" =~ ^(0|[1-9][0-9]*)$ ]]; then
    echo 'ASTRIBOT_POLICYIK_DOMAIN must be a dedicated numeric ROS domain' >&2
    exit 2
fi
source "${root}/scripts/sdk_collect_env.sh" simulation
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
# Resolve relative trajectory arguments in the caller's directory.
export PYTHONPATH="${root}:${PYTHONPATH}"
exec "$ASTRIBOT_COLLECT_PYTHON" -u -m teleop.controllers.PolicyIK "$@"
