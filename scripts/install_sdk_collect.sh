#!/usr/bin/env bash
set -e
collect_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$collect_root"
collect_toolkit="${XROBOTTOOLKIT_ROOT:-${collect_root}/../XRoboToolkit-Teleop-Sample-Python}"
if [ ! -x .tmp/mink-teleop-venv/bin/python ] || [ ! -f "$collect_toolkit/xrobotoolkit_teleop/common/data_logger.py" ]; then
  bash scripts/install_xrobotoolkit_collect.sh
fi
collect_wheels="${1:-${collect_root}/../astribot_sdk-v3.4.8-cp310-linux_x86_64}"
# The supplied SDK wheel pins NumPy 1.22.4; this simulator/Mink environment
# uses 1.26.4. Preserve that environment and install only the known SDK wheels.
# Only the exercised joint/FK APIs are runtime-tested in this combination.
.tmp/mink-teleop-venv/bin/python -m pip install --no-deps \
  "$collect_wheels/astribot_sdk-3.4.8-cp310-cp310-linux_x86_64.whl" \
  "$collect_wheels/astribot_link-3.1.7-cp310-cp310-linux_x86_64.whl" \
  "$collect_wheels/astribot_deps-1.4.0-cp310-cp310-linux_x86_64.whl"
.tmp/mink-teleop-venv/bin/python -m pip install 'msgpack==1.1.2' 'xrobotoolkit-sdk==1.1.0'
PYTHONNOUSERSITE=1 .tmp/mink-teleop-venv/bin/python - <<'PY'
import inspect
from astribot_sdk import Astribot
import xrobotoolkit_sdk
assert 'auto_acquire_control' in inspect.signature(Astribot).parameters
assert 'velocity' in inspect.signature(Astribot.set_joints_position).parameters
print('SDK and XR bindings import OK; no robot client was constructed.')
PY
