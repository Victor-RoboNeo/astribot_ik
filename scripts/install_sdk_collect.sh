#!/usr/bin/env bash
set -e
collect_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$collect_root"
collect_toolkit="${XROBOTTOOLKIT_ROOT:-${collect_root}/../XRoboToolkit-Teleop-Sample-Python}"
collect_python="${ASTRIBOT_COLLECT_PYTHON:-${MINK_TELEOP_ENV:-${collect_root}/.venv}/bin/python}"
if [ ! -x "$collect_python" ]; then
  printf '%s\n' 'Run bash scripts/install_mink_teleop.sh to prepare the shared .venv first.' >&2
  exit 1
fi
if [ ! -f "$collect_toolkit/xrobotoolkit_teleop/common/data_logger.py" ]; then
  bash scripts/install_xrobotoolkit_collect.sh
fi
collect_wheels="${1:-${collect_root}/../astribot_sdk-v3.1.3-cp310-linux_x86_64}"
# The supplied SDK wheel pins NumPy 1.22.4; this simulator/Mink environment
# uses 1.26.4. Preserve that environment and install only the known SDK wheels.
# Only the exercised joint/FK APIs are runtime-tested in this combination.
"$collect_python" -m pip install --no-deps \
  "$collect_wheels/astribot_sdk-3.1.3-cp310-cp310-linux_x86_64.whl" \
  "$collect_wheels/astribot_link-2.21.1-cp310-cp310-linux_x86_64.whl" \
  "$collect_wheels/astribot_deps-1.4.0-cp310-cp310-linux_x86_64.whl"
"$collect_python" -m pip install 'msgpack==1.1.2' 'eclipse-zenoh==1.10.1' 'xrobotoolkit-sdk==1.1.0'
PYTHONNOUSERSITE=1 "$collect_python" - <<'PY'
from importlib.metadata import version
import zenoh
import xrobotoolkit_sdk
from teleop.sdk_backend import _deferred_control_client_type

assert version('astribot-link') == '2.21.1'
assert version('astribot-deps') == '1.4.0'
_deferred_control_client_type()
print('SDK 3.1.3, Link and XR bindings import OK; no robot client was constructed.')
PY
