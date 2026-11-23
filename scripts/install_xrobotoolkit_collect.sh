#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
env_dir="${MINK_TELEOP_ENV:-${root}/.tmp/mink-teleop-venv}"
xr_root="${XROBOTTOOLKIT_ROOT:-${root}/../XRoboToolkit-Teleop-Sample-Python}"
revision="79e5cb8a56e3455515ce1b476e993c764ec58739"
if [[ ! -x "${env_dir}/bin/python" ]]; then
    printf 'Run scripts/install_mink_teleop.sh first.\n' >&2
    exit 1
fi
if [[ ! -e "${xr_root}" ]]; then
    git init -q "${xr_root}"
    git -C "${xr_root}" remote add origin https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python.git
    git -C "${xr_root}" fetch -q --depth 1 origin "${revision}"
    git -C "${xr_root}" checkout -q --detach FETCH_HEAD
fi
actual="$(git -C "${xr_root}" rev-parse HEAD)"
if [[ "${actual}" != "${revision}" ]]; then
    printf 'Existing XRoboToolkit checkout differs from the pinned revision; set XROBOTTOOLKIT_ROOT to a new directory.\n' >&2
    exit 1
fi
export PYTHONNOUSERSITE=1
"${env_dir}/bin/python" -m pip install --progress-bar off -r "${root}/teleop/collection_requirements.txt"
PYTHONPATH="${xr_root}${PYTHONPATH:+:${PYTHONPATH}}" "${env_dir}/bin/python" -c \
    'import h5py, cv2; from xrobotoolkit_teleop.common.data_logger import DataLogger; print("XRoboToolkit collector dependencies ready")'
