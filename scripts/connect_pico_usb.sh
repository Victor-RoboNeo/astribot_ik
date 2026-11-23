#!/usr/bin/env bash
# USB-only PICO transport; does not create a robot client or send commands.
set -euo pipefail
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  echo "Usage: bash scripts/connect_pico_usb.sh [adb-device-serial]"
  echo "Forward headset localhost:63901 to this PC's XRoboToolkit service over USB."
  exit 0
fi
if (( $# > 1 )); then
  echo "Expected at most one ADB device serial." >&2
  exit 2
fi
command -v adb >/dev/null || { echo "adb is missing; install Android Platform Tools." >&2; exit 1; }
pico_adb=()
if [[ -n "${1:-${ANDROID_SERIAL:-}}" ]]; then
  pico_adb=(-s "${1:-${ANDROID_SERIAL:-}}")
fi
if [[ "$(adb "${pico_adb[@]}" get-state)" != "device" ]]; then
  echo "Connect and authorize the PICO USB device first; use a serial if multiple devices are attached." >&2
  exit 1
fi
adb "${pico_adb[@]}" reverse tcp:63901 tcp:63901
adb "${pico_adb[@]}" reverse --list
echo "USB forward ready. Start PC Service on this PC."
echo "In PICO XRoboToolkit: Network -> Enter -> 127.0.0.1 -> Connect."
echo "Enable Controller and Send; disable Switch w/ A Button. Wi-Fi can remain off."
echo "After unplug/reboot, run this command again, then reconnect in the headset."
echo "Verify input: bash scripts/check_xr_input.sh --wait 30 --duration 60"
