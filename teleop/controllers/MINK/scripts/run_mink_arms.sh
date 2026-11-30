#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<'EOF'
Usage: bash scripts/run_mink_arms.sh simulation|real [options]

Pico teleoperation with MINK direct IK for the two arms. Defaults to preview.
  A: calibrate; grip: follow; B: stop and return both arms to SDK Home.
  Y: start/save recording; X: discard the current recording.
  --execute                 Acquire the two arms and send position commands
  --scale FLOAT             XR translation multiplier (default: 0.5)
  --viewer                  Show the SDK feedback viewer
  --hz FLOAT                Command rate (default: 125 Hz, maximum: 125 Hz)
  --arm-dynamics-profile bounded|soft
                            bounded adds 4/80 software A/J caps (default);
                            soft uses velocity continuity without hard software A/J caps.
  --arm-velocity-profile configured|model
                            model uses each arm joint's URDF speed limits; overrides
                            --max-arm-velocity/--max-wrist-velocity (default: configured)
  --max-arm-velocity FLOAT  Shoulder/elbow speed cap in rad/s (default: 0.5)
  --max-wrist-velocity FLOAT
                            Joint 5/6/7 speed cap in rad/s (default: 1.5)
  --duration SECONDS        Stop after this time
  --output PATH             Write the session to a new directory
  --xr-startup-timeout SEC  Wait for valid Pico input (default: 15 s)
  --xr-rotation R00 ... R22 Set the row-major XR-to-chassis rotation
  --sdk-chassis-transform X Y Z QX QY QZ QW
                            Set the SDK-from-model calibration
  --sim-state-dir PATH      Match the simulator state directory (simulation)
  --match-real-arms         Use the real arms' MINK SDK feedback path (simulation)
  --limit-policy urdf       Use native joint limits (simulation; default: guarded)
  --ip HOST                 SDK host address (real)
EOF
}

fail() {
    printf 'MINK arms: %s\n' "$1" >&2
    usage >&2
    exit 2
}

case "${1:-}" in
    simulation|real) mode="$1"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) fail 'choose simulation or real as the first argument' ;;
esac

# Reject abbreviated options and keep backend, input, solver and command groups fixed.
# The limit policy can only be overridden in simulation.
for arg in "$@"; do
    option="${arg%%=*}"
    case "$option" in
        -h|--help) usage; exit 0 ;;
        --execute|--scale|--viewer|--hz|--arm-dynamics-profile|--arm-velocity-profile|--max-arm-velocity|--max-wrist-velocity|--duration|--output|--xr-startup-timeout|--xr-rotation|--sdk-chassis-transform) ;;
        --sim-state-dir|--match-real-arms|--limit-policy) [[ "$mode" == simulation ]] || fail "$option requires simulation" ;;
        --ip) [[ "$mode" == real ]] || fail "$option requires real" ;;
        --*) fail "unsupported option: $option" ;;
    esac
done

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd)"
exec bash "${root}/scripts/run_sdk_collect.sh" "$mode" \
    --ik-backend mink --source xr --motion-profile auto --limit-policy guarded --scale 0.5 --hz 125 --max-wrist-velocity 1.5 "$@"
