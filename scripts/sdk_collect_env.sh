#!/usr/bin/env bash
# Source with one argument: simulation | real. Does not create an SDK client.
_sdk_collect_mode="${1:?expected simulation or real}"
_sdk_collect_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "${_sdk_collect_root}/astribot_msgs/install/setup.bash"
export PYTHONNOUSERSITE=1 ROBOT_TYPE=T1
export PYTHONPATH="${_sdk_collect_root}/src:${PYTHONPATH:-}"
export ASTRIBOT_SIMU_ROOT="${_sdk_collect_root}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
case "$_sdk_collect_mode" in
  simulation)
    export ASTRIBOT_ON_SIMULATION_MODE=1
    export ROS_DOMAIN_ID="${ASTRIBOT_COLLECT_SIM_DOMAIN:-87}" ROS_LOCALHOST_ONLY=1
    mkdir -p "${_sdk_collect_root}/.tmp"
    export FASTRTPS_DEFAULT_PROFILES_FILE="${_sdk_collect_root}/.tmp/collect_loopback.xml"
    cat > "$FASTRTPS_DEFAULT_PROFILES_FILE" <<'EOF'
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"><transport_descriptors><transport_descriptor><transport_id>CollectLoopback</transport_id><type>UDPv4</type><interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList></transport_descriptor></transport_descriptors><participant profile_name="participant_profile" is_default_profile="true"><rtps><useBuiltinTransports>false</useBuiltinTransports><userTransports><transport_id>CollectLoopback</transport_id></userTransports></rtps></participant></profiles>
EOF
    ;;
  real)
    export ASTRIBOT_ON_SIMULATION_MODE=0
    export ROS_DOMAIN_ID="${ASTRIBOT_COLLECT_REAL_DOMAIN:-25}" ROS_LOCALHOST_ONLY=0
    case "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" in
      */collect_loopback.xml|*/sdk_loopback.xml) unset FASTRTPS_DEFAULT_PROFILES_FILE ;;
    esac
    ;;
  *) echo "expected simulation or real" >&2; return 2 ;;
esac
export ASTRIBOT_COLLECT_PYTHON="${ASTRIBOT_COLLECT_PYTHON:-${MINK_TELEOP_ENV:-${_sdk_collect_root}/.venv}/bin/python}"
unset _sdk_collect_mode _sdk_collect_root
