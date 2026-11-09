#!/usr/bin/env bash
export TRSA_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export TRSA_WS="$TRSA_ROOT/ros2_ws"
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
if [ -f "$TRSA_WS/install/local_setup.bash" ]; then
    source "$TRSA_WS/install/local_setup.bash"
fi
