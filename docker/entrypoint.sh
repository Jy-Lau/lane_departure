#!/bin/bash

if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
    echo "Sourced ROS 2 Humble"
if [ -f "/lane_departure/install/setup.bash" ]; then
    source /lane_departure/install/setup.bash
    echo "Sourced Lane Departure"
fi

exec "$@"
