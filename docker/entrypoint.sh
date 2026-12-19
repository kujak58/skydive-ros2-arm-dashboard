#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
# The ROS-free core (skydive_b601), straight from the source
export PYTHONPATH="/ws/src/skydive_b601_demo:$PYTHONPATH"
exec "$@"
