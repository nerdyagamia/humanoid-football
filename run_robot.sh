#!/bin/bash
# The real robot: find the ball and kick it. Nothing moves until you press s in the window.
#   bash run_robot.sh                     # on the floor
#   bash run_robot.sh fixed_base:=true    # hung up or on a stand: it only kicks
here="$(dirname "$(readlink -f "$0")")"
ws="$(readlink -f "$here/../..")"
[ -d "$ws/install/humanoid_hardware" ] || { echo "First run:  bash setup.sh"; exit 1; }
. /opt/ros/jazzy/setup.bash
. "$ws/install/setup.bash"
cd "$here" && ros2 launch humanoid_hardware robot.launch.py "$@" 2>&1 | tee robot_log.txt
