#!/bin/bash
# Gazebo: the robot walks to the ball and kicks it. Stop with Ctrl+C.
#   bash run_sim.sh                               # easy start
#   bash run_sim.sh ball_x:=0.1 ball_y:=-0.15     # it has to turn first
#   bash run_sim.sh camera:=true                  # it finds the ball with its camera
#   bash run_sim.sh gui:=false                    # no window
here="$(dirname "$(readlink -f "$0")")"
ws="$(readlink -f "$here/../..")"
[ -d "$ws/install/humanoid_behavior" ] || { echo "First run:  bash setup.sh"; exit 1; }

# leftovers of an earlier run of this robot only
pkill -9 -f "football_field.sdf"
pkill -9 -f "/lib/humanoid_"

export GZ_IP=127.0.0.1           # Gazebo talks inside this computer only
. /opt/ros/jazzy/setup.bash
. "$ws/install/setup.bash"

camera="camera:=false"
case " $* " in *" camera:="*) camera="";; esac
cd "$here" && ros2 launch humanoid_behavior match_sim.launch.py $camera "$@" 2>&1 | tee match_log.txt
