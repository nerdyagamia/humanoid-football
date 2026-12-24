#!/bin/bash
# Installs the missing packages and builds the football robot in the ROS 2 workspace.
# Needs Ubuntu 24.04 with ROS 2 Jazzy.      bash setup.sh
here="$(dirname "$(readlink -f "$0")")"
ws="$(readlink -f "$here/../..")"          # <workspace>/src/humanoid-football
stop() { echo; echo "STOPPED: $1"; exit 1; }
[ "$(basename "$(dirname "$here")")" = src ] || stop "put this folder in the src folder of a ROS 2 workspace."
[ -f /opt/ros/jazzy/setup.bash ] || stop "ROS 2 Jazzy is not installed."
. /opt/ros/jazzy/setup.bash
cd "$ws" || exit 1
rosdep install --from-paths "$here/src" --ignore-src -y --rosdistro jazzy || stop "a package did not install. See the message above."
# runs the ball model; kept inside this project
[ -d "$here/vendor/onnxruntime" ] || python3 -m pip install -q --no-deps --target "$here/vendor" onnxruntime flatbuffers || stop "onnxruntime did not install."
colcon build --symlink-install --packages-select $(ls "$here/src") || stop "the build failed. See the text above."
echo; echo "DONE. Now run:  bash $here/run_sim.sh"
