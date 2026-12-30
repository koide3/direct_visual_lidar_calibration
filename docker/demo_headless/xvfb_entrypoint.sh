#!/bin/bash
# Start a virtual display (the programs always create an OpenGL window) and run the command.
set -e
Xvfb :99 -screen 0 1920x1080x24 +extension GLX >/dev/null 2>&1 &
xvfb_pid=$!
trap 'kill "$xvfb_pid" 2>/dev/null || true' EXIT
export DISPLAY=:99
for _ in $(seq 50); do [ -e /tmp/.X11-unix/X99 ] && break; sleep 0.1; done
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
"$@"
