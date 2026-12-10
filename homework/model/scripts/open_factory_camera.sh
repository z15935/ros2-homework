#!/bin/bash
set -e
root="$HOME/Desktop/model"
exec >>"$root/results/factory_camera_start.log" 2>&1
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 DISPLAY=:0 QT_QPA_PLATFORM=xcb
export FASTRTPS_DEFAULT_PROFILES_FILE="$root/scripts/camera_udp.xml"
export XDG_RUNTIME_DIR="/run/user/$(id -u)"
export DBUS_SESSION_BUS_ADDRESS="unix:path=$XDG_RUNTIME_DIR/bus"
for auth in "$XDG_RUNTIME_DIR"/.mutter-Xwaylandauth.*; do
    if test -r "$auth"; then export XAUTHORITY="$auth"; break; fi
done
nohup setsid python3 -u "$root/scripts/factory_camera_live.py" "$@" >>"$root/results/factory_camera_live.log" 2>&1 </dev/null &
echo $! >"$root/results/factory_camera_live.pid"
