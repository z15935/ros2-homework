#!/bin/bash
root="$HOME/Desktop/model"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
if [ "${FACTORY_CAMERA_USE_NATIVE_DDS:-0}" = 1 ]; then
  unset FASTRTPS_DEFAULT_PROFILES_FILE
else
  export FASTRTPS_DEFAULT_PROFILES_FILE="$root/scripts/camera_udp.xml"
fi
export XDG_RUNTIME_DIR="/run/user/$(id -u)" WAYLAND_DISPLAY=wayland-0 GDK_BACKEND=wayland
export DBUS_SESSION_BUS_ADDRESS="unix:path=$XDG_RUNTIME_DIR/bus"
for pid in $(pgrep -u "$(id -u)" -f '^(/usr/bin/)?python3 -u /home/binggan/Desktop/model/scripts/(camera_gtk|factory_camera_live)\.py( |$)' || true); do
  kill -TERM "$pid" || true
done
nohup setsid /usr/bin/python3 -u "$root/scripts/camera_gtk.py" >"$root/results/camera_gtk.log" 2>&1 </dev/null &
