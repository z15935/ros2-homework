#!/bin/bash
set -Eeo pipefail
cd "$HOME/Desktop/model"
exec 9>"$HOME/.cache/factory-delivery.lock"
flock -n 9 || { echo "Another factory delivery is already running"; exit 1; }
run=$(mktemp -d "$PWD/results/delivery-$(date +%Y%m%d-%H%M%S)-XXXXXX")
printf '%s\n' "$run" > /tmp/factory-delivery-latest
exec >"$run/launch.log" 2>&1
source /opt/ros/humble/setup.bash
source src/classic-gz-wpr_simulation/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 RCUTILS_COLORIZED_OUTPUT=0
unset FASTRTPS_DEFAULT_PROFILES_FILE
export DISPLAY=:0 XDG_RUNTIME_DIR="/run/user/$(id -u)" LIBGL_ALWAYS_SOFTWARE=1
for auth in "$XDG_RUNTIME_DIR"/.mutter-Xwaylandauth.*; do
  if test -r "$auth"; then export XAUTHORITY="$auth"; break; fi
done
timeout 10 xdpyinfo >/dev/null
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_DATABASE_URI=''
export GAZEBO_MASTER_URI="http://127.0.0.1:$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1])')"
export GAZEBO_PLUGIN_PATH="$PWD/scripts/factory_suction/build:${GAZEBO_PLUGIN_PATH:-}"
share=$(ros2 pkg prefix --share wpr_simulation2)
python3 scripts/factory_pick_world.py "$share/worlds/model_factory.world" "$run/delivery.world"
python3 - "$run/delivery.world" "${FACTORY_BOX_Y_OFFSET:-0}" "${FACTORY_BOX_MARKER:-1}" <<'PY'
import sys
import xml.etree.ElementTree as ET
path, shift, marker = sys.argv[1:]
tree = ET.parse(path)
for name in ('factory_pedestal', 'factory_sample'):
    pose = tree.find(f".//model[@name='{name}']/pose")
    coords = pose.text.split()
    coords[1] = str(float(coords[1]) + float(shift))
    pose.text = ' '.join(coords)
if marker == '0':
    link = tree.find(".//model[@name='factory_sample']/link")
    link.remove(link.find("visual[@name='magenta_label']"))
tree.write(path)
PY
export FACTORY_ROBOT_MODEL="$run/robot.model"
python3 scripts/light_pick.py "$share/models/wpb_home_mani.model" "$FACTORY_ROBOT_MODEL"
python3 - "$share/config/nav2_params.yaml" "$run/nav2.yaml" <<'PY'
import sys
from pathlib import Path
import yaml
src, dest = map(Path, sys.argv[1:])
config = yaml.safe_load(src.read_text())
bt = config['bt_navigator']['ros__parameters']
bt['default_server_timeout'] = 1000
bt['bt_loop_duration'] = 30
bt['wait_for_service_timeout'] = 5000
controller = config['controller_server']['ros__parameters']
controller['movement_time_allowance'] = 25.0
for key in ('progress_checker', 'progress_checker_plugin'):
    if isinstance(controller.get(key),dict):
        controller[key]['movement_time_allowance'] = 25.0
controller['controller_frequency'] = 7.0
controller['general_goal_checker']['yaw_goal_tolerance'] = .12
dest.write_text(yaml.safe_dump(config))
PY
pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  sleep 4
  for pid in "${pids[@]}"; do kill -KILL "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; done
}
trap 'printf "Launch error %d at line %d\n" "$?" "$LINENO"' ERR
trap cleanup EXIT
trap 'exit 130' INT TERM
gzserver --verbose "$run/delivery.world" -s libgazebo_ros_init.so -s libgazebo_ros_factory.so >"$run/gazebo.log" 2>&1 9>&- &
pids+=("$!")
timeout 75 bash -c 'until grep -q "Publishing states of gazebo models" "$1"; do sleep 2; done' _ "$run/gazebo.log"
ros2 launch "$PWD/scripts/spawn_wpb_mani.launch.py" "pose_x:=${FACTORY_SPAWN_X:--6}" "pose_y:=${FACTORY_SPAWN_Y:--0.5}" pose_theta:=0 >"$run/robot.log" 2>&1 9>&- &
pids+=("$!")
timeout 200 bash -c 'until grep -q "Successfully loaded controller manipulator_controller into state active" "$1"; do sleep 2; done' _ "$run/robot.log"
export WAYLAND_DISPLAY=wayland-0 GDK_BACKEND=wayland
export DBUS_SESSION_BUS_ADDRESS="unix:path=$XDG_RUNTIME_DIR/bus"
WPB_CAMERA_EVIDENCE_DIR="$run" python3 -u scripts/camera_gtk.py >"$run/camera.log" 2>&1 9>&- &
pids+=("$!")
if [[ "${FACTORY_DELIVERY_GUI:-0}" = 1 ]]; then
  gzclient >"$run/gui.log" 2>&1 9>&- &
  pids+=("$!")
fi
ros2 launch nav2_bringup bringup_launch.py "map:=$PWD/maps/factory_latest.yaml" use_sim_time:=true "params_file:=$run/nav2.yaml" >"$run/nav2.log" 2>&1 9>&- &
pids+=("$!")
timeout 120 bash -c 'until grep -q "lifecycle_manager_navigation.*Managed nodes are active" "$1"; do sleep 2; done' _ "$run/nav2.log"
echo 'NAV2_READY'
status=0
python3 -u scripts/factory_delivery.py --evidence "$run" --spawn "${FACTORY_SPAWN_X:--6}" "${FACTORY_SPAWN_Y:--0.5}" 0 "$@" >"$run/mission.jsonl" 2>&1 || status=$?
printf '%s\n' "$status" >"$run/exit-status"
exit "$status"
