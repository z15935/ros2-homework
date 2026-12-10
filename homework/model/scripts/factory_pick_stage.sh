#!/bin/bash
set -eo pipefail
root="$HOME/Desktop/model"
mode="$1"
exec >"$root/results/factory_${mode}_stage.log" 2>&1
source /opt/ros/humble/setup.bash
source "$root/src/classic-gz-wpr_simulation/install/setup.bash"
if [ "$mode" = lidar ]; then
  export ROS_DOMAIN_ID=56 GAZEBO_MASTER_URI=http://127.0.0.1:11566
else
  export ROS_DOMAIN_ID=67 GAZEBO_MASTER_URI=http://127.0.0.1:11568
fi
export GAZEBO_MODEL_DATABASE_URI=''
unset FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_LOCALHOST_ONLY=1
pick_master="http://127.0.0.1:$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1])')"
source /usr/share/gazebo/setup.sh
export GAZEBO_MASTER_URI="$pick_master" GAZEBO_MODEL_DATABASE_URI=''
export DISPLAY=:0 XDG_RUNTIME_DIR="/run/user/$(id -u)"
for auth in "$XDG_RUNTIME_DIR"/.mutter-Xwaylandauth.*; do
  if test -r "$auth"; then export XAUTHORITY="$auth"; break; fi
done
export LIBGL_ALWAYS_SOFTWARE=1
timeout 12 xdpyinfo >/dev/null
echo DISPLAY_READY
share="$(ros2 pkg prefix --share wpr_simulation2)"
cd "$root"
export GAZEBO_PLUGIN_PATH="$root/scripts/factory_suction/build:${GAZEBO_PLUGIN_PATH:-}"
world=$(mktemp /tmp/factory-pick-XXXXXX.world)
python3 scripts/factory_pick_world.py "$share/worlds/model_factory.world" "$world"
gzserver --verbose "$world" -s libgazebo_ros_init.so -s libgazebo_ros_factory.so >"results/factory_${mode}_gazebo.log" 2>&1 &
server=$!
trap 'kill -TERM "${robot:-$server}" "$server" 2>/dev/null || true; rm -f -- "$world"' EXIT
echo "Gazebo master $GAZEBO_MASTER_URI, server $server"
timeout 150 bash -c 'until grep -q "Publishing states of gazebo models" "results/factory_$1_gazebo.log"; do sleep 2; done' _ "$mode"
if [ "$mode" = mani ]; then
  export FACTORY_ROBOT_MODEL="$root/scripts/wpb_factory_light.model"
  python3 scripts/light_pick.py "$share/models/wpb_home_mani.model" "$FACTORY_ROBOT_MODEL"
  launch_file="$root/scripts/spawn_wpb_mani.launch.py"
else
  launch_file="$share/launch/spawn_wpb_lidar.launch.py"
fi
ros2 launch "$launch_file" pose_x:=-8.8 pose_y:=-3.0 pose_theta:=0.0 >"results/factory_${mode}_robot.log" 2>&1 &
robot=$!
sleep 15
kill -0 "$server"
if [ "$mode" = mani ]; then
  timeout 240 bash -c 'until grep -q "Successfully loaded controller manipulator_controller into state active" results/factory_mani_robot.log; do sleep 2; done'
  echo CONTROLLER_READY
  FACTORY_CAMERA_USE_NATIVE_DDS=1 bash scripts/open_camera_gtk.sh
fi
python3 -u scripts/factory_perception.py "results/factory_${mode}_detection.png"
if [ "$mode" = mani ]; then
  python3 -u scripts/factory_pick.py || echo PICK_TEST_FAILED
  wait "$server"
fi
