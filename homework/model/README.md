# WPB 工厂物流仿真

在 Gazebo 工厂场景中使用 WPB 完成 SLAM 建图、Nav2 导航、Kinect RGB-D 定位和跨工位搬运。单次任务会自动取走带洋红色标记的 BOX-P01，带货导航到卸货区并释放，同时显示实时相机画面。

## 运行环境

已验证组合为 VMware 中的 Ubuntu 22.04 桌面版（x86-64）、ROS 2 Humble、Gazebo Classic 11.10.2、GNOME Wayland 和 GTK 3。请在已登录的 Ubuntu 桌面终端运行。当前脚本依赖项目路径 `~/Desktop/model`、ROS 路径 `/opt/ros/humble`、XWayland 显示 `:0` 和 Wayland 套接字 `wayland-0`。

从本项目的仓库页面复制克隆地址，克隆至 `~/Desktop/model`，并确认根目录中直接包含 `maps/`、`scripts/` 和 `src/`。系统安装参见 [ROS 2 Humble Ubuntu 文档](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)。仿真依赖 Gazebo Classic 11 的插件接口。[Gazebo Classic 官方说明](https://classic.gazebosim.org/)

## 安装依赖

在已配置 Ubuntu 和 ROS 软件源的环境中执行。所列软件包覆盖工作空间、仿真吸附插件、控制器及相机窗口。

```
sudo apt install git build-essential cmake python3-colcon-common-extensions \
  gazebo libgazebo-dev libopencv-dev x11-utils gir1.2-gtk-3.0 \
  python3-gi python3-numpy python3-opencv python3-yaml \
  ros-humble-ros-base ros-humble-ament-cmake-python \
  ros-humble-rosidl-default-generators ros-humble-angles \
  ros-humble-urdf ros-humble-xacro ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control ros-humble-controller-manager \
  ros-humble-joint-state-broadcaster ros-humble-joint-trajectory-controller \
  ros-humble-joint-state-publisher ros-humble-robot-state-publisher \
  ros-humble-tf2-geometry-msgs ros-humble-tf2-ros \
  ros-humble-nav2-bringup ros-humble-nav2-map-server ros-humble-nav2-msgs \
  ros-humble-cv-bridge ros-humble-image-transport \
  ros-humble-pcl-conversions ros-humble-pcl-ros ros-humble-visualization-msgs \
  ros-humble-slam-toolbox ros-humble-rviz2 ros-humble-teleop-twist-keyboard
```

## 编译与运行

```bash
cd ~/Desktop/model
source /opt/ros/humble/setup.bash
mkdir -p results
cd src/classic-gz-wpr_simulation
cp ../../maps/factory_latest.{yaml,pgm} src/wpr_simulation2/maps/
colcon build --symlink-install --packages-select wpr_simulation2 factory_tasks
source install/setup.bash
ros2 pkg prefix wpr_simulation2
ros2 pkg prefix factory_tasks

cd ~/Desktop/model
bash scripts/factory_suction/build_suction.sh
test -s scripts/factory_suction/build/libfactory_suction.so
```

软件包路径应指向当前工作空间的 `install/`。插件构建成功后，`results/factory_suction_build.log` 末尾会有 `SUCTION_BUILD_OK`。

```bash
cd ~/Desktop/model
bash scripts/factory_delivery.sh
```

默认弹出相机窗口。若需要同时打开 Gazebo，使用 `FACTORY_DELIVERY_GUI=1 bash scripts/factory_delivery.sh`。任务完成后可在 `results/delivery-*` 查看日志和截图。验收与排错步骤见 [DELIVERY.md](DELIVERY.md)。

## 单独运行 SLAM 和 Nav2

每个终端都先执行以下环境配置。

```bash
cd ~/Desktop/model
source /opt/ros/humble/setup.bash
source src/classic-gz-wpr_simulation/install/setup.bash
export ROS_DOMAIN_ID=42
```

在一个终端运行 `ros2 launch wpr_simulation2 slam.launch.py`，在另一终端运行 `ros2 run teleop_twist_keyboard teleop_twist_keyboard`。沿墙体、隔断和设备背面探索后，用 `ros2 run nav2_map_server map_saver_cli -f "$HOME/Desktop/model/maps/factory_test"` 保存新图。

退出建图和遥控进程，再用交付图启动导航。

```bash
ros2 launch wpr_simulation2 navigation.launch.py \
  map:="$HOME/Desktop/model/maps/factory_latest.yaml" \
  pose_x:=-6.0 pose_y:=-0.5 pose_theta:=0.0
```

在 RViz 用 **2D Pose Estimate** 给出初始位置和朝向，再用 **Nav2 Goal** 发送目标。改用新保存的地图时，修改 `map` 参数，并将 YAML 和配套 PGM 放在同一目录。

## 仓库内容与来源

发布源码时，仓库根目录对应 `model`，应包含两个 ROS 功能包、脚本和插件源码、工厂场景与模型网格、`maps/factory_latest.yaml` 和 `maps/factory_latest.pgm`。当前工作空间有独立的上游 Git 元数据。若按单仓库发布，请检查远端文件树能展开到 `src/classic-gz-wpr_simulation/src/wpr_simulation2`，并检查 `factory_tasks` 也已纳入。编译产生的 `build/`、`install/`、`log/` 与本机备份留在本机。工作空间内的地图副本由上述编译步骤恢复。

基础仿真代码与模型来自 [labgps/classic-gz-wpr_simulation](https://gitee.com/labgps/classic-gz-wpr_simulation)，开发基线为 `a32775f19d0b592413fea1937a51b647c0870a30`。发布时随源码保留原作者及许可证声明，并核对第三方网格的再分发许可。
