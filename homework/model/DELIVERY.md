# BOX-P01 跨工位搬运

从已登录的 Ubuntu 图形桌面打开终端，按 [README](README.md) 完成依赖与两项编译。

```bash
cd ~/Desktop/model
bash scripts/factory_delivery.sh
```

默认打开 Kinect 实时相机。若需要同时打开 Gazebo，将命令改为 `FACTORY_DELIVERY_GUI=1 bash scripts/factory_delivery.sh`。运行前先结束本项目先前启动的仿真，以免争用计算资源。任务结束时会关闭本轮启动的窗口。

默认从 `(-6.0, -0.5)` 出发，到 `(-8.9, -3.0)` 取货，再带货导航到 `(3.0, -2.1)`。卸货点为 `(3.65, -2.1)`，坐标单位为米。取货依靠 Kinect RGB-D 和 TF 定位，Gazebo 固定关节模拟吸附。

## 查看和复测

每轮在 `results/delivery-*` 独立保存日志。启动后可从另一终端查看最新一轮。

```bash
run_dir=$(cat /tmp/factory-delivery-latest)
tail -F "$run_dir/launch.log" "$run_dir/mission.jsonl"
```

完整交付应记录两次状态为 `4` 的 `NAV_RESULT`、`passed` 为 `true` 的 `MISSION_RESULT`，以及内容为 `0` 的 `exit-status`。卸货后货箱中心高度应小于 `0.16 m`，平面落点误差不超过 `0.52 m`。已完成三次单箱交付，货箱移动约 `11.2 m`，落点误差为 `0.049–0.076 m`。可在结果目录查看识别图 `box-p01.png`、交付相机图和运行日志。

```bash
# 改变起点，并将货箱及取货台横移 0.20 m
FACTORY_SPAWN_X=-5.8 FACTORY_SPAWN_Y=0.3 FACTORY_BOX_Y_OFFSET=0.20 \
  bash scripts/factory_delivery.sh

# 隐藏色标，验证识别超时后停车
FACTORY_BOX_MARKER=0 bash scripts/factory_delivery.sh
```

隐藏色标时，预期记录 `MISSION_FAILED` 和 `STOP_COMMAND_SENT`，跳过吸附并以状态 `1` 退出。

## 排错

| 现象 | 检查方法 |
| --- | --- |
| 没有窗口或提前退出 | 查看 `launch.log` 与 `camera.log`。在已登录的图形桌面检查 `xdpyinfo -display :0` 和 `echo "$WAYLAND_DISPLAY"`。 |
| 吸附服务不可用 | 检查 `gazebo.log` 的插件加载信息以及 `scripts/factory_suction/build/libfactory_suction.so`。 |
| 机械臂控制器未激活 | 查看 `robot.log` 与 `gazebo.log`，核对 Gazebo ROS 2 Control、Joint State Broadcaster 和 Joint Trajectory Controller。 |
| CLI 看不到任务话题 | 在同一 Ubuntu 虚拟机中加载 ROS 环境，并设置 `ROS_DOMAIN_ID=77` 和 `ROS_LOCALHOST_ONLY=1`。 |
| 地图读取失败 | 检查 `maps/factory_latest.yaml` 的 `image` 字段及同目录的 `factory_latest.pgm`。 |
| Nav2 超时或相机更新慢 | 查阅 `nav2.log` 和 `camera.log`，确认此前的仿真实例已经结束，然后用默认的仅相机模式复跑。 |
