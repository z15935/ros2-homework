# ROS2 小海龟仿真实验指导书

**适用对象**：本科生 ROS 仿真入门  
**实验环境**：ROS2（Humble，Ubuntu 22.04）  
**前置要求**：已完成 Linux 基础命令学习，ROS2 环境变量已配置  
**实验学时**：2 学时

> 与 ROS1 最重要的区别：**ROS2 没有 `roscore` / Master**。节点通过 DDS 自动发现彼此，直接 `ros2 run` 启动即可。所有命令前缀由 `ros*` 统一变为 `ros2`，消息类型写法由 `geometry_msgs/Twist` 变为 `geometry_msgs/msg/Twist`，服务调用必须显式给出服务类型。

### 环境准备

每个新终端都需要（若已写入 `~/.bashrc` 则自动生效）：

```bash
source /opt/ros/humble/setup.bash
printenv ROS_DISTRO      # 应输出 humble
```

---

## 实验一 启动小海龟

### 实验目的
掌握 ROS2 中 `ros2 run` 的用法，理解无 Master 的节点自动发现机制，观察 Turtlesim 仿真器启动过程。

### 实验步骤

**步骤 1**：打开一个终端，直接启动小海龟仿真器（无需先启动 Master）。
```bash
ros2 run turtlesim turtlesim_node
```
**预期现象**：弹出一个蓝色背景窗口，中央有一只小海龟；终端打印类似 `[INFO] [turtlesim_node]: Starting turtlesim with node name /turtlesim`，进程保持运行，不关闭此终端。

**步骤 2**：打开第二个终端，验证节点与话题。
```bash
ros2 node list
ros2 topic list -t
```
**预期输出**：
- `ros2 node list` 应包含 `/turtlesim`（若还开着键盘节点会出现 `/teleop_turtle`）。
- `ros2 topic list -t` 在话题名后附带消息类型，应包含：
  - `/turtle1/cmd_vel [geometry_msgs/msg/Twist]`
  - `/turtle1/pose [turtlesim/msg/Pose]`
  - 以及系统自动创建的 `/parameter_events`、`/rosout`。

### 常见问题
- 若提示“找不到包”，检查是否已执行 `source /opt/ros/humble/setup.bash`。
- 若窗口未弹出，确认是否在图形界面下运行；WSL 用户需 WSLg 或另行配置 X Server。
- 若 `ros2 node list` 为空（但节点确实在跑），多半是发现服务缓存问题：`ros2 daemon stop` 后重试，ROS2 CLI 会自动重启 daemon。
- 若同时有多台机器在跑 ROS2，需保证所有机器的 `ROS_DOMAIN_ID` 一致才能互相发现。

---

## 实验二 键盘控制小海龟

### 实验目的
通过键盘遥控节点理解话题的发布/订阅通信机制。

### 实验步骤

**步骤 1**：保持实验一的 `turtlesim_node` 运行，打开第二个终端。
```bash
ros2 run turtlesim turtle_teleop_key
```
**预期现象**：终端显示按键提示，要求将鼠标焦点放在该终端窗口上。

**步骤 2**：用键盘方向键控制小海龟移动。按 `↑` 前进，`↓` 后退，`←` 左转，`→` 右转。

**步骤 3**：观察通信链路。打开第三个终端：
```bash
ros2 run rqt_graph rqt_graph
```
**预期现象**：图形界面显示 `teleop_turtle` 节点通过 `/turtle1/cmd_vel` 话题向 `turtlesim` 节点发送消息。

### 原理说明
键盘节点发布 `geometry_msgs/msg/Twist` 类型消息到 `/turtle1/cmd_vel`，仿真器节点订阅该话题并执行运动。`Twist` 消息中 `linear.x` 控制前进速度，`angular.z` 控制转向速度。ROS2 中这里的“自动发现”由 DDS 完成：两个节点只要在同一个 `ROS_DOMAIN_ID` 下，就会自动匹配话题名与消息类型并建立连接，无需 Master 转介。

---

## 实验三 命令行控制小海龟

### 实验目的
掌握 `ros2 topic pub` 直接向话题发布消息的方法，理解速度指令的具体格式。

### 实验步骤

**步骤 1**：关闭实验二中的键盘控制终端（`Ctrl+C`），保留 `turtlesim_node` 运行。

**步骤 2**：打开新终端，查看速度话题的消息类型。
```bash
ros2 topic info /turtle1/cmd_vel
ros2 interface show geometry_msgs/msg/Twist
```
**预期输出**：`ros2 topic info` 显示 `Type: geometry_msgs/msg/Twist`、`Publisher count: 0`、`Subscription count: 1`；`ros2 interface show` 列出 `linear` 与 `angular` 两个 `Vector3` 字段。

**步骤 3**：用命令行发布速度指令，让小海龟做圆周运动。
```bash
ros2 topic pub --rate 10 /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 1.0}}"
```
**参数解释**：
- `--rate 10`（等价 `-r 10`）：以 10Hz 频率持续发布。ROS2 的 `ros2 topic pub` 不加 `--rate` 时默认以 1Hz 持续发布，只发一条要用 `--once`。
- 消息类型必须写成 `包名/msg/消息名`（`geometry_msgs/msg/Twist`），这是 ROS2 与 ROS1 最容易写错的地方。
- `linear.x = 1.0`：前进线速度。
- `angular.z = 1.0`：逆时针角速度。两者同时非零时，轨迹为圆。

**预期现象**：小海龟开始持续做圆周运动。按 `Ctrl+C` 停止发布后，海龟**不会**立即停下——仿真器会保持最后一次收到的速度继续运动，需要补发一条全零速度指令停车：
```bash
ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}"
```

**步骤 4**：查看海龟实时位姿。
```bash
ros2 topic echo --once /turtle1/pose
ros2 topic hz /turtle1/pose
```
**预期输出**：`--once` 只打印一条 YAML 格式位姿（含 `x`、`y`、`theta`、`linear_velocity`、`angular_velocity`）；`ros2 topic hz` 显示 `/turtle1/pose` 的发布频率（约 62Hz）。

---

## 实验四 出现第二只小海龟

### 实验目的
掌握 `ros2 service call` 调用服务的方法，理解服务通信与话题通信的区别。

### 实验步骤

**步骤 1**：保持 `turtlesim_node` 运行，打开新终端，查看可用服务及其类型。
```bash
ros2 service list -t
```
**预期输出**：列表中应包含 `/spawn [turtlesim/srv/Spawn]`、`/kill [turtlesim/srv/Kill]`、`/clear [std_srvs/srv/Empty]`、`/reset [std_srvs/srv/Empty]`，以及 `/turtle1/set_pen`、`/turtle1/teleport_absolute` 等服务。

**步骤 2**：调用 `/spawn` 服务，在指定位置生成第二只海龟。
```bash
ros2 service type /spawn            # 查询服务类型，应为 turtlesim/srv/Spawn
ros2 interface show turtlesim/srv/Spawn
ros2 service call /spawn turtlesim/srv/Spawn "{x: 5.0, y: 5.0, theta: 0.0, name: 'turtle2'}"
```
**参数解释**：
- **服务类型是必填参数**：ROS2 的 `ros2 service call` 必须写成 `ros2 service call <服务名> <服务类型> "<请求内容>"`，而 ROS1 的 `rosservice call` 可以省略类型。
- `x, y`：新海龟在仿真窗口中的坐标（窗口范围约 0~11）。
- `theta`：初始朝向角（弧度）。
- `name`：新海龟的名称，后续话题前缀将基于此名称（如 `/turtle2/cmd_vel`）。

**预期现象**：仿真窗口中在坐标 (5, 5) 处出现第二只海龟，终端返回：
```
response: turtlesim.srv.Spawn_Response(name='turtle2')
```

**步骤 3**：验证新话题。
```bash
ros2 topic list | grep turtle2
```
**预期输出**：出现 `/turtle2/cmd_vel`、`/turtle2/pose`、`/turtle2/color_sensor`。

### 注意事项
- `name` 不能与已有海龟重名，否则服务调用失败。
- 新海龟默认不响应任何控制，需要单独向其话题发布指令，例如：
  ```bash
  ros2 topic pub --rate 10 /turtle2/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 1.0}}"
  ```

---

## 实验五 小海龟追逐（使用 TF2）

### 实验目的
通过 ROS2 的 TF2 功能包体验坐标变换在机器人跟随中的应用，理解“一只海龟追逐另一只”的底层原理。

### 实验步骤

**步骤 1**：关闭之前所有终端（逐一 `Ctrl+C`），重新打开一个终端，启动 TF 追逐演示。
```bash
ros2 launch turtle_tf2_py turtle_tf2_demo.launch.py
```
**预期现象**：Turtlesim 窗口中启动两只海龟，一只在中央（turtle1），另一只在附近（turtle2）。

**步骤 2**：打开第二个终端，启动键盘控制。
```bash
ros2 run turtlesim turtle_teleop_key
```
**操作**：将鼠标焦点放在键盘终端上，用方向键控制 turtle1 移动。

**预期现象**：turtle2 会自动跟随 turtle1 运动。当 turtle1 移动时，turtle2 会朝 turtle1 的方向追赶。

**步骤 3**：观察 TF 坐标树。打开第三个终端：
```bash
ros2 run tf2_tools view_frames
```
**说明**：该命令监听 5 秒内所有 TF 变换，在当前目录生成 `frames.pdf`，用 `xdg-open frames.pdf` 打开，可看到 `world`、`turtle1`、`turtle2` 三个坐标系的关系。

**步骤 4**：实时查看两只海龟的相对位置。
```bash
ros2 run tf2_ros tf2_echo turtle1 turtle2
```
**参数说明**：ROS2 中 `tf2_echo <目标坐标系> <源坐标系>`，第一个参数是你要“站在哪个坐标系里看”，第二个是被观察的坐标系。因此 `tf2_echo turtle1 turtle2` 输出的是 **turtle2 相对于 turtle1** 的平移（Translation）和旋转（Rotation）；当 turtle2 靠近 turtle1 时，平移值趋近于零。

### 原理简述
追逐演示依赖 TF2：每个海龟的广播节点通过 `/tf` 话题发布自身坐标系相对于 `world` 的变换（`tf2_msgs/msg/TFMessage`）；监听节点用 `tf2_ros::Buffer` 查询 `turtle1` 与 `turtle2` 之间的相对变换，再向 `/turtle2/cmd_vel` 发布速度指令使其朝 `turtle1` 运动。与 ROS1 相比，ROS2 中广播与监听统一使用 `tf2_ros`，节点名为 `/turtle_tf2_broadcaster` 和 `/turtle_tf2_listener`。

### 常见问题
- 若两只海龟重叠不动，尝试先按方向键激活键盘控制终端。
- 若提示找不到 `turtle_tf2_py`，先用 `ros2 pkg list | grep turtle_tf2` 查看本机安装的包名（部分发行版为 `turtle_tf2`），用对应包名替换。
- `view_frames` 需要系统已安装 `graphviz`，若报错先执行 `sudo apt install graphviz`。


## 实验报告要求

1. 记录每个实验步骤中实际执行的命令及终端输出（截图或文字）。
2. 解释实验三中 `linear.x` 和 `angular.z` 同时设置时，海龟为什么走圆形路径。
3. 简述话题通信（实验二、三）与服务通信（实验四）的区别：话题是异步、持续的数据流；服务是同步的请求-响应。
4. 用一两句话描述 TF2 在追逐实验中的作用：计算两只海龟之间的坐标变换，将相对位置转化为速度指令。
5. 说明 ROS2 相比 ROS1 在本实验中少做了哪一步（启动 Master），并解释为什么可以省略。


## 附一：实验结束清理

所有终端中按 `Ctrl+C` 终止进程。若窗口卡死或进程残留，用：
```bash
ros2 node list                    # 查看还有哪些节点在运行
pkill -f turtlesim                # 结束仿真器
pkill -f turtle_tf2               # 结束追逐演示
pkill -f teleop                   # 结束键盘节点
```


## 附二：ROS1 → ROS2 常用命令对照

| 功能 | ROS1 | ROS2 |
|---|---|---|
| 启动 Master | `roscore` | 不需要（DDS 自动发现） |
| 运行节点 | `rosrun turtlesim turtlesim_node` | `ros2 run turtlesim turtlesim_node` |
| 启动 launch | `roslaunch turtle_tf turtle_tf_demo.launch` | `ros2 launch turtle_tf2_py turtle_tf2_demo.launch.py` |
| 列出节点 | `rosnode list` | `ros2 node list` |
| 列出话题/类型 | `rostopic list` | `ros2 topic list -t` |
| 查看话题信息 | `rostopic info /turtle1/cmd_vel` | `ros2 topic info /turtle1/cmd_vel` |
| 发布消息 | `rostopic pub -r 10 ...` | `ros2 topic pub --rate 10 ...` |
| 订阅消息 | `rostopic echo -n 1 ...` | `ros2 topic echo --once ...` |
| 列出服务 | `rosservice list` | `ros2 service list -t` |
| 调用服务 | `rosservice call /spawn "..."` | `ros2 service call /spawn turtlesim/srv/Spawn "{...}"` |
| 查看 TF | `rosrun tf tf_echo turtle1 turtle2` | `ros2 run tf2_ros tf2_echo turtle1 turtle2` |
| 消息类型写法 | `geometry_msgs/Twist` | `geometry_msgs/msg/Twist` |
| 服务类型写法 | `turtlesim/Spawn` | `turtlesim/srv/Spawn` |
