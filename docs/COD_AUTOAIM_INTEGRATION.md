# SP25 接入 COD 自瞄链路

本文说明如何让 SP25 与 COD 导航、电控通信同时运行。接口只负责在 ROS 2 中交换姿态、目标和决策状态，STM32 的 USB 虚拟串口始终由 COD 的 `sentry_usb_bridge.py` 独占。

## 数据流

```text
STM32
  │ 0x1021 姿态、弹速、模式
  ▼
COD sentry_usb_bridge.py ── /autoaim/pose ──► SP25 cod_sentry
        ▲                                        │
        └──────── 0x0503 目标 ◄─ /autoaim/target ┘
```

SP25 不打开 `/dev/ttyACM*`，因此不会与导航速度通信争抢串口。

## 前置条件

- Ubuntu 22.04 和 ROS 2 Humble。
- COD 工作区已经编译 `rm_interfaces` 与 `cod_nuc_bringup`。
- SP25 的海康 MVS、OpenVINO、OpenCV、Eigen、yaml-cpp 等依赖已安装。
- 相机内参、畸变、`R_camera2gimbal` 和 `t_camera2gimbal` 已写入使用的 YAML 配置。
- COD 网关最初必须使用 `enable_autoaim:=false`，先完成只读联调。

## 编译

只在 NUC 上编译：

```bash
cd /home/rm/sp_vision_25-main/sp_vision_25-main
source /opt/ros/humble/setup.bash
source /home/rm/cod_ws/install/setup.bash

cmake -S . -B build2
cmake --build build2 --target cod_sentry -j2
```

配置阶段出现以下输出表示接口被纳入构建：

```text
COD rm_interfaces found, compiling cod_sentry.
```

如果显示 `COD rm_interfaces not found`，说明没有 source COD 工作区，或 `rm_interfaces` 尚未编译。

## ROS 2 接口

| 方向 | 话题 | 类型 | 单位与用途 |
| --- | --- | --- | --- |
| COD → SP25 | `/autoaim/pose` | `rm_interfaces/msg/AutoAimPose` | yaw、pitch、roll 为度；弹速为 m/s；时间戳对应 MCU 采样时刻 |
| SP25 → COD | `/autoaim/target` | `rm_interfaces/msg/AutoAimTarget` | yaw、pitch 为世界系绝对角度；角速度为 rad/s；角加速度为 rad/s²；距离为 m |
| SP25 → 决策/诊断 | `/auto_aim_target_pos` | `std_msgs/msg/String` | `x,y,valid,target_id`，x/y 为云台坐标系米制位置 |
| 决策 → SP25 | `/autoaim/priority_ids` | `std_msgs/msg/UInt8MultiArray` | 只保留列表中的机器人编号，合法范围 1～9；空列表表示不限制 |
| 裁判/决策 → SP25 | `/autoaim/invincible_ids` | `std_msgs/msg/UInt8MultiArray` | 过滤复活无敌机器人编号，合法范围 1～9 |

`target_id=0、shoot=0` 表示当前没有可用目标。姿态超过 200 ms 未更新、目标无效或弹道不可解时，SP25 自动发布无目标消息。

## 启动顺序

### 1. 启动 COD，保持自瞄输出禁用

使用原来的 COD 定位或建图启动命令，但确保包含：

```text
start_serial:=true
enable_drive:=false
enable_autoaim:=false
```

此时 USB 网关会发布姿态，但不会把 SP25 目标作为有效云台命令下发。

### 2. 确认姿态话题

```bash
source /opt/ros/humble/setup.bash
source /home/rm/cod_ws/install/setup.bash

ros2 topic hz /autoaim/pose
ros2 topic echo /autoaim/pose --once
```

应持续收到约 100 Hz 数据。必须现场确认 yaw、pitch、roll 的零位和正方向。

### 3. 启动 SP25

```bash
cd /home/rm/sp_vision_25-main/sp_vision_25-main
source /opt/ros/humble/setup.bash
source /home/rm/cod_ws/install/setup.bash

./build2/cod_sentry configs/sentry.yaml
```

程序最多等待 `/autoaim/pose` 5 秒。超时会退出，不会降级为无姿态运行。

### 4. 检查目标输出

```bash
ros2 topic info -v /autoaim/target
ros2 topic hz /autoaim/target
ros2 topic echo /autoaim/target --once
ros2 topic echo /auto_aim_target_pos --once
```

先用静止装甲板核对：

- 无目标时 `target_id=0、shoot=0`。
- 有目标时编号、距离和角度均为有限值。
- 目标向左、向右、向上、向下移动时，角度变化方向与云台约定一致。
- 遮挡目标后，输出在超时范围内恢复为无目标。

### 5. 可选的决策输入

指定只攻击 1、3、6 号机器人：

```bash
ros2 topic pub --once /autoaim/priority_ids \
  std_msgs/msg/UInt8MultiArray "{data: [1, 3, 6]}"
```

标记 1、6 号机器人处于无敌状态：

```bash
ros2 topic pub --once /autoaim/invincible_ids \
  std_msgs/msg/UInt8MultiArray "{data: [1, 6]}"
```

发送空列表可清除对应限制：

```bash
ros2 topic pub --once /autoaim/priority_ids \
  std_msgs/msg/UInt8MultiArray "{data: []}"
```

## 实车使能

只有完成下列检查后，才停止并重新启动 COD，将 `enable_autoaim` 改成 `true`：

1. 相机内参和手眼外参均来自当前相机、镜头与安装位置。
2. `/autoaim/pose` 的 Z-X-Y 欧拉角转换方向已通过小角度台架验证。
3. SP25 输出的世界 yaw、pitch 与 STM32 绝对角定义一致。
4. USB 断开、姿态超时和目标消失均能产生 `target_id=0、shoot=0`。
5. 遥控急停、自瞄挡位和 STM32 本地限位有效。
6. 首次运动测试关闭发射机构，并从小角度目标开始。

`enable_autoaim` 目前在 COD 网关启动时读取，不能依赖运行中 `ros2 param set` 动态生效。

## 已知限制

- COD 姿态消息只有欧拉角，没有原始四元数。接口按协议使用内禀 Z-X-Y 顺序重建四元数，必须实车核对。
- `projectile_speed=0` 时 SP25 会使用其现有默认弹速逻辑；正式比赛前应接入裁判系统实测弹速。
- `robot_id=0` 表示未知，敌方颜色仍由 SP25 YAML 的 `enemy_color` 决定。
- `/autoaim/priority_ids` 和 `/autoaim/invincible_ids` 当前保持最近一次消息，决策节点退出前应发送空列表清除状态。
- `shoot` 只是请求。是否允许发射仍须由 STM32 的摩擦轮、热量、堵转、遥控和链路超时保护共同决定。

## 回退

停止 `cod_sentry` 即可：

```bash
pkill -INT -x cod_sentry
```

COD 网关在目标超时后会持续发送 `target_id=0、shoot=0`。原有 `standard`、`sentry`、CAN 和旧串口入口没有被修改。
