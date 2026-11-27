# 枪管姿态与相机标定程序

日期：2026-11-27

## 变更目的

在 NUC 上提供一套不直接占用 STM32 USB 串口的相机标定程序。程序通过 ROS 2 `/autoaim/pose` 获取 `0x1022` 解码后的大 yaw IMU、小 yaw 和 pitch，计算图像曝光时刻的枪管姿态，并完成：

1. 对称圆点板相机内参标定；
2. 固定标定板场景下的旋转手眼标定；
3. 输出 `camera_matrix`、`distort_coeffs` 和 `R_camera2gun` YAML。

## 姿态约定

- `q_world_big_imu` 是大 yaw 平台 IMU 到世界系的主动旋转。
- 大 yaw 编码器不再次参与旋转乘法，只用于有效性和机械零位诊断。
- 小 yaw 与 pitch 是相对关节角，按配置的局部轴、符号、零偏和静态安装旋转依次右乘。
- 缺少 IMU、小 yaw 或 pitch 有效位时，程序拒绝记录旋转外参样本。

## 采集与输出

- 检出完整圆点板后，按键保存图像和同一图像时间戳对应的枪管姿态。
- 内参和旋转外参共用同一批有效样本。
- 原始图片、运行日志和临时数据不进入 Git；仅代码、配置模板和本变更文档提交。

## 安全约束

标定程序只读相机和 ROS 话题，不发布目标，不控制云台，不发送发射请求。

## 运行方法

先根据实体轴向修改 `configs/gun_pose_ros.yaml`，尤其是 `small_yaw_sign`、`pitch_sign`、两个零偏和三段安装四元数。随后在已经 source ROS 2 与 COD 工作空间的终端中运行：

```bash
./build/calibrate_gun_camera configs/gun_camera_calibration.yaml \
  --output=/tmp/gun_camera_calibration.yaml \
  --dataset=assets/gun_camera_calibration \
  --ros-args --params-file configs/gun_pose_ros.yaml
```

窗口操作：

- `s`：圆点板与完整 `0x1022` 姿态均有效时保存样本；相邻枪管姿态至少相差 2°。
- `c`：样本不少于 8 组时执行内参与旋转外参标定。
- `q` 或 `Esc`：退出，不执行标定。

建议采集 15～30 组，覆盖画面中心、四角、远近和多个大 yaw/小 yaw/pitch 组合。标定板在整批采集中必须固定不动。

输出中的 `R_camera2gun` 是相机坐标到枪管坐标的旋转矩阵。当前程序明确输出 `rotation_only: true`，不会把零平移假设得到的数值冒充可靠平移外参。

## 验证

- NUC 上 `cod_bridge_test` 编译并执行通过，覆盖 ZXY 旧姿态、小 yaw、pitch、符号和零偏。
- `calibrate_gun_camera` 在 NUC 上完整链接通过，`--help` 可正常运行。
- ROS 消息与串口桥在隔离 ROS 域内完成 PTY 测试 5/5。
- 未启动相机采集、未生成实际标定结果；实际内参与 `R_camera2gun` 必须由用户固定标定板后采集得到。

## 2026-11-28 平移外参

根据哨兵装配 CAD 测量，相机光心位于枪管原点前方 95.69 mm、右侧 1.50 mm、下方 64.30 mm。枪管坐标系采用 `+X` 向前、`+Y` 向左、`+Z` 向上，因此相机光心在枪管系的位置为：

```yaml
t_camera2gimbal: [0.09569, -0.00150, -0.06430]  # m
```

SP25 求解器保留历史字段名 `t_camera2gimbal`。在 COD 完整枪管姿态链中，求解器的动态姿态已经是枪管姿态，因此该字段按 `t_camera2gun` 语义使用，满足：

```text
p_gun = R_camera2gimbal · p_camera + t_camera2gimbal
```

向量模长为约 115.30 mm。该数值来自 CAD 几何测量，不替代旋转外参标定；若枪管原点定义、相机支架或机械装配改变，必须重新测量。

## 2026-11-28 相机内参

用户提供并确认直接使用以下标定结果：

```yaml
camera_matrix: [2420.406021, 0, 715.737041, 0, 2418.567995, 536.262617, 0, 0, 1]
distort_coeffs: [-0.035353156, 0.162902640, -0.003264080, -0.002689476, 0]
```

该组参数已写入 COD 自瞄入口默认使用的 `configs/sentry.yaml`。本次没有收到标定图像尺寸和重投影误差，因此配置中不沿用上一组参数的误差注释；实际运行分辨率必须与本次标定分辨率一致。
