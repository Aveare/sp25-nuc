# 接入枪管相机完整标定参数

日期：2026-11-28

## 变更目的

将已确认的相机内参、畸变参数、旋转外参与平移外参统一接入哨兵自瞄运行配置 `configs/sentry.yaml`。

## 生效参数

```yaml
camera_matrix: [2420.406021, 0, 715.737041, 0, 2418.567995, 536.262617, 0, 0, 1]
distort_coeffs: [-0.035353156, 0.162902640, -0.003264080, -0.002689476, 0]
R_camera2gimbal: [
  0.751830977,  0.308597717,  0.582681414,
 -0.427183290,  0.901137054,  0.073935417,
  0.502259511,  0.304498700, -0.809330541
]
t_camera2gimbal: [0.09569, -0.00150, -0.06430]
```

运行时代码保留历史键名 `R_camera2gimbal` 和 `t_camera2gimbal`。在 COD 完整枪管姿态链中，两者按 `R_camera2gun` 和 `t_camera2gun` 语义使用。

## 风险说明

用户提供的旋转矩阵正交误差仅约 `2.6781e-9`，但行列式约为 `-0.999999998828`，因此包含镜像或坐标轴手性差异。根据用户要求，本次按原值接入实机验证。首次运行只启动 SP25 视觉与 ROS 目标发布，不启用底盘、串口自瞄执行或发射输出。

## 同步与验证

- 修改前已备份 NUC 的跟踪差异、未跟踪源码/配置和原 `sentry.yaml`。
- 修改前已拉取并确认 GitHub `origin/main` 为最新版本。
- YAML 解析、参数长度和有限值检查通过。
- NUC 部署后配置 SHA-256 为 `ac2e25adb2ddcb0da5654a5535ffb31f738651b2a63225c64ddffa6482391d64`。

## 实机验证结果

- STM32 `/autoaim/pose` 已收到 `full_pose: true` 的 `0x1022`，样本 `valid_flags=927`。
- 海康 MV-CS016-10UC 以 USB 3.0 连接，加载 `/etc/profile.d/mvs_sdk.sh` 后采集线程正常启动。
- 旧 `build2/cod_sentry` 与当前 ROS 消息接口不一致并发生堆错误；重新编译 `cod_sentry`、`cod_ros2` 后问题消失。
- `cod_sentry`、相机采集线程和姿态桥持续运行，`/autoaim/target` 有一个发布者和一个订阅者。
- 验证样本为 `target_id=0、shoot=0`；串口桥使用 `enable_drive=false、enable_autoaim=false`，没有向底盘、云台或发射机构下发有效控制。

安全验证启动脚本保存在 `scripts/run_sp25_autoaim_validation.sh`。脚本只有在收到 `full_pose: true` 后才启动 SP25，并固定关闭底盘和串口自瞄执行。
