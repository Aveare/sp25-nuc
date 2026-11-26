# 2026-11-26 COD 自瞄接口

## 目的

让 SP25 自瞄算法与同一台 NUC 上的 COD 导航、电控通信链路并行运行。SP25 不直接打开 STM32 的 USB 虚拟串口，而是通过 ROS 2 接收云台姿态并发布自瞄目标，由 COD 的单串口网关统一与 STM32 通信。

## 同步基线

- NUC：`192.168.101.27`
- NUC 项目：`/home/rm/sp_vision_25-main/sp_vision_25-main`
- NUC 基础提交：`a139911662139157fd7d15f7c02a23c4cd115dd9`
- GitHub：`Aveare/sp25-nuc`
- 修改前本地与 `origin/main`：`bab315e1e795d12a4971e5a57688339c2fdfddde`，领先/落后为 `0/0`

修改前已下载 NUC 源码快照并逐文件核对。核心源码与本地一致；两份模拟 YAML 仅有末尾空格和换行差异，海康 SDK 文件为 Linux 符号链接在 Windows 快照中的表现差异。编译目录、标定图片、标定审计结果和备份文件均未纳入 Git。

## 修改内容

- 增加 COD ROS 2 桥接层：订阅 `/autoaim/pose`，发布 `/autoaim/target`。
- 增加独立 `cod_sentry` 入口，复用 SP25 的相机、检测、跟踪、瞄准和发射判断算法。
- 使用 ROS 消息完成姿态时间对齐，避免 SP25 与 COD 同时打开同一个 USB 串口。
- 发布只读目标状态，供 COD 行为决策和现场诊断使用。
- 增加接口测试与启动文档。

具体新增接口：

- `/autoaim/pose`：接收 `rm_interfaces/msg/AutoAimPose`，使用 MCU 采样时间对齐相机帧；
- `/autoaim/target`：发布 `rm_interfaces/msg/AutoAimTarget`，包含绝对 yaw/pitch、角速度、角加速度、距离、发射请求与目标编号；
- `/auto_aim_target_pos`：发布 `x,y,valid,target_id`，供 COD 行为决策与现场诊断；
- `/autoaim/priority_ids`：接收允许攻击的目标编号列表；
- `/autoaim/invincible_ids`：接收需要过滤的无敌目标编号列表。

新增 `cod_sentry` 独立入口。原有 `standard`、`sentry`、CAN 与旧串口入口未修改。

## 安全边界

- 接口默认只产生 ROS 目标消息；是否转发到 STM32 仍由 COD 网关的 `enable_autoaim` 参数控制。
- 无有效目标、姿态超时或算法未进入控制状态时发布 `target_id=0、shoot=0`。
- 不修改现有 `standard`、`sentry` 等 CAN/串口入口。
- 本次不烧录 STM32，不自动启动车辆或发射机构。

## 验证结果

- Windows 未执行 CMake 或 C++ 编译，仅执行 `git diff --check`，结果通过。
- NUC 首次配置发现 `cod_ros2` 混用 CMake 链接签名，生成阶段停止；统一为普通签名后问题关闭，未产生运行副作用。
- NUC 执行 `cmake -S . -B build2`，确认输出 `COD rm_interfaces found, compiling cod_sentry.`。
- NUC 执行 `cmake --build build2 --target cod_sentry -j2`，结果 `Built target cod_sentry`。
- NUC 执行 `cod_bridge_test`，Z-X-Y 欧拉角的零姿态与三轴 90°方向测试通过。
- `./build2/cod_sentry --help` 正常，`ldd` 未发现缺失动态库。
- 当前运行中的 `/sentry_usb_bridge` 参数 `enable_autoaim=False`；`/autoaim/pose` 与 `/autoaim/target` 类型分别与 `AutoAimPose`、`AutoAimTarget` 一致。
- 未启动 `cod_sentry`，未打开相机，未向 STM32 下发有效自瞄目标，未启动车辆或发射机构。

NUC 修改前文件备份位于 `/home/rm/sp_vision_25-main/.codex_backups/cod_interface_bab315e/`。

## 回退

停止 `cod_sentry` 并回退本次提交即可恢复。原有 SP25 运行入口和 COD 导航入口不受影响。
