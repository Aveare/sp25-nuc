# 2026-12-26 USB-CDC 恢复 P 轴跟随

## 修改目的

把 `cursor/usbcdc-pitch-follow` 上的 P 轴下发改动同步到 `mmwl`。现场复查时，视觉仍在下发变化的 pitch，但云台反馈 pitch 长时间停在 `0.145`。`mmwl` 当时下发的是预测落点 `target_yaw/target_pitch`，同时仍附带 MPC 的速度和加速度。这次把下发角恢复为规划器当前控制量，让位置、速度、加速度重新来自同一拍控制输出。

## 修改文件与行为变化

- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
- NUC 运行文件 `/home/rm/autoaim/src/auto_aim_usbcdc.cpp`

行为变化：

- `cmd.yaw` 改回 `plan.yaw`
- `cmd.pitch` 改回 `plan.pitch`
- 继续发送 `plan.yaw_vel/yaw_acc` 与 `plan.pitch_vel/pitch_acc`
- 恢复较宽的 pitch 单步限制 `0.035 rad`，避免单帧坏规划把俯仰打飞
- 保留 `mmwl` 上已有的跟踪、选板和延迟改动

## NUC 同步来源

- 当前可达地址：`192.168.1.50`
- 运行目录：`/home/rm/autoaim`，该目录不是 Git 仓库
- 运行进程：`./build/auto_aim_usbcdc configs/usbcdc.local.yaml`
- 修改前已下载 NUC 上的 `auto_aim_usbcdc.cpp`、`planner.cpp`、`usbcdc.local.yaml`
- NUC Git 仓库 `/home/rm/sp_vision_25-main/sp_vision_25-main` 位于 `main`，提交 `a139911`，工作区有未提交改动；本次不覆盖这些改动

修改前实测：

- `TX mode=3`
- `RX pitch` 连续停在 `0.145`
- `TX pitch` 在 `0.122~0.205` 之间变化
- `RX yaw` 会缓慢变化，说明串口反馈仍在更新

## GitHub 拉取或检查结果

- 同步前本地在 `main`，随后切换到 `mmwl`
- `mmwl` 与 `origin/mmwl` 均为 `9afddfe`
- `git fetch --prune origin` 成功，`origin/main=389891b`，`origin/mmwl=9afddfe`
- 本地工作区仍有未提交的相机头文件和 `auto_buff_debug` 改动，未纳入本次同步

## 构建与测试结果

- NUC 备份目录：`/home/rm/autoaim/backups/20261226_pitch`
- `cmake --build build --target auto_aim_usbcdc -j 4` 通过
- 恢复 `plan.yaw/plan.pitch` 并重启后，`RX pitch` 仍停在 `0.145`，`RX pitch_vel` 约 `0`
- 同期 `TX pitch` 在 `0.121~0.211` 之间变化，`pitch_vel/pitch_acc` 为有限值
- 临时改发 `mode=1` 且 yaw 保持当前反馈后，`RX pitch` 仍停在 `0.145`
- 诊断结束后已恢复 `mode=3` 和 `plan.yaw/plan.pitch`，摄像头重新打开

结论：视觉端指令在变，下位机回传角速度接近 0。P 轴停住发生在下位机执行侧，不是视觉把 pitch 发成了固定值。

## 已知风险和回退方式

- 当前视觉改动不能单独让已经停住的 P 轴重新动作
- 若编译或启动失败，用 NUC 备份文件恢复后重新编译启动
- 回退：把下发角改回 `plan.target_yaw/plan.target_pitch` 并重新编译
