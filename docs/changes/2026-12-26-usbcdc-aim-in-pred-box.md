# 2026-12-26 USB-CDC 让落点进入预测框

## 修改目的

根据 `D:\OBS录屏\2026-12-26 16-53-46.mkv`，红色 AIM 落点经常不在装甲板模型框内。当前画面画的是此刻的 EKF 重投影框，而 AIM 使用规划器输出；规划器已经按延迟和弹道飞行时间预测了目标，但下发角用的是会滞后的 MPC 状态 `plan.yaw/plan.pitch`。这次改为下发预测落点，并在画面上画出同一时刻的预测框，使落点落在预测框内。

## 修改文件与行为变化

- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
- NUC 运行文件 `/home/rm/autoaim/src/auto_aim_usbcdc.cpp`

行为变化：

- `cmd.yaw/cmd.pitch` 改为 `plan.target_yaw/plan.target_pitch`
- 调试画面增加预测时刻的装甲板框，AIM 对应该预测落点
- 保留 `mmwl` 上已有的跟踪、选板和延迟逻辑

## NUC 同步来源

- 用户指定地址：`192.168.1.200`
- 运行目录：`/home/rm/autoaim`
- 修改前重新获取 GitHub：`origin/mmwl=8d1b9a0`，本地 `mmwl` 与远端一致

## GitHub 拉取或检查结果

- 当前分支：`mmwl`
- `git fetch --prune origin` 成功
- `HEAD=8d1b9a0`，`origin/mmwl=8d1b9a0`
- 工作区仍有未提交的相机头文件和 `auto_buff_debug` 改动，不纳入本次修改

## 构建与测试结果

- NUC 备份目录：`/home/rm/autoaim/backups/20261226_aim_pred`
- `cmake --build build --target auto_aim_usbcdc -j 4` 通过
- 已重新启动 `auto_aim_usbcdc`，日志出现 `HikRobot's capture thread started`
- 修改前录屏中，红色 AIM 经常落在当前模型框外
- 修改后连续 8 帧里，AIM 落在品红色预测框内；青色框仍表示当前时刻模型
- `RX pitch` 在 `0.128~0.178` 之间变化，P 轴仍在跟随
- 启动后帧率大约 `73~79 FPS`

## 已知风险和回退方式

- 下发预测落点后，P 轴指令会比 MPC 状态更直接；若云台再次停住，回退到 `plan.yaw/plan.pitch`
- 回退：恢复发送 `plan.yaw/plan.pitch` 并重新编译
