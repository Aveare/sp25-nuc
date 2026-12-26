# 2026-12-26 USB-CDC 控制模式切换策略

## 修改目的

当前自瞄只有一个默认下发模式 `mode=3`，现场表现为主要上下动。模式切换不能只看单板还是多板，还要判断当前是否需要动 yaw。本次补上控制策略模板：空闲、只修 pitch、小 yaw 跟随。大 yaw 继续锁定，开火继续锁死。

## 修改文件与行为变化

- `autoaim_usbcdc_handover_20261225/src/control_strategy.hpp`
- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
- `tests/usbcdc_track_regress.cpp`

行为变化：

- 无目标或规划失败时进入 `IDLE`，下发 `mode=0`
- yaw 误差小、目标转速低、瞄准板未切换时进入 `PITCH_ONLY`，yaw 保持当前回传角，只更新 pitch
- yaw 误差大、目标在转、换板、或双板且有转速时进入 `SMALL_YAW`，同时更新 yaw 和 pitch
- 单板但目标偏出中心时仍会动 yaw；多板但当前已对准且转速低时可以只动 pitch
- 调试窗口显示当前策略名和 yaw 误差

## NUC 同步来源

- 本地分支：`mmwl`
- 本地提交：`da1e878`，尚未推到 `origin/mmwl`
- NUC 运行目录：`/home/rm/autoaim`，分支 `mmwl`
- NUC 工作区有未提交现场改动，本次不覆盖那些文件

## GitHub 拉取或检查结果

- `git fetch --prune origin` 成功
- `origin/mmwl=1bbf38a`
- 本地 `mmwl` 比远端超前 1 个提交

## 构建与测试结果

本机 `usbcdc_track_regress` 全部通过。NUC 已编译并重启 `auto_aim_usbcdc`，启动日志为 `build=usbcdc-da1e878-r3`，运行文件与磁盘文件一致。现场窗口显示 `SMALL_YAW`，因为目标在转且 `yaw_err` 超过阈值。

新增策略用例：

- 无目标保持 `IDLE`
- 单板已对准时只动 pitch
- 单板偏出中心时仍动 yaw
- 多板低速且已对准时可以只动 pitch
- 多板旋转时必须动 yaw
- 换板时即使当前 yaw 误差小也要动 yaw

## 已知风险和回退方式

- 策略只决定要不要改 yaw 指令，下位机是否执行 `mode=3` 仍取决于固件
- 回退到 `da1e878`
