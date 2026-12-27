# 2026-12-26 USB-CDC 模型框跟随

## 修改目的

青色模型框和绿色检测框对不齐，旋转时模型框会偏在检测框一侧。预测补偿只用于瞄准，这次改当前帧模型的跟随速度，并记录水平、竖直像素偏差。

## 修改文件与行为变化

- `tasks/auto_aim/target.cpp`
  - 正对装甲板时降低 yaw 测量噪声，让模型朝向更快跟上观测。
  - 侧面观测继续加大 yaw 和俯仰噪声。
  - 放宽 `z`、`h` 的单帧限幅，避免高度停在旧值上。
- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
  - 调试行和计时日志增加模型框相对检测框的 `dx`、`dy`。

不把单帧观测高度直接写进滤波器。

## NUC 同步来源

- 主机：`192.168.1.50`
- 运行目录：`/home/rm/autoaim`
- 修改前已把车上 `auto_aim_usbcdc.cpp`、`target.cpp`、`target.hpp`、`tracker.cpp`、`planner.cpp`、`usbcdc.local.yaml` 拉到本地 `.nuc_sync/`，与本地文件一致
- NUC 仓库 `/home/rm/sp_vision_25-main/sp_vision_25-main` 在 `main`，提交 `a139911`，工作区有未归档改动，本次不覆盖该目录

## GitHub 拉取或检查结果

- 本地分支：`mmwl`
- `git fetch --prune origin` 后，`origin/main` 仍为 `389891b`
- 本地工作区不干净，未执行 `git pull`

## 构建与测试结果

- NUC 上 `cmake --build build --target auto_aim_usbcdc -j 4` 通过
- 重新启动后日志出现 `HikRobot's capture thread started`
- 调试行已显示 `dx`、`dy`
- 复测 8 秒内，`px_err` 在 `1.8~19.1 px` 之间；较好的帧 `dx`、`dy` 接近 0，偏差大的帧 `dx` 多为负值，模型框中心仍偏在检测框左侧
- 当前帧率大约 `75~78 FPS`

## 已知风险和回退方式

- yaw 跟得更快后，侧面噪声也可能把朝向带偏。若框开始左右抖，把 yaw 噪声退回原值。
- 放宽高度限幅后，单帧高度跳变会比现在大。若框重新上下乱飞，把限幅收回 `0.006 m` 和 `0.003 m`。
- 回退：恢复本次修改前的 `target.cpp` 和 `auto_aim_usbcdc.cpp`，重新编译并打开摄像头。
