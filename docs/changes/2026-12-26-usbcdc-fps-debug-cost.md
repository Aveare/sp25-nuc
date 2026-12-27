# 2026-12-26 USB-CDC 降低调试开销

## 修改目的

现场帧率从大约 100 帧降到有时 70 帧。先减少不影响瞄准的调试开销：像素误差改为抽样计算，异常观测不再逐条打印。

## 修改文件与行为变化

- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
  - `px_err`、`dx`、`dy` 改为每 5 帧计算一次，中间帧沿用上次结果。
  - 调试画面仍每帧绘制模型框。
- `tasks/auto_aim/tracker.cpp`
- `tasks/auto_aim/tracker.hpp`
  - 丢掉异常观测时只累加计数，不再逐条写 debug 日志。
  - 每秒计时日志增加这一秒内的异常观测丢弃次数。

## NUC 同步来源

- 主机：`192.168.1.50`
- 运行目录：`/home/rm/autoaim`
- 修改前车上的 `auto_aim_usbcdc.cpp`、`tracker.cpp` 与本地一致
- NUC 仓库 `/home/rm/sp_vision_25-main/sp_vision_25-main` 在 `main`，提交 `a139911`，工作区有未归档改动，本次不覆盖该目录

## GitHub 拉取或检查结果

- 本地分支：`mmwl`
- `git fetch --prune origin` 后，`origin/main` 仍为 `389891b`
- 本地工作区不干净，未执行 `git pull`

## 构建与测试结果

- NUC 上 `cmake --build build --target auto_aim_usbcdc -j 4` 通过
- 重新启动后日志出现 `HikRobot's capture thread started`
- 新日志里 `reject outlier` 条数为 0，计时行出现 `out=` 计数
- 复测约 12 秒，帧率大约 `66~79 FPS`，尚未回到 `100` 帧附近
- 检测耗时仍会到 `8~12 ms`，显示大约 `3~6 ms`
- 调试窗口保持打开

## 已知风险和回退方式

- `dx`、`dy` 每 5 帧更新一次，画面上的偏差数字会比原来粗。
- 不再能从日志看到每一次丢弃的距离和角度，只能看每秒计数。
- 回退：恢复本次修改前的 `auto_aim_usbcdc.cpp`、`tracker.cpp`、`tracker.hpp`，重新编译并打开摄像头。
