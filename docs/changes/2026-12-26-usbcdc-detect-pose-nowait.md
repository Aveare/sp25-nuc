# 2026-12-26 USB-CDC 检测线程不再等待姿态

## 修改目的

异步流水线后，检测线程在灯条检测之后阻塞等待 `gimbal.q()`。图像时间戳经常新于最新 IMU 样本，于是每帧都等到下一包约 `100 Hz` 的姿态，处理帧率被钉在 `100` 附近。本次让检测线程只做检测，跟踪线程改用最新姿态，不再死等图像时刻的插值结果。同时去掉取图后的整图 `clone()`。

## 修改文件与行为变化

- `io/gimbal/gimbal.hpp`
- `io/gimbal/gimbal.cpp`
- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`

行为变化：

- 新增 `Gimbal::latest_q()`，直接返回最近一次收到的姿态，不消耗插值队列，也不等待
- 检测线程只做灯条配对或 YOLO
- 跟踪线程用 `latest_q()` 对齐姿态
- 取图线程不再每帧 `clone()` 整图
- 开火和大 yaw 锁定不变

## NUC 同步来源

- 本地分支：`mmwl`
- 本地提交：`876f734`，与 `origin/mmwl` 一致
- NUC 运行目录：`/home/rm/autoaim`

## GitHub 拉取或检查结果

- `git fetch --prune origin` 成功
- `HEAD=876f734`
- `origin/mmwl=876f734`

## 构建与测试结果

- NUC 上 `cmake --build build --target auto_aim_usbcdc -j 4` 通过
- 已重新启动，构建号 `usbcdc-876f734-r6`，运行文件与磁盘文件一致
- 改前异步版本大约 `99~101 FPS`，`pose` 大约 `3~7 ms`
- 改后大约 `147~167 FPS`，`pose` 降到 `0.0 ms`
- 检测耗时仍大约 `4~8 ms`
- 端到端延迟大约 `14~23 ms`
- 调试窗口保持打开
- 二值化和轮廓提取这一步还没做

## 已知风险和回退方式

- 最新姿态可能比图像时刻旧最多约一个 IMU 周期，模型框可能比插值姿态略抖
- 回退本次云台接口和 `auto_aim_usbcdc.cpp`
