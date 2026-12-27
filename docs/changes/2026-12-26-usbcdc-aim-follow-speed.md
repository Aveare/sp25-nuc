# 2026-12-26 USB-CDC 预测落点跟随速度

## 修改目的

预测落点跟上当前瞄板的速度偏慢。当前发送的是 MPC 平滑后的角度，并且俯仰还有单次限幅，落点会落后于已经选中的装甲板。

## 修改文件与行为变化

- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
  - 发送的 yaw、pitch 改为规划器给出的预测瞄准角 `target_yaw`、`target_pitch`。
  - 红色 AIM 也改用这组预测落点。
  - 去掉俯仰单次限幅，避免落点追板时被拖慢。
  - 角速度和角加速度仍使用 MPC 输出。

## NUC 同步来源

- 主机：`192.168.1.50`
- 运行目录：`/home/rm/autoaim`
- 修改前核对车上源码与本地一致
- NUC 仓库工作区有未归档改动，本次不覆盖该目录

## GitHub 拉取或检查结果

- 本地分支：`mmwl`
- 修改前 `origin/main` 仍为 `389891b`
- 本地工作区不干净，未执行 `git pull`

## 构建与测试结果

- NUC 上 `cmake --build build --target auto_aim_usbcdc -j 4` 通过
- 重新启动后日志出现 `HikRobot's capture thread started`
- 复测帧率大约 `95~102 FPS`
- 复测时 TX yaw `0.412`、pitch `0.206`，RX yaw `0.344`、pitch `0.145`
- 当前帧模型框与检测框偏差约 `dx=0.7`、`dy=-1.3`
- 落点跟随是否已经够快，需要在连续旋转中再看

## 已知风险和回退方式

- 直接发送预测瞄准角后，换板时落点会跳得更快，模型抖动也会更直接地传到指令。
- 回退：恢复本次修改前的 `auto_aim_usbcdc.cpp`，重新编译并打开摄像头。
