# 2026-12-26 USB-CDC 运行版本、跨板误配与数据同步

## 修改目的

参考录屏 `2026-12-26 17-23-13.mkv`。检查时 NUC 仍在运行已删除的旧程序，窗口显示 `last_id`。3.95～4.30s 出现跨越两块真实装甲板的巨大配对框，随后模型跳变并重新初始化。本次补上构建版本核对，拒绝跨板误配，统一 NIS 拒绝统计，并把预测框、AIM、反馈收进同一帧快照。

## 修改文件与行为变化

- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
- `autoaim_usbcdc_handover_20261225/src/lightbar_pair.hpp`
- `tasks/auto_aim/target.cpp`
- `tasks/auto_aim/tracker.cpp`
- `tasks/auto_aim/tracker.hpp`
- `tasks/auto_aim/planner/planner.cpp`
- `tools/extended_kalman_filter.cpp`
- `tools/extended_kalman_filter.hpp`
- `tests/usbcdc_track_regress.cpp`

行为变化：

- 启动日志和调试窗口显示构建号 `usbcdc-1bbf38a-r2`，并检查 `/proc/self/exe` 是否与磁盘文件一致
- 灯条中心距超过 `3.35` 倍平均灯条长度的组合按跨板误配拒绝；正常双板阈值未整体收紧
- NIS 在进入 EKF 更新前被拒绝时，同步写入 `reject_count` 和 `recent_nis_failures`
- 规划线程发布完整快照，绘制线程使用同一份 `seq`、预测框、REF、AIM
- `dx/dy` 使用实际接受的 `armor.id`，不再按最近检测框搜索
- pitch 限幅后的速度和加速度按实测发送周期计算
- `small_yaw_only: true`、`fire = false`、`auto_fire: false` 保持不变

本轮只改源码并做离线验证，不重启实车。

## NUC 同步来源

- 分支：`mmwl`
- 基线提交：`1bbf38a`
- 本机 `git fetch --prune origin` 成功，本地与 `origin/mmwl` 一致
- NUC `192.168.1.50` / `192.168.1.200` 可 ping 通，但当前 SSH 密钥认证失败，因此没有改写 NUC 工作区，也没有重启实车进程

## GitHub 拉取或检查结果

- 修改前：`HEAD=1bbf38a`，`origin/mmwl=1bbf38a`

## 构建与测试结果

本机用 MSVC 编译 `usbcdc_track_regress`，配置文件为 `autoaim_usbcdc_handover_20261225/configs/usbcdc.local.yaml`。主程序 `auto_aim_usbcdc` 依赖 Linux 头文件和 OpenVINO，未在本机链接。

修改前对照（同一套合成跨板场景，Python 复现旧配对规则）：

- 旧规则会接受宽度 `310 px`、ratio `3.92` 的巨大框
- 正常双板仍能检出 2 块

修改后 C++ 回归：

- 碎片不会生成第二块重叠装甲板
- 正常双板仍为 2 块，宽度保持紧凑
- 跨板场景：`armors=0`，`span_rejects=1`，巨大框被拒绝
- 异常观测不会把半径拉飞，也不会因高度重初始化把 `h` 清零
- NIS 拒绝会计入 `reject_count` 和 `recent_nis_failures`
- 80 帧旋转规划：换板 3 次，跨板跳变 0 次，AIM 落在两板之间 0 次
- 发送 pitch 与参考 pitch 最大差 `0.0090 rad`；限幅 3 次
- 13 ms 发送周期下，固定按 `0.01 s` 计算的速度误差最大 `0.808 rad/s`
- 全部离线检查通过

## 已知风险和回退方式

- 旧进程不会自动换成新二进制。实车评估前必须确认窗口出现 `usbcdc-1bbf38a-r2`，且没有 `RUNTIME_MISMATCH`
- 跨板拒绝依赖灯条间距，极端近距离大装甲仍需实车确认没有漏检
- 回退到 `1bbf38a`
