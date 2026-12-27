# 2026-12-26 USB-CDC 跟踪、选板与显示一致性整改

## 修改目的

参考录屏 `2026-12-26 16-53-46.mkv`。2.43s 后出现异常细长重叠配对框，模型突然偏移，随后跟踪丢失并重新初始化。同时红色 AIM 会停在两板之间，高低板切换时 P 轴参考与下发不一致。本次修复灯条配对、同板关联、EKF 检验、规划换板连续性和调试数据时间对齐。

## 修改文件与行为变化

- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
- `autoaim_usbcdc_handover_20261225/src/lightbar_pair.hpp`
- `tasks/auto_aim/tracker.cpp`
- `tasks/auto_aim/target.cpp`
- `tasks/auto_aim/target.hpp`
- `tasks/auto_aim/planner/planner.cpp`
- `tasks/auto_aim/planner/planner.hpp`
- `tools/extended_kalman_filter.cpp`
- `tests/usbcdc_track_regress.cpp`
- `CMakeLists.txt`

行为变化：

- 拒绝长短差过大的灯条配对，并用空间重叠抑制错误候选框
- 关联时同一模型板必须同时满足距离和朝向门限，更新不得改选其他编号
- NIS 使用预测先验状态和协方差，并按 4 自由度卡方阈值检验
- 一条规划轨迹锁定同一块瞄准板，避免换板时参考状态混合
- 调试画面区分观测编号、规划选板、参考位置、下发指令和云台反馈
- 规划线程按目标时间戳取最新目标，丢失或退出模式时清理历史指令

## NUC 同步来源

- 当前分支：`mmwl`
- 修改前本地与缓存远端：`8d1b9a0`
- `git fetch --prune origin` 本次连接 GitHub 失败，沿用已核对的 `origin/mmwl=8d1b9a0`
- 本次按要求只做本机离线验证，不启动实车

## GitHub 拉取或检查结果

- 工作区原本已有相机头文件和 `auto_buff_debug` 未提交改动，不纳入本次修改
- 上一轮 AIM 预测框改动仍留在工作区，本次一并纳入跟踪与规划整改

## 构建与测试结果

本机 Windows 没有可用的 CMake/OpenCV 工程环境，离线构建和测试在 NUC `/home/rm/autoaim` 完成。测试期间没有重新启动实车控制进程。

- `cmake --build build --target auto_aim_usbcdc -j 4` 通过
- `/tmp/usbcdc_track_regress configs/usbcdc.local.yaml` 全部通过

离线结果：

- 短灯条/碎片不会再生成第二块重叠装甲板
- 正常双板仍能同时检出
- 异常观测不会把半径拉飞，也不会因高度重初始化把 `h` 清零
- 强制关联编号生效，同一帧同一编号不能复用
- 80 帧旋转规划：换板 3 次，跨板跳变 0 次，AIM 落在两板之间 0 次，pitch 参考与目标下发差值为 0
- 一致观测 NIS 低于 9.4877，异常观测 NIS 高于该阈值

修改前没有同一套合成回归数据。录屏中的 197.8 px / -262.3 px 误差、跟踪丢失和实车 P 轴跟随差，仍需实车复测确认。

## 已知风险和回退方式

- 合成观测只能验证软件关联和规划连续性，不能代替实车云台响应
- 回退：恢复上述文件到 `8d1b9a0` 对应版本
