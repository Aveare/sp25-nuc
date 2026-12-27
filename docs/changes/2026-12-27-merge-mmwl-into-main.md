# 2026-12-27 合并 mmwl 到 main 并对齐小电脑运行版本

## 修改目的

`origin/main`（`1f6adeb`）直接从 `389891b` 提交了最新的 `auto_aim_usbcdc.cpp`（LB+CLS 4-pt warp、pitch/yaw 防抖、30Hz draw）和 `usbcdc.local.yaml`，但未合入 `mmwl`（`3d4c52b`），导致 `main` 缺少 `auto_aim_usbcdc.cpp` 所需的 `lightbar_pair.hpp`、`control_strategy.hpp`，以及对应的 `tracker`/`target`/`planner`/`extended_kalman_filter` 与 `gimbal.latest_q()` 更新。本次将 `mmwl` 合并入 `main`，使 `main` 恢复完整可构建状态，并与小电脑 `/home/rm/autoaim` 实际运行代码对齐。

## 修改文件与行为变化

- 合入 `mmwl`（`3d4c52b`）的全部依赖与文档：
  - `autoaim_usbcdc_handover_20261225/src/control_strategy.hpp`
  - `autoaim_usbcdc_handover_20261225/src/lightbar_pair.hpp`
  - `tasks/auto_aim/armor.hpp`
  - `tasks/auto_aim/planner/planner.{hpp,cpp}`
  - `tasks/auto_aim/target.{hpp,cpp}`
  - `tasks/auto_aim/tracker.{hpp,cpp}`
  - `tools/extended_kalman_filter.{hpp,cpp}`
  - `io/gimbal/gimbal.{hpp,cpp}`（`latest_q()`）
  - `tests/usbcdc_track_regress.cpp` 与 `CMakeLists.txt` 测试目标
  - `docs/changes/2026-12-26-usbcdc-*.md`（14 篇变更记录）
- 冲突文件保留 `main`（`1f6adeb`）版本（与小电脑 `/home/rm/autoaim` 字节一致）：
  - `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`（SHA-256 LF `581373c22af6`）
  - `autoaim_usbcdc_handover_20261225/configs/usbcdc.local.yaml`（SHA-256 LF `8e70abf487e3`）
- 新增本变更记录 `docs/changes/2026-12-27-merge-mmwl-into-main.md`。

## NUC 同步来源与差异说明

- 通过有线网 `192.168.27.1` 只读核对小电脑 `/home/rm/autoaim`（运行中 PID `12374`，155–174 FPS）：
  - `src/auto_aim_usbcdc.cpp` 与 `configs/usbcdc.local.yaml` 同 `origin/main`（`1f6adeb`）一致；
  - `src/control_strategy.hpp`、`src/lightbar_pair.hpp`、`tasks/auto_aim/{tracker,target,planner/planner}.cpp`、`tools/extended_kalman_filter.cpp` 同 `origin/mmwl`（`3d4c52b`）一致。
- 保留未覆盖的现场差异：
  - `/home/rm/autoaim/io/gimbal/gimbal.{hpp,cpp}` 为独立裁剪版 USB-CDC 串口实现（含 `sp_usbcdc_protocol.h`、`SpStream`、`transport_mutex_`），未覆盖仓库根目录 `io/gimbal/gimbal.{hpp,cpp}`。
  - `/home/rm/sp_vision_25-main/sp_vision_25-main` 的未提交现场改动保持原样，未覆盖或丢弃。
  - 小电脑当前无外网 DNS（无法直连 `github.com`），未在小电脑执行编译。

## GitHub 拉取或检查结果

- 合并前执行 `git fetch --prune origin`：`origin/main=1f6adeb`，`origin/mmwl=3d4c52b`。

## 构建与测试结果

- `#include` 完整性检查（`auto_aim_usbcdc.cpp`）：`MISSING_INCLUDES: []`。
- WSL `g++ -std=c++17 -fsyntax-only -Wall` 语法检查 `auto_aim_usbcdc.cpp`（含 `-Iio/serial/include`）：**0 error**（仅 1 条 `last_draw_ms` 未使用变量警告与 2 条 `thread_safe_queue.hpp` `-Wpessimizing-move` 警告）。
- WSL 编译并运行 `tests/usbcdc_track_regress.cpp`：**`ALL OFFLINE CHECKS PASSED`**（`g++ -std=c++17 -O2`）。
- 完整 `auto_aim_usbcdc` 链接依赖 OpenVINO 与 Hikrobot MVS SDK，本机 WSL 未安装；小电脑遵循禁止远端编译规则，未在 NUC 重复编译。

## 已知风险和回退方式

- 小电脑 `/home/rm/autoaim/io/gimbal/gimbal.{hpp,cpp}` 与仓库根目录版本存在上述 USB-CDC 封装差异，如需统一到仓库主干需另行评审并保留 `sp_usbcdc_protocol.h` 适配。
- 如需回退合并，可回退到 `1f6adeb` 或 `mmwl` `3d4c52b`。
