# 2026-12-27 USB-CDC 跟踪控制防抖参数外置到 YAML

## 修改目的

将 `auto_aim_usbcdc.cpp` 中硬编码的 yaw/pitch 跟踪防抖、死区、单拍限幅与速度低通参数外置到 `configs/usbcdc.local.yaml`，后续联调可直接修改 YAML 而无需每次重新编译；同时清理重复赋值、未使用变量及过期构建标签。

## 修改文件与行为变化

- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
  - 新增 YAML 读取与安全限幅（默认值与原 `r6` 165 FPS 基线完全一致，默认行为零变化）：
    - `yaw_alpha`（`0.80`，限幅 `[0.05, 1.0]`）
    - `yaw_deadzone_rad`（`0.004`，限幅 `[0.0, 0.05]`）
    - `yaw_max_step_rad`（`0.045`，限幅 `[0.005, 0.25]`）
    - `yaw_vel_lpf`（`0.45`，限幅 `[0.05, 1.0]`）
    - `yaw_max_vel_rad_s`（`4.0`，限幅 `[0.5, 12.0]`）
    - `pitch_alpha`（`0.18`，限幅 `[0.05, 1.0]`）
    - `pitch_deadzone_rad`（`0.006`，限幅 `[0.0, 0.05]`）
    - `pitch_max_step_rad`（`0.010`，限幅 `[0.002, 0.15]`）
    - `pitch_vel_lpf`（`0.30`，限幅 `[0.05, 1.0]`）
    - `pitch_max_vel_rad_s`（`1.5`，限幅 `[0.2, 8.0]`）
  - 启动日志新增一行打印当前生效的 yaw/pitch 控制参数。
  - 删除 `next.yaw_err = ctrl_in.yaw_err;` 的被覆盖重复赋值（保留原有的 `tools::limit_rad(box_yaw - gs.yaw)` 口径）。
  - 删除未使用局部变量 `last_draw_ms`。
  - 构建标签 `kBuildId` 由过期值 `usbcdc-876f734-r6` 更新为 `usbcdc-main-r7`。
- `autoaim_usbcdc_handover_20261225/configs/usbcdc.local.yaml`
  - 写入上述 10 个防抖控制参数及安全范围注释。
  - 修正顶部与内参处的过期注释（标定已为 2026-11-26 `1440×1080` 版，RMS `0.36224 px`）。
- 新增本变更文档 `docs/changes/2026-12-27-usbcdc-yaml-tuning-params.md`。

## NUC 同步来源

- 基于本地/远端 `Aveare/sp25-nuc` `main`（`aaab316`），该版本对应小电脑 `/home/rm/autoaim` 实测 2,061 帧基线（mean `166.9 FPS`，`Tgt>0` 100%，`px_err mean 5.14 px`，`dy p95 7.90 px`）。
- 本次未覆盖小电脑运行目录或 `/home/rm/sp_vision_25-main/sp_vision_25-main` 未提交现场改动；未在小电脑编译。

## GitHub 拉取或检查结果

- 编辑前执行 `git fetch --prune origin`：`HEAD = origin/main = aaab316b3e0d9b6e5ebd5911274095837665775c`。

## 构建与测试结果

- Python YAML 解析校验：10 个新键名及默认值校验通过（`YAML_VALIDATION_OK`）。
- WSL `g++ -std=c++17 -fsyntax-only -Wall` 检查 `auto_aim_usbcdc.cpp`：**0 error**（原 `last_draw_ms` 未使用警告已消除；仅剩 `tools/thread_safe_queue.hpp` 2 条既有 `-Wpessimizing-move` 警告）。
- 完整 `auto_aim_usbcdc` 链接依赖 OpenVINO 与 Hikrobot MVS SDK，本机 WSL 未安装；严格遵守小电脑不编译规则，未在 NUC 编译。

## 已知风险和回退方式

- 所有新增参数默认值与原 `r6` 基线完全相同，默认运行行为不变。
- 若需回退，直接 `git revert` 本次提交或回退到 `aaab316`。
