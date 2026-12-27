# 2026-12-27 USB-CDC 实测调优：曝光降至 2.5ms 并确认硬件增益上限 16.9

## 修改目的

基于小电脑 `/home/rm/autoaim` 运行中 `usbcdc-main-r7` 的实测 A/B 对比，优化图像清晰度、横向偏差与检测耗时，并记录相机硬件增益上限及灯条阈值边界。

## 修改文件与行为变化

- `autoaim_usbcdc_handover_20261225/configs/usbcdc.local.yaml`
  - `exposure_ms`: `4` → `2.5`（降低拖影与检测耗时，保持 `Tgt>0` 100%）。
  - 保留 `gain: 16.9`（实测 `MV-CS016-10UC` 设 `18.0` 报 `MV_CC_SetFloatValue("Gain", 18) failed: 0x80000102`）。
  - 保留 `lightbar_threshold: 220`、`lightbar_max_rect_err: 30`、`lightbar_max_angle_diff: 20` 及默认 `pitch_*`/`yaw_*` 参数（`235/22/16` 实验出现异常尖峰，已回退）。
- 新增本变更文档 `docs/changes/2026-12-27-usbcdc-exposure-tune.md`。

## 实测 A/B 对比数据（小电脑 PID 实机运行）

| 组别 | 样本 | `fps` | `det` (mean/med/p95) | `trk` mean | `px_err` (mean/med/p95) | `abs_dx` (mean/med/p95) | `abs_dy` (mean/p95) | `Tgt>0` | 告警 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 基线 `exp=4.0, gain=16.9` | 114 | 168.2 | 4.83 / 4.80 / 7.60 ms | 0.82 ms | 5.06 / 3.70 / 12.50 px | 3.19 / 2.20 / 9.50 px | 3.38 / 9.20 px | 100% | 0 |
| **Trial 1 `exp=2.5, gain=18.0`*** | 27 | 167.3 | 4.13 / 3.50 / 6.20 ms | 0.60 ms | **3.90 / 3.80 / 6.70 px** | 2.48 / 2.60 / 5.80 px | 2.32 / 5.80 px | 100% | Gain 超限 |
| Trial 2 `exp=2.5, thr=235, re=22, ad=16` | 20 | 165.3 | 4.34 / 4.05 / 7.00 ms | 0.55 ms | 26.53 / 5.85 / 154.30 px | 2.94 / 1.90 / 8.40 px | 25.51 / 154.20 px | 100% | 回退 |
| **确认版 `exp=2.5, gain=16.9`** | 27 | 165.2 | **4.33 / 4.30 / 7.10 ms** | **0.61 ms** | **4.16 / 3.10 / 11.40 px** | **1.58 / 1.30 / 4.10 px** | 3.51 / 10.70 px | **100%** | **0** |

## GitHub 拉取或检查结果

- 编辑前 `HEAD = origin/main = dc2c93f`。

## 已知问题与下一步优化方向

- `Armors=1` 与 `Armors=2` 切换时 `dy` 均值存在跳变（`Armors=1/2` 高度差约 `2~5 px`），是当前 `abs_dy` 偏大于 `abs_dx` 的主因；
- `tasks/auto_aim/tracker.cpp:70` 中心点仍硬编码 `(1280/2, 720/2)`，后续需核对并适配 `1440×1080` 传感器尺寸；
- `auto_aim_usbcdc.cpp` 在 `detected.armors.size() <= 2` 时未剔除分类为 `not_armor` 的误配框；
- 实车静态打靶校准 `yaw_offset`/`pitch_offset` 前保持 `bool fire = false;` 锁定。

## 回退方式

将 `configs/usbcdc.local.yaml` 中 `exposure_ms` 改回 `4` 并重启 `auto_aim_usbcdc`。
