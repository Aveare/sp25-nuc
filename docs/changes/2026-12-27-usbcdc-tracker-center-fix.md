# 2026-12-27 修复 tracker.cpp 图像中心点并记录灯条单通道/假框 A/B 实测结论

## 修改目的

修正 `tasks/auto_aim/tracker.cpp` 第 70 行仍硬编码旧分辨率 `(1280/2, 720/2)` 的中心点错误，使其与第 141 行及当前海康相机全画幅 `1440×1080` 输出一致；同时记录 `extractChannel` 单通道二值化与 `not_armor` 过滤在小电脑实机 A/B 测试中的真实表现。

## 修改文件与行为变化

- `tasks/auto_aim/tracker.cpp`
  - 第 70 行 `img_center` 由 `(1280.0f / 2, 720.0f / 2)` 修正为 `(1440.0f / 2, 1080.0f / 2)`，与第 141 行一致。
- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
  - 构建标签更新为 `usbcdc-main-r10`（保持 `not_armor` 兜底策略不变）。
- `autoaim_usbcdc_handover_20261225/src/lightbar_pair.hpp`
  - 经实测对比后保留原 `max(B, G, R)` 二值化（`r10` 的 `px_err` 和 `abs_dy` 比单通道 `r9` 更稳）。
- 新增本变更文档 `docs/changes/2026-12-27-usbcdc-tracker-center-fix.md`。

## 实测 A/B 对比（小电脑 PID 实机运行，`exp=2.5, gain=16.9, fire=LOCKED`）

| 版本 | 改动 | `fps` | `det` mean | `e2e` mean | `px_err` (mean/med/max) | `abs_dy` (mean/med) | 结论 |
|---|---|---:|---:|---:|---:|---:|---|
| `r8` | 单通道 + 删假框 + 修中心 | 159.3 | 3.24 ms | 13.80 ms | 7.78 / 4.80 / 46.80 px | 6.80 / 3.70 px | 出现 46.8px 跳变，回退删假框 |
| `r9` | 单通道 + 修中心 | 159.2 | 3.48 ms | 9.84 ms | 13.62 / 11.00 / 38.70 px | 11.97 / 6.95 px | 纵向上偏变差，回退单通道 |
| **`r10`** | **原 `max(BGR)` + 修中心** | **168.0** | 4.38 ms | 13.70 ms | **5.92 / 4.05 / 14.50 px** | **4.17 / 2.40 px** | **保留** |

## 构建与测试结果

- WSL 语法检查 + `tests/usbcdc_track_regress.cpp`：**`ALL OFFLINE CHECKS PASSED`**（本次 `tracker.cpp` 与 `auto_aim_usbcdc.cpp` 均经实机编译验证）。
- 小电脑 `/home/rm/autoaim` 编译 `auto_aim_usbcdc`：**0 error / 0 warning**（PID `6601`，`WARNINGS: 0`）。

## 备注

- `r9`（14/34）与 `r10`（15/29）均出现约一半采样 `px_err=-1.0`（日志采样瞬时未匹配到目标当前板 ID），说明该现象与 `extractChannel` 无关，后续建议结合现场画面确认是否与目标旋转角度/暗光有关。
