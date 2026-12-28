# 2026-12-28 usbcdc-main-r12: 实测闭环滞后后提快 pitch、柔化 yaw 降抖 52%

## 诊断（100 Hz 闭环轨迹采集 `/tmp/aim_trace.csv`）

在用户开启自瞄模式下采集 1200+ 帧 100 Hz 轨迹（旋转 3 号蓝靶架，`w ≈ 5.5 rad/s`）：

1. **pitch 软件拖后腿**：`REF_pitch -> TX_pitch` 互相关峰值滞后 **`40 ms`**（叠加云台硬件 `40 ms` 共 `80 ms`），跟随幅度仅 `0.14°`。
2. **yaw 锯齿猛甩**：`ref_y` 实际仅变化 `4.04°`，但 `tx_y` 每拍顶满 `yaw_max_step_rad=0.045 rad (2.6°/tick)` 来回甩 `10.6°~11.5°`；而小 yaw 硬件滞后 `100~110 ms`（`lag=0ms` 时 `corr=-0.743`，`lag=100ms` 时 `corr=+0.836`）。
3. **delay 扫参**：固定 `low/high_speed_delay_time` 为 `0.060 / 0.095 s` 时，`RMS(REF_y, RX_y)` 从 `5.66°` 恶化到 `6.09° / 6.24°`，因此保留 `enable_auto_delay: true`（`0.0`）。
4. **靶架平面倾角观测**：`LOW(0,2)` 拟合平面 `dz/dx=+1.45° dz/dy=-0.70°`，`HIGH(1,3)` 为 `dz/dx=-1.42° dz/dy=-3.63°`（单面平面残差 `1.66~1.79 mm`）；未盲改 `R_camera2gimbal` 外参。

## 本次修改

- `autoaim_usbcdc_handover_20261225/configs/usbcdc.local.yaml`:
  - Pitch 提速：`pitch_alpha: 0.18 -> 0.45`，`pitch_max_step_rad: 0.010 -> 0.025`，`pitch_vel_lpf: 0.30 -> 0.50`。
  - Yaw 柔化：`yaw_alpha: 0.80 -> 0.45`，`yaw_max_step_rad: 0.045 -> 0.020`。
  - `low_speed_delay_time` / `high_speed_delay_time` 保持 `0.0`（自动 `delay≈18~20ms`）。
- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`:
  - `kBuildId` 更新为 `usbcdc-main-r12`。
  - 保持 `bool fire = false;` 锁定不变。

## 实测对比

| 实验 | 核心指标变化 | 结论 |
| --- | --- | --- |
| Pitch 提速 (`0.18->0.45`) | `REF_p->TX_p` 滞后 `40 -> 10 ms (-75%)`；`TX_p->RX_p` 相关性 `0.788 -> 0.929`；`PITCH RMS(REF,RX)` `1.42° -> 1.24°`；`RX_p std` `0.14° -> 0.47°`；`px_err` `7.02 -> 6.84 px` | 保留 |
| Delay 扫参 (`0.000 / 0.060 / 0.095`) | `YAW RMS(REF,RX)`: `5.66° / 6.09° / 6.24°` | 保持自动 `0.0` |
| Yaw 柔化 (`0.80/0.045 -> 0.45/0.020`) | `RX_y std` `0.296° -> 0.141° (-52.4%)`；`RX_y` 摆幅 `1.40° -> 0.68°`；`TX_y` 摆幅 `11.51° -> 8.98°`；`RMS(TX,RX)` `3.52° -> 2.53° (-28.1%)`；`px_err` `7.06 -> 6.96 px` | 保留 |

注：测试后半段观测到 `rx_p` 曾短暂稳定在 `0.100 rad`（`span=0.06°`），提示实车 pitch 轴可能处于限位/待机/阻尼状态，需现场确认。

## 验证

- 小电脑移除临时 `/tmp/aim_trace.csv` 采样代码，与本地、GitHub 保持三端 SHA-256 一致，重新编译启动 `usbcdc-main-r12`（`match=true`）。
