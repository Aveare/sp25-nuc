# 2026-12-28 usbcdc-main-r16: 变速自瞄策略（低速积极追板 / 高速稳锁预测中心落点）

## 背景与设计目标

用户明确要求：
- **低速追**：低速/正常移动时，小 yaw 主动跟板动起来；
- **高速稳锁落点**：高速小陀螺时不再来回锯齿甩枪，只要稳稳锁在预测落点让每块正脸板扫过准星就能打中；
- 变速过渡平滑可调（全部参数外置到 YAML，免重编微调）。

## 本次修改

- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`:
  - `kBuildId` 更新为 `usbcdc-main-r16`。
  - 根据 EKF 估计角速度 `|w|` 在 `[spin_low_w, spin_high_w]` 区间线性计算 `spin_blend ∈ [0, 1]`：
    - 低速（`|w| <= 2.2 rad/s`，状态显示 `FOLLOW_LOW`）：`yaw_target = plan.target_yaw`，`yaw_alpha=0.72, yaw_max_step_rad=0.036`，小 yaw 积极追板。
    - 过渡区（`2.2 < |w| < 4.2 rad/s`，`SPIN_BLEND`）：目标、增益与步长连续线性过渡，无切换跳变。
    - 高速（`|w| >= 4.2 rad/s`，`CENTER_HIGH`）：`yaw_target` 按 `high_speed_center_weight=0.85` 融合至带平移速度提前量 `(vx, vy) * (t_fly + delay)` 的预测中心落点 `center_yaw`，小 yaw 切柔档（`yaw_alpha_high=0.35, yaw_max_step_high=0.015`），`pitch` 平滑过渡到 `plan.target_pitch` 预判过中心板高度。
  - 启动日志打印全部 `spin(...)` 参数；保持 `bool fire = false;` 锁定不变。
- `autoaim_usbcdc_handover_20261225/configs/usbcdc.local.yaml`:
  - 新增 `spin_low_w: 2.2`、`spin_high_w: 4.2`、`yaw_alpha_high: 0.35`、`yaw_max_step_high: 0.015`、`high_speed_center_weight: 0.85`。
  - 低速档 `yaw_alpha: 0.72`、`yaw_max_step_rad: 0.036`。

## 实测结果（高速靶 `w ≈ 5.5~5.8 rad/s`，小电脑 `/home/rm/autoaim`）

- 连续 30 秒：`FPS=241.3`，`det=3.58ms`，`e2e=11.7ms`，`Tgt>0=30/30 (100%)`
- 精度对比 `r15` 高速基线：
  - `px_err` 均值：`8.36 -> 7.00 px (-16.3%)`，中位 `7.80 -> 6.60 px`，`p90` `13.1 -> 11.7 px`，`max=14.1 px`
  - `abs_dx` 均值：`5.36 -> 3.33 px (-37.9%)`
- 实拍 4 帧截图（`r16_0..3.png`）：画面稳定显示 `CENTER_HIGH`，`TX yaw` 从此前高速下 `11.5°` 来回猛甩收敛到 **`0.627~0.637 rad`（仅 `0.57°` 波动，降幅 95%）**，`AIM` 红圈稳稳钉在旋转中心正下方预测落点，每块正面 3 号板直接扫过枪口。

## 验证

- 小电脑 `/home/rm/autoaim` 与本地、GitHub 三端 SHA-256 一致，`build=usbcdc-main-r16 match=true`。
