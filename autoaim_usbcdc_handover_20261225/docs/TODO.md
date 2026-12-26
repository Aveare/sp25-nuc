# TODO

## 当前要求（暂不启用）
- [ ] **暂不检测装甲板几号数字（跳过数字分类与 `not_armor` 过滤）**
  - 日期：2026-12-25
  - 原因：暗光环境下灯条可见，但装甲板中心数字贴纸过暗难以辨识，当前阶段只需验证**灯条检测与灯条配对几何框**。
  - 当前替代方案：使用 `/home/rm/sp_vision_25-main/sp_vision_25-main/build2/lightbar_detect_test`（基于 `sp25` 的 `max(B,G,R)` 阈值二值化 + `Lightbar` 几何过滤 + 同色灯条配对，跳过 `classifier_.classify()` / `check_name()` / `check_type()`）。
  - 后续恢复条件：补充环境光照或确认数字贴纸清晰可见后，恢复数字分类与 `min_confidence` 过滤（对应 `camera_detect_test` / `yolov5.cpp` / `detector.cpp` 的 `check_name()`）。

## 其他待办
- [ ] 核对并替换 `~/autoaim/configs/usbcdc.local.yaml` 中的相机内参/外参（当前为仓库示例值，NUC 已有标定参考：`sp_vision_25-main/configs/standard3.yaml` 与 `sentry.yaml`）。
- [ ] 检查 `/dev/ttyACM0`（下位机 USB CDC）是否持续发送 43 字节 SP 协议帧（含 CRC16），以及进入自瞄时是否上传 `mode=1`。
- [ ] 根据实际场地光照微调 `exposure_ms` 与 `gain`（原 `configs/standard3.yaml` 已备份为 `configs/standard3.yaml.bak_20261225`）。
