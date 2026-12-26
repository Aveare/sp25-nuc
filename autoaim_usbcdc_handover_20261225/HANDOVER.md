# SP25 小 yaw 自瞄交接文档

> 日期：2026-12-25  
> 上游仓库：`https://github.com/1mx-dev/autoaim`（基于 `TongjiSuperPower` `sp_vision_25` 整理）  
> 目标主机：NUC（`192.168.27.1`，用户名 `rm`，主机名 `rm-AIO`）  
> 备用目录：`/home/rm/sp_vision_25-main/sp_vision_25-main`

---

## 1. 当前系统状态（已验证跑通）

- **上位机运行目录**：`/home/rm/autoaim`
- **主程序**：`/home/rm/autoaim/build/auto_aim_usbcdc configs/usbcdc.local.yaml`
- **异步推理独立版**（备用）：`/home/rm/autoaim/build/auto_aim_usbcdc_mt configs/usbcdc.local.yaml`（`max_inflight=2`、`recorder=OFF`、`960x720` 预览，使用 OpenVINO GPU YOLOv5）
- **实测效果（2026-12-25 现场验证）**：
  - `FPS: 87.0 | AUTO_AIM | LB:4 Armors:2 Tgt:1 | LIGHTBAR_1TO1 | fire=LOCKED`
  - `EKF r=0.225m l=-0.002m h=-0.000m w=2.43rad/s`（4 块装甲板整车建模稳稳锁住旋转目标）
  - USB-CDC：`/dev/ttyACM0`（`usb-YueLuEmbedded_Vision_Comm_port_305E356D3034-if00`），实测 **`99.7~99.9 Hz`、CRC16 错误 `0`、`|q|=1.0000`、`bullet_speed=24.0 m/s`**
  - 实时窗口：`sp25_usbcdc_view`（`720x540`，显示在 NoMachine 桌面 `:0`）

---

## 2. 硬件与软件环境

| 项目 | 参数 / 路径 |
|---|---|
| NUC IP / SSH | `192.168.27.1`（用户 `rm`，密钥 `id_ed25519_nuc`；NUC 无外网，依赖从本地打包传输） |
| 相机 | 海康 `MV-CS016-10UC`（USB3.0，`2bdf:0001`） |
| 相机 SDK | 系统 MVS `5.1.1`（**必须**设置 `LD_LIBRARY_PATH=/opt/MVS/lib/64` 与 `GENICAM_GENTL64_PATH=/opt/MVS/lib/64`，否则报 `MV_E_LOAD_LIBRARY 0x8000000c`） |
| 推理框架 | OpenVINO `2024.6.0`（`/opt/intel/openvino_2024/setupvars.sh`） |
| USB-CDC 串口 | `/dev/ttyACM0`（`rm` 已在 `dialout` 组） |
| 桌面显示 | NoMachine 映射到 `:0`（`XAUTHORITY=/run/user/1000/gdm/Xauthority`） |

---

## 3. 相比上游 `1mx-dev/autoaim` 的改动清单

所有改动文件已打包至本交接包的 `autoaim_handover_20261225/`：

1. **`io/gimbal/sp_usbcdc_protocol.h`、`io/gimbal/gimbal.hpp`**
   - 保持 **29 字节下发 / 43 字节上传 + CRC16** 帧格式完全不变；
   - 扩展 `VisionToGimbal.mode` 枚举：
     - `0`：`SP_CMD_IDLE`（释放控制）
     - `1`：`SP_CMD_CTRL_NO_FIRE`（全云台，不开火）
     - `2`：`SP_CMD_CTRL_FIRE`（全云台，开火）
     - **`3`：`SP_CMD_SMALL_YAW_ONLY`（仅控小 yaw + pitch，大 yaw 锁定，不开火）**
     - **`4`：`SP_CMD_SMALL_YAW_FIRE`（仅控小 yaw + pitch，大 yaw 锁定，开火）**
2. **`src/auto_aim_usbcdc.cpp`**
   - 支持 **`small_yaw_only: true`**（下发 `mode=3`，`fire` 当前硬锁为 `false`）；
   - 支持 **`use_lightbar_only: true`**（暗光无数字模式下跳过 YOLOv5，使用 `max(B,G,R)` 阈值 + `3×3 MORPH_OPEN` + 平行度 + 中间阻断 + 一对一不重叠配对，60s 抓拍 8,944 帧验证零误配）；
   - 支持 **`enable_record: false`**（按需创建 `tools::Recorder`，避免磁盘写满与 I/O 卡顿）；
   - 新增 **`sp25_usbcdc_view`**（`720x540`）：叠加灯条线、配对框、**4 块装甲板 EKF 模型投影（`#0/#1/#2/#3`）**、**旋转中心 `C`**、**白色枪口准心 `GUN`（`RX`）**、**红色预测击打点 `AIM`（`TX`）** 及实时 `EKF r/l/h/w`。
3. **`src/auto_aim_usbcdc_mt.cpp`**
   - 独立异步推理链入口（OpenVINO GPU `MultiThreadDetector`，双缓冲 `max_inflight=2` 限流消除 `queue is full!` 与 `Large dt` 卡顿，无录像，`960x720` 预览）。
4. **`configs/usbcdc.local.yaml`**
   - 本机运行配置（不入上游 git，已单独纳入交接包备份）。
5. **`sp25_tests/`**
   - `lightbar_detect_test.cpp` 与 60s 抓拍分析原始数据 `lightbar_capture_60s.csv`（8,944 帧，`149.9 FPS`）。

---

## 4. 当前已生效的关键参数（`configs/usbcdc.local.yaml`）

```yaml
enemy_color: "blue"
small_yaw_only: true      # TX mode=3 仅控小 yaw，大 yaw 锁定
use_lightbar_only: true   # 跳过数字分类，一对一灯条配对
enable_record: false      # 关闭 .avi 录像
auto_fire: false          # 代码中同步硬锁 fire=false

exposure_ms: 4
gain: 16.9                # 海康 MV-CS016-10UC 最大增益上限

R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1]
camera_matrix: [2420.406021, 0.0, 715.737041, 0.0, 2418.567995, 536.262617, 0, 0, 1]
distort_coeffs: [-0.035353156, 0.162902640, -0.003264080, -0.002689476, 0]
R_camera2gimbal: [0.01928451708725664, 0.00012696140743255463, 0.99981402834802846,
                  -0.99981344688553653, -0.0010834913551969569, 0.019284643459122196,
                  0.0010857382619952124, -0.99999940496346484, 0.00010604311483339372]
t_camera2gimbal: [0.130896, 0.0, 0.0342]  # 实测：光心在枪管正上方 34.2mm，y=0

yaw_offset: -0.8          # 度，来自 sentry.yaml（实测微调入口）
pitch_offset: -1          # 度，来自 sentry.yaml（SP 向上为负）
```

> **灯条一对一默认参数**（可在 YAML 中新增同名字段覆盖，无需重编译）：  
> `lightbar_threshold: 210`、`lightbar_min_length: 45`、`lightbar_max_armor_ratio: 2.8`、`lightbar_max_side_ratio: 1.25`、`lightbar_max_angle_diff: 12`、`lightbar_max_rect_err: 18`

> **避坑提示**：`sp_vision_25-main/configs/sentry.yaml` 当前的 `R_camera2gimbal` 标注了 `WARNING: det(R) ~= -1`（镜像矩阵），**切勿直接复制使用**；当前使用的是其备份 `sentry.yaml.bak_20261128_pre_ee74ce2` 中的合法 `SO(3)` 矩阵。

---

## 5. 常用运维命令

### 一键启动 / 停止（NUC 上）
```bash
# 启动（仅小 yaw、无数字识别、720x540 画面）
~/autoaim/start_small_yaw.sh

# 停止
pkill -x auto_aim_usbcdc; pkill -x auto_aim_usbcdc_mt

# 查看日志
tail -f ~/autoaim/logs/usbcdc_stdout.log

# 切回 YOLOv5（补光后）
# 将 ~/autoaim/configs/usbcdc.local.yaml 中 use_lightbar_only 改为 false 后重启
```

### 重新编译
```bash
cd ~/autoaim
source ~/.profile
source /opt/intel/openvino_2024/setupvars.sh
cmake --build build --target auto_aim_usbcdc -j 4
```

### 校验 USB-CDC 下位机通信
- 有效帧率应约 `100 Hz`、`CRC16 错误 = 0`、`bullet_speed > 0`、`mode = 1`（`AUTO_AIM`）；
- 若收到 `NV`（`4e 56`）或 `0xA5` 帧，说明下位机刷回了旧固件，需要切回 SP 43B/29B 协议固件。

---

## 6. 交接文档与相关附件

- 下位机协议扩展说明：`docs/下位机-仅小yaw控制协议说明.md`
- USB-CDC 协议适配需求：`docs/USB-CDC自瞄协议适配需求.md`
- 暂不检测数字待办：`docs/TODO.md`

---

## 7. 待办与后续优化建议

- [ ] **实测标定 `yaw_offset` / `pitch_offset`**：建议先归零，在 `2m~3m` 静止靶上用激光笔/实弹按 `角度(°) ≈ 偏差(cm) / 距离(m) / 1.75` 微调。
- [ ] **重新标定 `R_camera2gimbal`**：当前使用备份中的近零倾角合法 `SO(3)` 矩阵，若支架有实际倾角需重新做手眼标定。
- [ ] **延迟补偿**：`low_speed_delay_time` / `high_speed_delay_time` 当前为 `0.0 s`，打小陀螺时可按实测滞后调至 `0.02~0.08 s`。
- [ ] **远距灯条与大小装甲板**：`lightbar_min_length: 45` 偏近距，拉远测试建议调至 `25~35`；若需区分英雄大装甲板可按 `armor.ratio` 分类。
- [ ] **安全解锁开火**：确认跟随稳定后，将 `auto_aim_usbcdc.cpp` 中硬锁的 `bool fire = false;` 改为受 `auto_fire && plan.fire && tgt.convergened()` 控制（`mode=4`）。
- [ ] **补光后恢复 YOLOv5**：将 `use_lightbar_only` 改为 `false`（或启动 `build/auto_aim_usbcdc_mt`）。
