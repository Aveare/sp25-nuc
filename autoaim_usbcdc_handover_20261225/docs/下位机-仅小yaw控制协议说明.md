# 下位机协议扩展说明：仅控制小 yaw（大 yaw 锁定）

> 日期：2026-12-25  
> 目的：在保持 **SP 原始 29 字节下发 / 43 字节上传 + CRC16 帧格式不变** 的前提下，增加“仅小 yaw 自瞄、不带动大 yaw”的显式控制模式。

## 1. 变更点（只扩展下发 `mode` 枚举，不改帧长与校验）

- 帧头：`53 50`（ASCII `SP`）
- 帧长：上位机 → 下位机 **固定 29 字节**（`VisionToGimbal`）
- 校验：CRC16（`sp_crc16(buf, 27)`，初值 `0xFFFF`，反射多项式 `0x8408`，低字节在前）
- **偏移 `2` 的 `mode` 字段扩展如下**：

| `VisionToGimbal.mode` | 含义 | 小 yaw + pitch | 大 yaw | 开火 |
|---:|---|---|---|---|
| `0` | 释放视觉控制（IDLE） | 不控 | 不控 | 不开火 |
| `1` | 全云台控制（不开火，原协议） | 跟随视觉 `yaw/pitch` | 按原逻辑跟随/随动 | 不开火 |
| `2` | 全云台控制（开火，原协议） | 跟随视觉 `yaw/pitch` | 按原逻辑跟随/随动 | 允许开火 |
| **`3`** | **仅小 yaw 控制（不开火，新增）** | **跟随视觉 `yaw/pitch`** | **锁定当前角度 / 禁用随动** | **不开火** |
| **`4`** | **仅小 yaw 控制（开火，新增）** | **跟随视觉 `yaw/pitch`** | **锁定当前角度 / 禁用随动** | **允许开火** |

> 说明：上传帧 `GimbalToVision`（43 字节）**无需任何修改**；下位机切到自瞄时仍上报 `mode = 1`（`AUTO_AIM`）。

## 2. 29 字节下发帧布局（与原协议一致）

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0～1 | 2 | `uint8[2]` | `head` | `53 50` |
| 2 | 1 | `uint8` | `mode` | 见上表（新增 `3` / `4`） |
| 3～6 | 4 | `float` | `yaw` | rad（世界系 `atan2(y, x)`） |
| 7～10 | 4 | `float` | `yaw_vel` | rad/s |
| 11～14 | 4 | `float` | `yaw_acc` | rad/s² |
| 15～18 | 4 | `float` | `pitch` | rad（向上为负） |
| 19～22 | 4 | `float` | `pitch_vel` | rad/s |
| 23～26 | 4 | `float` | `pitch_acc` | rad/s² |
| 27～28 | 2 | `uint16` | `crc16` | 前 27 字节 CRC16 |

## 3. 下位机参考处理代码

```c
#define SP_CMD_IDLE            0u
#define SP_CMD_CTRL_NO_FIRE    1u
#define SP_CMD_CTRL_FIRE       2u
#define SP_CMD_SMALL_YAW_ONLY  3u  /* 仅小 yaw + pitch，大 yaw 锁定，不开火 */
#define SP_CMD_SMALL_YAW_FIRE  4u  /* 仅小 yaw + pitch，大 yaw 锁定，开火   */

void handle_vision_cmd(const SpVisionToGimbal *cmd)
{
    switch (cmd->mode) {
    case SP_CMD_SMALL_YAW_ONLY:
    case SP_CMD_SMALL_YAW_FIRE:
        /* 大 yaw：保持进入该模式时的目标角，或关闭大 yaw 对小 yaw 的随动 */
        big_yaw_lock_current();

        /* 小 yaw + pitch：正常跟随视觉参考量 */
        small_yaw_set_ref(cmd->yaw, cmd->yaw_vel, cmd->yaw_acc);
        pitch_set_ref(cmd->pitch, cmd->pitch_vel, cmd->pitch_acc);

        /* 是否开火由下位机安全策略决定 */
        set_fire_request(cmd->mode == SP_CMD_SMALL_YAW_FIRE);
        break;

    case SP_CMD_CTRL_NO_FIRE:
    case SP_CMD_CTRL_FIRE:
        /* 保留原有全云台逻辑 */
        gimbal_full_set_ref(cmd->yaw, cmd->yaw_vel, cmd->yaw_acc,
                            cmd->pitch, cmd->pitch_vel, cmd->pitch_acc);
        set_fire_request(cmd->mode == SP_CMD_CTRL_FIRE);
        break;

    case SP_CMD_IDLE:
    default:
        /* 释放视觉控制，关闭开火 */
        vision_release_control();
        set_fire_request(0);
        break;
    }
}
```

## 4. 兼容性与联调检查
- **安全兼容**：上位机启用 `small_yaw_only: true` 后默认只发 `mode = 3`（且当前开火已锁死 `fire = false`）。旧固件在 `default` 分支下会忽略 `mode = 3`，不会误拉动大 yaw。
- **联调顺序**：
  1. 下位机切到自瞄模式（上传 `mode = 1`），确认上位机窗口显示 `MODE: AUTO_AIM | SMALL_YAW_ONLY | TX mode=3`；
  2. 确认**大 yaw 不动**、只有**小 yaw 和 pitch** 跟随目标；
  3. 若发现小 yaw 转向反了，检查坐标系/正负号与 IMU `q`（`wxyz`）方向；
  4. 增加超时保护：超过例如 `100~200 ms` 未收到合法 `SP` 帧时自动回到 `IDLE` 释放控制。
