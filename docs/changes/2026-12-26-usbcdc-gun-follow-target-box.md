# 2026-12-26 USB-CDC 取消紫框并让炮口跟随目标框

## 修改目的

调试画面上的紫色预测框和当前目标框不是同一时刻，落点容易看起来离开目标框。本次去掉紫色预测框，改为让炮口跟随当前目标框，并用当前目标板的弹道解算保持落点在目标框内。

## 修改文件与行为变化

- `autoaim_usbcdc_handover_20261225/src/auto_aim_usbcdc.cpp`
- `autoaim_usbcdc_handover_20261225/src/control_strategy.hpp`

行为变化：

- 不再绘制紫色 `P0~P3` 预测框
- 有目标时始终按当前瞄准板计算 yaw/pitch，不再为了预测提前量把落点送出当前目标框
- 优先使用已关联的检测板，没有关联检测时使用当前模型板
- 有目标时持续跟随目标框，不再进入只动 pitch 的保持
- 继续锁定开火和大 yaw，`TX mode=3`

## NUC 同步来源

- 本地分支：`mmwl`
- 本地基线提交：`da1e878`
- NUC 运行目录：`/home/rm/autoaim`
- 修改前 `192.168.1.50` SSH 超时，部署前再连

## GitHub 拉取或检查结果

- `git fetch --prune origin` 失败：连接被重置
- 本地 `HEAD=da1e878`，上次已知 `origin/mmwl=1bbf38a`

## 构建与测试结果

本机 `usbcdc_track_regress` 全部通过。NUC `192.168.1.50` 和 `192.168.1.200` 当前 ping 不通，尚未部署，也还没有重新打开摄像头核对落点。

## 已知风险和回退方式

- 取消预测提前量后，高速旋转目标的实际弹着可能落后于当前框
- 回退本次 `auto_aim_usbcdc.cpp` 和 `control_strategy.hpp`
