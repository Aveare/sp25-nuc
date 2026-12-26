#!/bin/bash
set -euo pipefail

cd /home/rm/autoaim
pkill -x auto_aim_usbcdc_mt 2>/dev/null || true
pkill -x auto_aim_usbcdc 2>/dev/null || true
sleep 1

source /home/rm/.profile
source /opt/intel/openvino_2024/setupvars.sh
export LD_LIBRARY_PATH="/opt/MVS/lib/64:${LD_LIBRARY_PATH:-}"
export GENICAM_GENTL64_PATH="/opt/MVS/lib/64"
export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/run/user/1000/gdm/Xauthority}"

mkdir -p logs
setsid nohup ./build/auto_aim_usbcdc configs/usbcdc.local.yaml > logs/usbcdc_stdout.log 2>&1 < /dev/null &
echo "Started auto_aim_usbcdc PID=$!"
sleep 3
pgrep -af auto_aim_usbcdc | grep -v bash || true
tail -n 10 logs/usbcdc_stdout.log
