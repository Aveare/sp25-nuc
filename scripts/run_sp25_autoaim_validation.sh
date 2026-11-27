#!/usr/bin/env bash
set -Eeo pipefail

REPO_DIR="/home/rm/sp_vision_25-main/sp_vision_25-main"
RUN_DIR="/tmp/sp25_autoaim_validation"
BRIDGE_PID=""
COD_PID=""

mkdir -p "$RUN_DIR"
echo "$$" > "$RUN_DIR/supervisor.pid"
date --iso-8601=seconds > "$RUN_DIR/started_at.txt"
echo "STARTING" > "$RUN_DIR/result.txt"

cleanup() {
  if [ -n "$COD_PID" ] && kill -0 "$COD_PID" 2>/dev/null; then
    kill -TERM "$COD_PID" 2>/dev/null || true
  fi
  if [ -n "$BRIDGE_PID" ] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
    kill -TERM "$BRIDGE_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

source /etc/profile.d/mvs_sdk.sh
source /opt/ros/humble/setup.bash
source /home/rm/cod_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/rm/cod_deploy/cyclonedds.xml

cd "$REPO_DIR"

if pgrep -af "/build2/cod_sentry" > "$RUN_DIR/existing_cod_sentry.txt"; then
  echo "COD_SENTRY_ALREADY_RUNNING" | tee "$RUN_DIR/result.txt"
  exit 3
fi

/home/rm/cod_ws/install/cod_nuc_bringup/lib/cod_nuc_bringup/sentry_usb_bridge.py \
  --ros-args \
  -p port:=/dev/ttyACM0 \
  -p enable_drive:=false \
  -p enable_autoaim:=false \
  > "$RUN_DIR/serial_bridge.log" 2>&1 &
BRIDGE_PID=$!
echo "$BRIDGE_PID" > "$RUN_DIR/serial_bridge.pid"

sleep 2
if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
  echo "SERIAL_BRIDGE_EXITED" | tee "$RUN_DIR/result.txt"
  exit 5
fi

if ! timeout --signal=INT 12 ros2 topic echo /autoaim/pose --once \
  > "$RUN_DIR/pose_sample.yaml" 2> "$RUN_DIR/pose_probe.err"; then
  echo "POSE_TIMEOUT" | tee "$RUN_DIR/result.txt"
  exit 2
fi

if ! grep -q '^full_pose: true' "$RUN_DIR/pose_sample.yaml"; then
  echo "FULL_POSE_0X1022_MISSING" | tee "$RUN_DIR/result.txt"
  exit 4
fi

echo "FULL_POSE_OK" > "$RUN_DIR/result.txt"
./build2/cod_sentry configs/sentry.yaml > "$RUN_DIR/cod_sentry.log" 2>&1 &
COD_PID=$!
echo "$COD_PID" > "$RUN_DIR/cod_sentry.pid"

set +e
wait "$COD_PID"
status=$?
set -e
echo "$status" > "$RUN_DIR/cod_sentry.exit"
exit "$status"
