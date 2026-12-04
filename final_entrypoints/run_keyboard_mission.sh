#!/usr/bin/env bash
set -uo pipefail

ROBOT_HOME="/home/HwHiAiUser"
NAV_REPO="$ROBOT_HOME/adora_nano_dora_navigation"
GOSIM_BIN="$ROBOT_HOME/.conda/envs/gosim/bin"
KEYBOARD_FLOW="$ROBOT_HOME/keyboard_chassis_final.yml"
TELEOP="$NAV_REPO/chassis/feetech_kiwi_chassis_dora_node/keyboard_control.py"
METER_MAIN="$ROBOT_HOME/.octos/skills/adora-nano-meter-detect/main"
OBJECT_MAIN="$ROBOT_HOME/.octos/skills/adora-nano-object-operate/main"
MANUAL_LOG="/tmp/keyboard_mission.log"
KEYBOARD_PID=""

exec > >(tee -a "$MANUAL_LOG") 2>&1

health_ok() {
  curl -fsS -m 2 "$1" >/dev/null 2>&1
}

stop_autonomous_navigation() {
  "$ROBOT_HOME/.conda/envs/adora/bin/dora-nav" cancel >/dev/null 2>&1 || true
  /usr/bin/python3 - <<'PY'
import os, signal, time
mine = {os.getpid(), os.getppid()}
def scan():
    found = []
    for name in os.listdir('/proc'):
        if not name.isdigit() or int(name) in mine:
            continue
        try:
            cmd = open(f'/proc/{name}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='ignore')
        except OSError:
            continue
        if ('/home/HwHiAiUser/adora_nano_dora_navigation/' in cmd or
            'dora run apps/adora_nano_navigation/adora_nano_persistent_navigation.yml' in cmd):
            found.append(int(name))
    return found
for sig in (signal.SIGTERM, signal.SIGKILL):
    pids = scan()
    if not pids:
        break
    for pid in pids:
        try:
            os.kill(pid, sig)
        except ProcessLookupError:
            pass
    time.sleep(2 if sig == signal.SIGTERM else 1)
PY
}

start_arm_if_needed() {
  if health_ok "http://127.0.0.1:8768/healthz"; then
    return 0
  fi
  nohup setsid bash "$ROBOT_HOME/octos-deploy/octos-dora-bridge/scripts/start_SO101_1.14x_bridge.sh" \
    >/tmp/arm_bridge_final.log 2>&1 </dev/null &
  local i
  for ((i=0; i<60; i++)); do
    health_ok "http://127.0.0.1:8768/healthz" && return 0
    sleep 1
  done
  echo "[WARN] 机械臂 bridge 未就绪；底盘仍可用键盘行驶，操作站将记录失败并继续"
}

stop_keyboard_flow() {
  /usr/bin/python3 - <<'PY' 2>/dev/null || true
import os
try:
    fd = os.open('/tmp/feetech_kiwi_keyboard_fifo', os.O_WRONLY | os.O_NONBLOCK)
    os.write(fd, b'stop\n')
    os.close(fd)
except OSError:
    pass
PY
  if [ -n "$KEYBOARD_PID" ]; then
    kill -TERM -- "-$KEYBOARD_PID" 2>/dev/null || kill -TERM "$KEYBOARD_PID" 2>/dev/null || true
    sleep 1
  fi
  # Dora 节点可由 daemon 重新托管并脱离 dora-run 进程组；
  # 再按导航仓库路径清理一次，确保底盘串口真正释放。
  stop_autonomous_navigation
}
trap stop_keyboard_flow EXIT INT TERM

start_keyboard_flow() {
  rm -f /tmp/feetech_kiwi_keyboard_fifo
  nohup setsid "$GOSIM_BIN/dora" run "$KEYBOARD_FLOW" >/tmp/keyboard_chassis_final.log 2>&1 </dev/null &
  KEYBOARD_PID="$!"
  local i
  for ((i=0; i<20; i++)); do
    if [ -p /tmp/feetech_kiwi_keyboard_fifo ] &&
       pgrep -f '[f]eetech-kiwi-chassis-sdk-node' >/dev/null 2>&1; then
      if grep -qiE 'resource busy|failed to open Feetech bus' /tmp/keyboard_chassis_final.log; then
        echo "[FAIL] 底盘串口被占用" >&2
        exit 1
      fi
      return 0
    fi
    sleep 1
  done
  echo "[FAIL] 键盘底盘数据流未就绪" >&2
  exit 1
}

drive_to() {
  local label="$1"
  echo
  echo "============================================================"
  echo "键盘驶往 $label：W/S 前后，Q/E 左右横移，A/D 旋转，空格停车，到位后按 X"
  echo "============================================================"
  KEY_LINEAR_SPEED=0.06 KEY_ANGULAR_SPEED=0.12 \
    "$GOSIM_BIN/python3" "$TELEOP" --teleop
  sleep 1
}

meter_complete() {
  /usr/bin/python3 - <<'PY'
import json, sys
try:
    d = json.load(open('/tmp/meter_result.json', encoding='utf-8'))
    nums = d.get('numbers') or []
    ok = d.get('state') == 'DONE' and bool(nums)
except Exception:
    ok = False
sys.exit(0 if ok else 1)
PY
}

echo "=== 纯键盘导航备用整轮任务 ==="
echo "底盘速度: 0.06 m/s，角速度: 0.12 rad/s"
echo "每次按 X 代表已到该站，脚本会立即停车并自动执行站点任务。"

start_arm_if_needed
if health_ok "http://10.0.0.113:8789/healthz"; then
  echo "[OK] VLM 10.0.0.113:8789"
else
  echo "[WARN] VLM 不可达，键盘路线仍继续"
fi
stop_autonomous_navigation
start_keyboard_flow

drive_to "point1（阀门站）"
echo "[point1] 到站展示 2 秒，跳过阀门操作"
sleep 2

for meter_try in 1 2 3; do
  if [ "$meter_try" = "1" ]; then
    drive_to "point2（平板数字站）"
  else
    drive_to "point2 更完整观察位（第 ${meter_try} 个底盘视点）"
  fi
  echo "[point2] 数字识别：本视点最多中/左/右 3 幅画面"
  printf '{}\n' | bash "$METER_MAIN" meter_detect || true
  if meter_complete; then
    echo "[point2] 已得到完整数字"
    break
  fi
  echo "[point2] 本视点不完整，切换到下一键盘视点"
done

drive_to "point3（螺丝刀站）"
echo "[point3] 自动识别、夹紧和竖直上提，失败时再定位一次"
printf '%s\n' '{"phase":"pick","target_object":"screwdriver","dry_run":"none","max_attempts":2}' | \
  bash "$OBJECT_MAIN" object_operate_loop || true

drive_to "point4（蓝色篮子站）"
echo "[point4] 到篮子中心上方张爪，到位失败时再试一次"
printf '%s\n' '{"phase":"place","target_object":"screwdriver","dry_run":"none","max_attempts":2}' | \
  bash "$OBJECT_MAIN" object_operate_loop || true

drive_to "start（返回起点）"
echo "[DONE] 键盘备用整轮任务已结束，底盘已停车"

