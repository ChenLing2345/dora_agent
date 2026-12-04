#!/usr/bin/env bash
set -euo pipefail

ROBOT_HOME="/home/HwHiAiUser"
NAV_REPO="$ROBOT_HOME/adora_nano_dora_navigation"
GOSIM_BIN="$ROBOT_HOME/.conda/envs/gosim/bin"
ADORA_BIN="$ROBOT_HOME/.conda/envs/adora/bin"
PATROL_MAIN="$ROBOT_HOME/.octos/skills/adora-nano-patrol/main"
NAV_FLOW="$NAV_REPO/apps/adora_nano_navigation/adora_nano_persistent_navigation.yml"
ARM_START="$ROBOT_HOME/octos-deploy/octos-dora-bridge/scripts/start_SO101_1.14x_bridge.sh"
MISSION_LOG="/tmp/final_mission.log"
MISSION_PID="/tmp/final_mission.pid"

health_ok() {
  curl -fsS -m 2 "$1" >/dev/null 2>&1
}

wait_health() {
  local url="$1" name="$2" timeout_s="$3" i
  for ((i=0; i<timeout_s; i++)); do
    if health_ok "$url"; then
      echo "[OK] $name"
      return 0
    fi
    sleep 1
  done
  echo "[FAIL] $name 在 ${timeout_s}s 内未就绪" >&2
  return 1
}

cleanup_navigation_processes() {
  # 只清理导航仓库进程和持久导航 dora run，不动机械臂 bridge。
  /usr/bin/python3 - <<'PY'
import os, signal, time

def candidates():
    mine = {os.getpid(), os.getppid()}
    found = []
    for name in os.listdir('/proc'):
        if not name.isdigit():
            continue
        pid = int(name)
        if pid in mine:
            continue
        try:
            raw = open(f'/proc/{pid}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='ignore')
        except OSError:
            continue
        if ('/home/HwHiAiUser/adora_nano_dora_navigation/' in raw or
            'dora run apps/adora_nano_navigation/adora_nano_persistent_navigation.yml' in raw):
            found.append(pid)
    return found

for sig in (signal.SIGTERM, signal.SIGKILL):
    pids = candidates()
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

start_navigation_if_needed() {
  local chassis_count
  chassis_count="$(pgrep -fc '[f]eetech-kiwi-chassis-sdk-node' || true)"
  if health_ok "http://127.0.0.1:8769/healthz" && [ "$chassis_count" = "1" ]; then
    echo "[OK] 导航数据流已运行，底盘节点唯一"
    return 0
  fi

  echo "[INFO] 重建单实例导航数据流"
  cleanup_navigation_processes
  cd "$NAV_REPO"
  nohup setsid "$GOSIM_BIN/dora" run "$NAV_FLOW" > /tmp/navigation_final.log 2>&1 </dev/null &
  echo "$!" > /tmp/navigation_final.pid
  wait_health "http://127.0.0.1:8769/healthz" "导航 bridge :8769" 40
  sleep 3
  chassis_count="$(pgrep -fc '[f]eetech-kiwi-chassis-sdk-node' || true)"
  if [ "$chassis_count" != "1" ]; then
    echo "[FAIL] 底盘节点数量异常: $chassis_count" >&2
    exit 1
  fi
  if grep -qiE 'resource busy|failed to open Feetech bus' /tmp/navigation_final.log; then
    echo "[FAIL] 底盘串口打开失败，详见 /tmp/navigation_final.log" >&2
    exit 1
  fi
}

start_arm_if_needed() {
  if health_ok "http://127.0.0.1:8768/healthz"; then
    echo "[OK] 机械臂 bridge :8768"
    return 0
  fi
  echo "[INFO] 启动机械臂 bridge"
  nohup setsid bash "$ARM_START" > /tmp/arm_bridge_final.log 2>&1 </dev/null &
  echo "$!" > /tmp/arm_bridge_final.pid
  if ! wait_health "http://127.0.0.1:8768/healthz" "机械臂 bridge :8768" 60; then
    # 机械臂不可用不应该阻断全部底盘导航；各操作 Skill
    # 还会在到站时尝试自愈，失败则由 patrol 记录并跳站。
    echo "[WARN] 机械臂未就绪，仍继续全部导航"
  fi
  return 0
}

initialize_at_start() {
  cd "$NAV_REPO"
  local inject_try i status_json ready
  # 重启后首帧雷达/里程计可能晚到；在完全静止的定位阶段
  # 最多重发 3 次 start 初始位姿，不下发任何速度或导航目标。
  for inject_try in 1 2 3; do
    "$ADORA_BIN/dora-localize" start --no-wait || true
    for ((i=0; i<20; i++)); do
      status_json="$($ADORA_BIN/dora-nav status --json 2>/dev/null || true)"
      ready="$(STATUS_JSON="$status_json" /usr/bin/python3 - <<'PY'
import json, os
try:
    nav = json.loads(os.environ.get('STATUS_JSON', '{}')).get('navigation', {})
    print('yes' if nav.get('state') == 'WAIT_GOAL' else 'no')
except Exception:
    print('no')
PY
)"
      if [ "$ready" = "yes" ]; then
        echo "[OK] start 初始定位就绪（第 ${inject_try} 次注入）"
        echo "$status_json"
        return 0
      fi
      sleep 1
    done
    echo "[WARN] start 初始定位第 ${inject_try} 次未就绪，静止重试"
  done
  echo "[FAIL] start 初始定位连续 3 次未就绪" >&2
  "$ADORA_BIN/dora-nav" status --json || true
  return 1
}

run_worker() {
  printf '%s\n' '{"from_station":0,"dry_run":false}' | "$PATROL_MAIN" run_patrol
}

if [ "${1:-}" = "--worker" ]; then
  run_worker
  exit $?
fi

echo "=== ADORA Nano 最终整轮任务 ==="
echo "顺序: point1停留 -> point2数字 -> 必要时point2_close补拍 -> point3抓螺丝刀 -> point4放篮子 -> start"

if pgrep -f 'dora run .*/adora-nano-[p]atrol/dataflows/patrol_task.yaml' >/dev/null 2>&1 ||
   pgrep -f '[p]atrol_nodes.orchestration' >/dev/null 2>&1; then
  echo "[INFO] 整轮任务已在运行，不重复启动"
  exit 0
fi

start_arm_if_needed
start_navigation_if_needed

if health_ok "http://10.0.0.113:8789/healthz"; then
  echo "[OK] VLM 10.0.0.113:8789"
else
  echo "[WARN] VLM 当前不可达；巡逻仍会执行全部导航，视觉站失败后自动跳到下一站"
fi

initialize_at_start
rm -f /tmp/patrol_stop /tmp/patrol_result.json /tmp/patrol_params.json "$MISSION_LOG" "$MISSION_PID"
nohup setsid "$0" --worker > "$MISSION_LOG" 2>&1 </dev/null &
echo "$!" > "$MISSION_PID"
echo "[STARTED] PID=$(cat "$MISSION_PID")"
echo "查看实时进度: tail -f $MISSION_LOG"
echo "查看结果: cat /tmp/patrol_result.json"

