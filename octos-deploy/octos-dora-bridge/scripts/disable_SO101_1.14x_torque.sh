#!/usr/bin/env bash
# Hardware-level torque release for SO101_1.14x.
set -euo pipefail

export PATH="$HOME/.conda/envs/gosim/bin:$HOME/.conda/envs/adora/bin:$HOME/.cargo/bin:$PATH"

ROOT="${OCTOS_DEPLOY_ROOT:-/home/HwHiAiUser/octos-deploy}"
BRIDGE="$ROOT/octos-dora-bridge"
REBOT_HW="$ROOT/rebot-hw-dora-node"
PY="${SO101_VENV_PYTHON:-$BRIDGE/.adora-hw-run/venv-python}"
MANIFEST="${ROBOT_MANIFEST:-$REBOT_HW/manifests/SO101_1.14x-hw.json}"

if [ ! -x "$PY" ]; then
  PY="${PYTHON:-python3}"
fi

echo "[SO101_1.14x torque-off] stopping dora dataflow if present..."
dora stop --name SO101_1.14x --coordinator-port 6112 --grace-duration 1s >/dev/null 2>&1 || true

export PYTHONPATH="$REBOT_HW:$BRIDGE/bridge:$ROOT/dora-moveit2:$ROOT/dora-moveit2/examples:$ROOT/dora-moveit2/examples/move_group_demo:${PYTHONPATH:-}"

"$PY" - "$MANIFEST" <<'PY'
import json
import sys
from pathlib import Path

from rebot_hw_node.lerobot_backend import LeRobotBackend

manifest_path = Path(sys.argv[1])
manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

backend = LeRobotBackend(manifest)
try:
    backend.start()
    backend.estop()
    print("[SO101_1.14x torque-off] hardware disable_torque sent")
finally:
    backend.close()
PY
