#!/usr/bin/env bash
set -euo pipefail

export NO_PROXY="${NO_PROXY:-127.0.0.1,localhost}"
export no_proxy="${no_proxy:-127.0.0.1,localhost}"

SKILL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

find_bridge_repo() {
  local candidates=(
    "${OCTOS_DORA_BRIDGE:-}"
    "$SKILL_DIR/.."
    "$SKILL_DIR/../skills/octos-dora-bridge"
    "$HOME/.octos/skills/skills/octos-dora-bridge"
    "$HOME/octos-dora-bridge"
  )
  local d
  for d in "${candidates[@]}"; do
    [ -n "$d" ] || continue
    if [ -d "$d/dataflows" ] && [ -d "$d/bridge" ]; then
      cd "$d" && pwd
      return 0
    fi
  done
  return 1
}

BRIDGE_REPO="$(find_bridge_repo)" || {
  echo "could not find octos-dora-bridge; set OCTOS_DORA_BRIDGE=/path/to/octos-dora-bridge" >&2
  exit 1
}

RUN_DIR="${ADORA_NANO_RUN_DIR:-${ADORA_RUN_DIR:-${SO101_BRIDGE_RUN_DIR:-$BRIDGE_REPO/.adora-hw-run}}}"
mkdir -p "$RUN_DIR"

find_dora_moveit2() {
  local candidates=(
    "${DORA_MOVEIT2:-}"
    "$BRIDGE_REPO/../dora-moveit2"
    "$HOME/so101-sim/dora-moveit2"
    "$HOME/dora-moveit2"
  )
  local d
  for d in "${candidates[@]}"; do
    [ -n "$d" ] || continue
    if [ -f "$d/examples/move_group_demo/move_group_demo/nodes/trajectory_executor.py" ]; then
      cd "$d" && pwd
      return 0
    fi
  done
  return 1
}

install_adora_nano_moveit_config() {
  local dora_moveit2="$1"
  local src="$BRIDGE_REPO/configs/adora_nano_left.py"
  local dst="$dora_moveit2/examples/move_group_demo/move_group_demo/config/adora_nano_left.py"
  [ -f "$src" ] || {
    echo "missing ADORA Nano config template: $src" >&2
    exit 1
  }
  mkdir -p "$(dirname "$dst")"
  cp "$src" "$dst"
}

default_extra_pythonpath() {
  local py="${1:-python3}"
  local ver
  ver="$("$py" -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")' 2>/dev/null || true)"
  [ -n "$ver" ] || return 0
  local paths=()
  local d
  while IFS= read -r d; do
    [ -d "$d" ] && paths+=("$d")
  done < <("$py" - <<'PY' 2>/dev/null
import sysconfig
seen = set()
for key in ("purelib", "platlib"):
    path = sysconfig.get_paths().get(key)
    if path and path not in seen:
        print(path)
        seen.add(path)
PY
)
  local IFS=:
  echo "${paths[*]}"
}

find_default_python() {
  local candidates=(
    "${PYTHON:-}"
    "$HOME/so101-sim/venv/bin/python3"
    "$HOME/so101-sim/venv/bin/python"
    "$(command -v python3 2>/dev/null || true)"
  )
  local p
  for p in "${candidates[@]}"; do
    [ -n "$p" ] || continue
    local extra_pythonpath
    extra_pythonpath="$(default_extra_pythonpath "$p")"
    if [ -x "$p" ] && PYTHONPATH="$extra_pythonpath:${PYTHONPATH:-}" "$p" -c 'import dora, draccus, lerobot, torch, uvicorn' >/dev/null 2>&1; then
      echo "$p"
      return 0
    fi
  done
  return 1
}

find_rebot_python() {
  local dora_moveit2="$1"
  local rebot_hw_repo="$2"
  local moveit_arm_repo="$3"
  local bridge_pkg="$BRIDGE_REPO/bridge"
  [ -d "$bridge_pkg/octos_spec_bridge" ] || bridge_pkg="$HOME/.octos/skills/bridge"
  local candidates=(
    "${PYTHON:-}"
    "$HOME/so101-sim/venv/bin/python3"
    "$HOME/so101-sim/venv/bin/python"
    "$(command -v python3 2>/dev/null || true)"
  )
  local p
  for p in "${candidates[@]}"; do
    [ -n "$p" ] || continue
    local extra_pythonpath
    extra_pythonpath="$(default_extra_pythonpath "$p")"
    local probe_pythonpath="$extra_pythonpath:$bridge_pkg:$moveit_arm_repo:$rebot_hw_repo:$dora_moveit2:$dora_moveit2/dora_moveit:$dora_moveit2/examples:$dora_moveit2/examples/move_group_demo:${PYTHONPATH:-}"
    if [ -x "$p" ] && PYTHONPATH="$probe_pythonpath" "$p" -c 'import dora, draccus, torch, uvicorn, octos_spec_bridge, moveit_arm_node, rebot_hw_node, dora_moveit, move_group_demo.config.rebot' >/dev/null 2>&1; then
      echo "$p"
      return 0
    fi
  done
  return 1
}

write_default_adora_manifest() {
  local manifest="$1"
  [ -f "$manifest" ] && return 0
  mkdir -p "$(dirname "$manifest")"
  cat > "$manifest" <<EOF
{
  "lerobot_class": "lerobot.robots.so_follower.SO101Follower",
  "robot_id": "adora",
  "port": "${ADORA_PORT:-${SO101_PORT:-/dev/ttyACM1}}",
  "use_degrees": true,
  "num_joints": 5,
  "arm_qpos_start": 7,
  "gripper_slots": 1,
  "motor_names": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
  "gripper_name": "gripper",
  "arm_home": [-0.11737818705720107, -1.4660765716752369, 0.2961305895691478, 1.4185115546978089, -0.02301533079552962],
  "signs": [1, 1, 1, 1, 1],
  "offsets": [0, 0, 0, 0, 0],
  "grip_open_w": 0.06,
  "grip_open_pct": 100.0,
  "grip_closed_pct": 0.0,
  "max_relative_target": 10.0,
  "hold_full_orientation": false
}
EOF
}

resolve_adora_dataflow() {
  local template="$BRIDGE_REPO/dataflows/adora-hw-bridge.yaml"
  [ -f "$template" ] || {
    echo "missing ADORA dataflow template: $template" >&2
    exit 1
  }

  local dora_moveit2
  dora_moveit2="$(find_dora_moveit2)" || {
    echo "DORA_MOVEIT2 is required; set DORA_MOVEIT2=/path/to/dora-moveit2" >&2
    exit 1
  }

  local default_venv_py="$RUN_DIR/venv-python"
  local venv_py="${ADORA_VENV_PYTHON:-${SO101_VENV_PYTHON:-}}"
  if [ "$venv_py" = "$default_venv_py" ]; then
    venv_py=""
  fi
  if [ -z "$venv_py" ]; then
    local py
    py="$(find_default_python)" || {
      echo "could not find python with dora, draccus, lerobot, and uvicorn; set ADORA_VENV_PYTHON=/path/to/python-or-wrapper" >&2
      exit 1
    }
    local extra_pythonpath="${ADORA_EXTRA_PYTHONPATH:-$(default_extra_pythonpath "$py")}"
    local moveit_arm_repo="$BRIDGE_REPO/../moveit-arm-dora-node"
    [ -d "$moveit_arm_repo/moveit_arm_node" ] || moveit_arm_repo="$HOME/.octos/skills/skills/moveit-arm-dora-node"
    local rebot_hw_repo="$BRIDGE_REPO/../rebot-hw-dora-node"
    [ -d "$rebot_hw_repo/rebot_hw_node" ] || rebot_hw_repo="$HOME/.octos/skills/skills/rebot-hw-dora-node"
    local bridge_pkg="$BRIDGE_REPO/bridge"
    [ -d "$bridge_pkg/octos_spec_bridge" ] || bridge_pkg="$HOME/.octos/skills/bridge"
    cat > "$default_venv_py" <<EOF
#!/usr/bin/env bash
export PYTHONPATH="$extra_pythonpath:$bridge_pkg:$moveit_arm_repo:$rebot_hw_repo:$dora_moveit2/dora_moveit:$dora_moveit2/examples/move_group_demo:\${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$extra_pythonpath:\${LD_LIBRARY_PATH:-}"
if [ "\$#" -eq 1 ]; then
  case "\$1" in
    "-m "*)
      _module="\${1#-m }"
      set -- -m "\$_module"
      ;;
  esac
fi
exec "$py" "\$@"
EOF
    chmod +x "$default_venv_py"
    venv_py="$default_venv_py"
  fi
  if ! "$venv_py" -c 'import dora, draccus, lerobot, torch, uvicorn, octos_spec_bridge, moveit_arm_node, rebot_hw_node, dora_moveit' >/dev/null 2>&1; then
    echo "ADORA python wrapper cannot import required modules: $venv_py" >&2
    echo "Set ADORA_VENV_PYTHON to a Python/wrapper that can import dora, draccus, lerobot, torch, uvicorn, octos_spec_bridge, moveit_arm_node, rebot_hw_node, and dora_moveit." >&2
    exit 1
  fi

  local manifest="${ADORA_ROBOT_MANIFEST:-$RUN_DIR/adora-hw-dora-manifest.json}"
  write_default_adora_manifest "$manifest"

  local resolved="$RUN_DIR/adora-hw-bridge.yml"
  sed -e "s|__VENV_PY__|$venv_py|g" \
      -e "s|__DORA_MOVEIT2__|$dora_moveit2|g" \
      -e "s|__ADORA_ROBOT_MANIFEST__|$manifest|g" \
      -e "s|__ADORA_ROBOT_ID__|${ADORA_ROBOT_ID:-adora-hw-001}|g" \
      -e "s|__ADORA_HW_TICK_MS__|${ADORA_HW_TICK_MS:-50}|g" \
      -e "s|__ADORA_EXEC_TICK_MS__|${ADORA_EXEC_TICK_MS:-80}|g" \
      -e "s|__ADORA_EXEC_INTERP_SPEED__|${ADORA_EXEC_INTERP_SPEED:-0.25}|g" \
      -e "s|__ADORA_PLANNER_TYPE__|${ADORA_PLANNER_TYPE:-simple}|g" \
      -e "s|__ADORA_IK_SOLVER_TYPE__|${ADORA_IK_SOLVER_TYPE:-de}|g" \
      -e "s|__ADORA_HEARTBEAT_TIMEOUT_MS__|${ADORA_HEARTBEAT_TIMEOUT_MS:-0}|g" \
      -e "s|__ADORA_HTTP_HOST__|${ADORA_HTTP_HOST:-127.0.0.1}|g" \
      -e "s|__ADORA_HTTP_PORT__|${ADORA_HTTP_PORT:-8768}|g" \
      -e "s|__ADORA_CMD_TIMEOUT_S__|${ADORA_CMD_TIMEOUT_S:-90}|g" \
      "$template" > "$resolved"
  DATAFLOW="$resolved"
}

resolve_adora_nano_hw_dataflow() {
  local template="$BRIDGE_REPO/dataflows/adora-nano-left-hw-bridge.yaml"
  [ -f "$template" ] || {
    echo "missing ADORA Nano hardware dataflow template: $template" >&2
    exit 1
  }

  local dora_moveit2
  dora_moveit2="$(find_dora_moveit2)" || {
    echo "DORA_MOVEIT2 is required; set DORA_MOVEIT2=/path/to/dora-moveit2" >&2
    exit 1
  }
  install_adora_nano_moveit_config "$dora_moveit2"

  local default_venv_py="$RUN_DIR/venv-python"
  local venv_py="${ADORA_NANO_VENV_PYTHON:-${ADORA_VENV_PYTHON:-${SO101_VENV_PYTHON:-}}}"
  if [ "$venv_py" = "$default_venv_py" ]; then
    venv_py=""
  fi
  if [ -z "$venv_py" ]; then
    local py
    py="$(find_default_python)" || {
      echo "could not find python with ADORA Nano bridge dependencies; set ADORA_NANO_VENV_PYTHON=/path/to/python-or-wrapper" >&2
      exit 1
    }
    local extra_pythonpath="${ADORA_NANO_EXTRA_PYTHONPATH:-$(default_extra_pythonpath "$py")}"
    local moveit_arm_repo="$BRIDGE_REPO/../moveit-arm-dora-node"
    [ -d "$moveit_arm_repo/moveit_arm_node" ] || moveit_arm_repo="$HOME/.octos/skills/skills/moveit-arm-dora-node"
    local rebot_hw_repo="$BRIDGE_REPO/../rebot-hw-dora-node"
    [ -d "$rebot_hw_repo/rebot_hw_node" ] || rebot_hw_repo="$HOME/.octos/skills/skills/rebot-hw-dora-node"
    local bridge_pkg="$BRIDGE_REPO/bridge"
    cat > "$default_venv_py" <<EOF
#!/usr/bin/env bash
export PYTHONPATH="$extra_pythonpath:$bridge_pkg:$moveit_arm_repo:$rebot_hw_repo:$dora_moveit2/dora_moveit:$dora_moveit2/examples/move_group_demo:\${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$extra_pythonpath:\${LD_LIBRARY_PATH:-}"
if [ "\$#" -eq 1 ]; then
  case "\$1" in
    "-m "*)
      _module="\${1#-m }"
      set -- -m "\$_module"
      ;;
  esac
fi
exec "$py" "\$@"
EOF
    chmod +x "$default_venv_py"
    venv_py="$default_venv_py"
  fi
  if ! "$venv_py" -c 'import dora, draccus, lerobot, torch, uvicorn, octos_spec_bridge, moveit_arm_node, rebot_hw_node, dora_moveit, move_group_demo.config.adora_nano_left' >/dev/null 2>&1; then
    echo "ADORA Nano python wrapper cannot import required modules: $venv_py" >&2
    echo "Set ADORA_NANO_VENV_PYTHON to a Python/wrapper with dora, lerobot, bridge, moveit_arm_node, rebot_hw_node, dora_moveit, and move_group_demo.config.adora_nano_left." >&2
    exit 1
  fi

  local manifest="${ADORA_NANO_ROBOT_MANIFEST:-$BRIDGE_REPO/configs/adora-nano-left-hw.json}"
  [ -f "$manifest" ] || {
    echo "missing ADORA Nano hardware manifest: $manifest" >&2
    exit 1
  }

  local resolved="$RUN_DIR/adora-nano-left-hw-bridge.yml"
  sed -e "s|__VENV_PY__|$venv_py|g" \
      -e "s|__DORA_MOVEIT2__|$dora_moveit2|g" \
      -e "s|__ADORA_NANO_ROBOT_MANIFEST__|$manifest|g" \
      -e "s|__ADORA_NANO_ROBOT_ID__|${ADORA_NANO_ROBOT_ID:-adora-nano-left-001}|g" \
      -e "s|__ADORA_NANO_HW_TICK_MS__|${ADORA_NANO_HW_TICK_MS:-50}|g" \
      -e "s|__ADORA_NANO_EXEC_TICK_MS__|${ADORA_NANO_EXEC_TICK_MS:-80}|g" \
      -e "s|__ADORA_NANO_EXEC_INTERP_SPEED__|${ADORA_NANO_EXEC_INTERP_SPEED:-0.25}|g" \
      -e "s|__ADORA_NANO_PLANNER_TYPE__|${ADORA_NANO_PLANNER_TYPE:-simple}|g" \
      -e "s|__ADORA_NANO_IK_SOLVER_TYPE__|${ADORA_NANO_IK_SOLVER_TYPE:-de}|g" \
      -e "s|__ADORA_NANO_HEARTBEAT_TIMEOUT_MS__|${ADORA_NANO_HEARTBEAT_TIMEOUT_MS:-0}|g" \
      -e "s|__ADORA_NANO_HTTP_HOST__|${ADORA_NANO_HTTP_HOST:-127.0.0.1}|g" \
      -e "s|__ADORA_NANO_HTTP_PORT__|${ADORA_NANO_HTTP_PORT:-8768}|g" \
      -e "s|__ADORA_NANO_CMD_TIMEOUT_S__|${ADORA_NANO_CMD_TIMEOUT_S:-90}|g" \
      "$template" > "$resolved"
  DATAFLOW="$resolved"
}

resolve_adora_nano_sim_dataflow() {
  local template="$BRIDGE_REPO/dataflows/adora-nano-left-sim-bridge.yaml"
  [ -f "$template" ] || {
    echo "missing ADORA Nano sim dataflow template: $template" >&2
    exit 1
  }
  [ -n "${ADORA_NANO_MJCF:-}" ] || {
    echo "ADORA Nano sim requires a MuJoCo MJCF model; set ADORA_NANO_MJCF=/path/to/adora_nano_left.xml" >&2
    echo "adora_nano.urdf is available, but dora-mujoco consumes MJCF, not URDF." >&2
    exit 1
  }
  [ -f "$ADORA_NANO_MJCF" ] || {
    echo "configured ADORA_NANO_MJCF does not exist: $ADORA_NANO_MJCF" >&2
    exit 1
  }

  local dora_moveit2
  dora_moveit2="$(find_dora_moveit2)" || {
    echo "DORA_MOVEIT2 is required; set DORA_MOVEIT2=/path/to/dora-moveit2" >&2
    exit 1
  }
  install_adora_nano_moveit_config "$dora_moveit2"

  local venv_py="${ADORA_NANO_VENV_PYTHON:-${ADORA_VENV_PYTHON:-${SO101_VENV_PYTHON:-$RUN_DIR/venv-python}}}"
  if [ ! -x "$venv_py" ]; then
    local py
    py="$(find_default_python)" || {
      echo "could not find python with ADORA Nano sim dependencies; set ADORA_NANO_VENV_PYTHON=/path/to/python-or-wrapper" >&2
      exit 1
    }
    local extra_pythonpath="${ADORA_NANO_EXTRA_PYTHONPATH:-$(default_extra_pythonpath "$py")}"
    local moveit_arm_repo="$BRIDGE_REPO/../moveit-arm-dora-node"
    [ -d "$moveit_arm_repo/moveit_arm_node" ] || moveit_arm_repo="$HOME/.octos/skills/skills/moveit-arm-dora-node"
    cat > "$venv_py" <<EOF
#!/usr/bin/env bash
export PYTHONPATH="$extra_pythonpath:$BRIDGE_REPO/bridge:$moveit_arm_repo:$dora_moveit2:$dora_moveit2/dora_moveit:$dora_moveit2/examples:$dora_moveit2/examples/move_group_demo:\${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$extra_pythonpath:\${LD_LIBRARY_PATH:-}"
exec "$py" "\$@"
EOF
    chmod +x "$venv_py"
  fi

  local skill_pack="${ADORA_NANO_MOVEIT_SKILL_PACK:-$BRIDGE_REPO/../moveit-arm-dora-node/skill_pack}"
  [ -d "$skill_pack" ] || skill_pack="$HOME/.octos/skills/skills/moveit-arm-dora-node/skill_pack"
  local resolved="$RUN_DIR/adora-nano-left-sim-bridge.yml"
  sed -e "s|__VENV_PY__|$venv_py|g" \
      -e "s|__DORA_MOVEIT2__|$dora_moveit2|g" \
      -e "s|__SKILL_PACK__|$skill_pack|g" \
      -e "s|__ADORA_NANO_MJCF__|$ADORA_NANO_MJCF|g" \
      -e "s|__ADORA_NANO_ROBOT_ID__|${ADORA_NANO_ROBOT_ID:-adora-nano-left-sim-001}|g" \
      -e "s|__ADORA_NANO_EXEC_TICK_MS__|${ADORA_NANO_EXEC_TICK_MS:-50}|g" \
      -e "s|__ADORA_NANO_PLANNER_TYPE__|${ADORA_NANO_PLANNER_TYPE:-simple}|g" \
      -e "s|__ADORA_NANO_IK_SOLVER_TYPE__|${ADORA_NANO_IK_SOLVER_TYPE:-de}|g" \
      -e "s|__ADORA_NANO_HEARTBEAT_TIMEOUT_MS__|${ADORA_NANO_HEARTBEAT_TIMEOUT_MS:-0}|g" \
      -e "s|__ADORA_NANO_HTTP_HOST__|${ADORA_NANO_HTTP_HOST:-127.0.0.1}|g" \
      -e "s|__ADORA_NANO_HTTP_PORT__|${ADORA_NANO_HTTP_PORT:-8768}|g" \
      -e "s|__ADORA_NANO_CMD_TIMEOUT_S__|${ADORA_NANO_CMD_TIMEOUT_S:-90}|g" \
      "$template" > "$resolved"
  DATAFLOW="$resolved"
}

find_rebot_hw_repo() {
  local candidates=(
    "${REBOT_HW_NODE:-}"
    "$BRIDGE_REPO/../rebot-hw-dora-node"
    "$HOME/.octos/skills/skills/rebot-hw-dora-node"
  )
  local d
  for d in "${candidates[@]}"; do
    [ -n "$d" ] || continue
    if [ -d "$d/rebot_hw_node" ] &&
       { [ -f "$d/dataflows/rebot-hw-mujoco-bridge.yaml" ] || [ -f "$d/manifests/so101-hw.json" ]; }; then
      cd "$d" && pwd
      return 0
    fi
  done
  return 1
}

sed_replacement_escape() {
  printf '%s' "$1" | sed 's/[&|\\]/\\&/g'
}

generate_rebot_hw_dataflow() {
  local template="$1"
  local output="$2"
  local rebot_hw_repo="$3"
  local dora_moveit2="$4"
  local venv_py="$5"
  local manifest="$6"
  local move_group_nodes="$dora_moveit2/examples/move_group_demo/move_group_demo/nodes"
  local venv_py_s manifest_s move_group_nodes_s dora_moveit2_s backend_s host_s port_s
  venv_py_s="$(sed_replacement_escape "$venv_py")"
  manifest_s="$(sed_replacement_escape "$manifest")"
  move_group_nodes_s="$(sed_replacement_escape "$move_group_nodes")"
  dora_moveit2_s="$(sed_replacement_escape "$dora_moveit2")"
  backend_s="$(sed_replacement_escape "${REBOT_ROBOT_BACKEND:-b601dm}")"
  host_s="$(sed_replacement_escape "${REBOT_HTTP_HOST:-127.0.0.1}")"
  port_s="$(sed_replacement_escape "${REBOT_HTTP_PORT:-8768}")"
  sed \
    -e "s|path: ./venv-python|path: $venv_py_s|g" \
    -e "s|ROBOT_BACKEND: b601dm|ROBOT_BACKEND: $backend_s|g" \
    -e "s|ROBOT_MANIFEST: ./manifests/rebot-hw.json|ROBOT_MANIFEST: $manifest_s|g" \
    -e "s|\${DM2}/examples/move_group_demo/nodes|$move_group_nodes_s|g" \
    -e "s|\${DM2}|$dora_moveit2_s|g" \
    -e "s|HTTP_HOST: \"127.0.0.1\"|HTTP_HOST: \"$host_s\"|g" \
    -e "s|HTTP_PORT: \"8768\"|HTTP_PORT: \"$port_s\"|g" \
    "$template" > "$output"
}

rebot_dataflow_value() {
  local key="$1"
  local dataflow="$2"
  awk -F: -v key="$key" '
	    $1 ~ "^[[:space:]]*" key "[[:space:]]*$" {
	      value=$0
	      sub("^[^:]*:[[:space:]]*", "", value)
	      sub("[[:space:]]+#.*$", "", value)
	      gsub("^[\"'\''[:space:]]+|[\"'\''[:space:]]+$", "", value)
	      print value
	      exit
    }
  ' "$dataflow"
}

rebot_effective_backend() {
  local backend="${REBOT_ROBOT_BACKEND:-}"
  if [ -z "$backend" ] && [ -f "${DATAFLOW:-}" ]; then
    backend="$(rebot_dataflow_value ROBOT_BACKEND "$DATAFLOW")"
  fi
  echo "${backend:-b601dm}"
}

rebot_backend_requires_motion_allow() {
  case "$1" in
    b601dm|rebot-hw)
      return 0
      ;;
    *)
      return 1
      ;;
  esac
}

rebot_effective_manifest() {
  local manifest="${REBOT_ROBOT_MANIFEST:-}"
  if [ -z "$manifest" ] && [ -f "${DATAFLOW:-}" ]; then
    manifest="$(rebot_dataflow_value ROBOT_MANIFEST "$DATAFLOW")"
    if [ -n "$manifest" ]; then
      case "$manifest" in
        /*) ;;
        *) manifest="$(cd "$(dirname "$DATAFLOW")" && pwd)/$manifest" ;;
      esac
    fi
  fi
  if [ -z "$manifest" ]; then
    local rebot_hw_repo
    rebot_hw_repo="$(find_rebot_hw_repo)" || {
      echo "rebot-hw-dora-node is required; set REBOT_HW_NODE=/path/to/rebot-hw-dora-node" >&2
      exit 1
    }
    manifest="$rebot_hw_repo/manifests/rebot-hw.json"
  fi
  echo "$manifest"
}

rebot_manifest_arm_cfg_path() {
  local manifest="$1"
  python3 - "$manifest" <<'PY'
import json
import sys
from pathlib import Path

path = Path(sys.argv[1])
try:
    data = json.loads(path.read_text())
except Exception as exc:
    print(f"invalid JSON in reBot manifest {path}: {exc}", file=sys.stderr)
    raise SystemExit(2)
value = data.get("arm_cfg_path", "")
if not isinstance(value, str):
    value = ""
print(value)
PY
}

rebot_arm_cfg_channel() {
  local hw_python="$1"
  local arm_cfg_path="$2"
  "$hw_python" - "$arm_cfg_path" <<'PY'
import sys
from pathlib import Path

import yaml

path = Path(sys.argv[1])
try:
    data = yaml.safe_load(path.read_text()) or {}
except Exception as exc:
    print(f"invalid YAML in reBot arm config {path}: {exc}", file=sys.stderr)
    raise SystemExit(2)
value = data.get("channel", "")
if not isinstance(value, str):
    value = ""
print(value)
PY
}

preflight_rebot_manifest_exists() {
  local manifest="$1"
  [ -f "$manifest" ] || {
    echo "missing reBot robot manifest: $manifest" >&2
    echo "Set REBOT_ROBOT_MANIFEST=/path/to/rebot-hw.json or provide $manifest." >&2
    exit 1
  }
}

preflight_rebot_hardware_start() {
  local backend
  backend="$(rebot_effective_backend)"
  if ! rebot_backend_requires_motion_allow "$backend"; then
    return 0
  fi

  [ "${REBOT_ALLOW_HARDWARE_MOTION:-}" = "1" ] || {
    echo "Refusing to start reBot hardware backend '$backend' without explicit motion approval." >&2
    echo "Set REBOT_ALLOW_HARDWARE_MOTION=1 only after the B601-DM area is safe and the manifest is configured." >&2
    exit 1
  }

  local manifest
  manifest="$(rebot_effective_manifest)"
  preflight_rebot_manifest_exists "$manifest"

  local arm_cfg_path
  if ! arm_cfg_path="$(rebot_manifest_arm_cfg_path "$manifest")"; then
    exit 1
  fi
  [ -n "$arm_cfg_path" ] || {
    echo "reBot manifest arm_cfg_path is required for hardware backend '$backend': $manifest" >&2
    exit 1
  }
  case "$arm_cfg_path" in
    /CHANGE_ME*)
      echo "reBot manifest arm_cfg_path is still a placeholder: $arm_cfg_path" >&2
      echo "Update $manifest before starting hardware." >&2
      exit 1
      ;;
  esac
  case "$arm_cfg_path" in
    /*) ;;
    *) arm_cfg_path="$(cd "$(dirname "$manifest")" && pwd)/$arm_cfg_path" ;;
  esac
  [ -f "$arm_cfg_path" ] || {
    echo "reBot manifest arm_cfg_path target does not exist: $arm_cfg_path" >&2
    echo "Update arm_cfg_path in $manifest before starting hardware." >&2
    exit 1
  }

  local hw_python="${REBOT_RESOLVED_VENV_PY:-${VENV_PY:-${REBOT_VENV_PYTHON:-}}}"
  [ -n "$hw_python" ] || hw_python="${PYTHON:-python3}"
  local channel
  if ! channel="$(rebot_arm_cfg_channel "$hw_python" "$arm_cfg_path")"; then
    exit 1
  fi
  case "$channel" in
    /dev/*)
      [ -e "$channel" ] || {
        echo "reBot arm config channel does not exist: $channel" >&2
        echo "Update channel in $arm_cfg_path or connect the B601-DM USB2CAN adapter before starting hardware." >&2
        exit 1
      }
      ;;
  esac
  if ! "$hw_python" -c 'import reBotArm_control_py.actuator' >/dev/null 2>&1; then
    echo "reBot hardware SDK is not importable from $hw_python: reBotArm_control_py.actuator" >&2
    echo "Install reBotArm_control_py in the selected Python environment before starting B601-DM hardware." >&2
    exit 1
  fi
}

resolve_rebot_hw_dataflow() {
  local rebot_hw_repo
  rebot_hw_repo="$(find_rebot_hw_repo)" || {
    echo "rebot-hw-dora-node is required; set REBOT_HW_NODE=/path/to/rebot-hw-dora-node" >&2
    exit 1
  }
  [ -f "$rebot_hw_repo/dataflows/rebot-hw-mujoco-bridge.yaml" ] || {
    echo "missing reBot hardware dataflow template: $rebot_hw_repo/dataflows/rebot-hw-mujoco-bridge.yaml" >&2
    exit 1
  }

  local dora_moveit2
  dora_moveit2="$(find_dora_moveit2)" || {
    echo "DORA_MOVEIT2 is required; set DORA_MOVEIT2=/path/to/dora-moveit2" >&2
    exit 1
  }
  [ -d "$dora_moveit2/examples/move_group_demo/move_group_demo/nodes" ] || {
    echo "missing dora-moveit2 move_group_demo nodes: $dora_moveit2/examples/move_group_demo/move_group_demo/nodes" >&2
    exit 1
  }

  local venv_py="${REBOT_VENV_PYTHON:-${ADORA_VENV_PYTHON:-${SO101_VENV_PYTHON:-$RUN_DIR/venv-python}}}"
  if [ ! -x "$venv_py" ]; then
    local py
    local moveit_arm_repo="$BRIDGE_REPO/../moveit-arm-dora-node"
    [ -d "$moveit_arm_repo/moveit_arm_node" ] || moveit_arm_repo="$HOME/.octos/skills/skills/moveit-arm-dora-node"
    py="$(find_rebot_python "$dora_moveit2" "$rebot_hw_repo" "$moveit_arm_repo")" || {
      echo "could not find python with reBot B601-DM bridge dependencies; set REBOT_VENV_PYTHON=/path/to/python-or-wrapper" >&2
      exit 1
    }
    local extra_pythonpath="${REBOT_EXTRA_PYTHONPATH:-$(default_extra_pythonpath "$py")}"
    cat > "$venv_py" <<EOF
#!/usr/bin/env bash
export PYTHONPATH="$extra_pythonpath:$BRIDGE_REPO/bridge:$moveit_arm_repo:$rebot_hw_repo:$dora_moveit2:$dora_moveit2/dora_moveit:$dora_moveit2/examples:$dora_moveit2/examples/move_group_demo:\${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$extra_pythonpath:\${LD_LIBRARY_PATH:-}"
if [ "\$#" -eq 1 ]; then
  case "\$1" in
    "-m "*)
      _module="\${1#-m }"
      set -- -m "\$_module"
      ;;
  esac
fi
exec "$py" "\$@"
EOF
    chmod +x "$venv_py"
  fi
  if ! "$venv_py" -c 'import dora, draccus, torch, uvicorn, octos_spec_bridge, moveit_arm_node, rebot_hw_node, dora_moveit, move_group_demo.config.rebot' >/dev/null 2>&1; then
    echo "reBot B601-DM python wrapper cannot import required modules: $venv_py" >&2
    echo "Set REBOT_VENV_PYTHON to a Python/wrapper that can import dora, draccus, torch, uvicorn, octos_spec_bridge, moveit_arm_node, rebot_hw_node, dora_moveit, and move_group_demo.config.rebot." >&2
    exit 1
  fi
  REBOT_RESOLVED_VENV_PY="$venv_py"

  local manifest="${REBOT_ROBOT_MANIFEST:-$rebot_hw_repo/manifests/rebot-hw.json}"
  preflight_rebot_manifest_exists "$manifest"
  local resolved="$RUN_DIR/rebot-hw-bridge.yml"
  generate_rebot_hw_dataflow \
    "$rebot_hw_repo/dataflows/rebot-hw-mujoco-bridge.yaml" \
    "$resolved" \
    "$rebot_hw_repo" \
    "$dora_moveit2" \
    "$venv_py" \
    "$manifest"
  DATAFLOW="$resolved"
}

resolve_so101_dataflow() {
  local template="$BRIDGE_REPO/dataflows/so101-hw-bridge.yaml"
  [ -f "$template" ] || {
    echo "missing SO101 dataflow template: $template" >&2
    exit 1
  }

  local dora_moveit2
  dora_moveit2="$(find_dora_moveit2)" || {
    echo "DORA_MOVEIT2 is required; set DORA_MOVEIT2=/path/to/dora-moveit2" >&2
    exit 1
  }
  local rebot_hw_repo
  rebot_hw_repo="$(find_rebot_hw_repo)" || {
    echo "rebot-hw-dora-node is required; set REBOT_HW_NODE=/path/to/rebot-hw-dora-node" >&2
    exit 1
  }

  local venv_py="${SO101_VENV_PYTHON:-${ADORA_VENV_PYTHON:-$RUN_DIR/venv-python}}"
  if [ ! -x "$venv_py" ]; then
    local py
    py="$(find_default_python)" || {
      echo "could not find python with SO101 bridge dependencies; set SO101_VENV_PYTHON=/path/to/python-or-wrapper" >&2
      exit 1
    }
    local extra_pythonpath="${SO101_EXTRA_PYTHONPATH:-$(default_extra_pythonpath "$py")}"
    local moveit_arm_repo="$BRIDGE_REPO/../moveit-arm-dora-node"
    [ -d "$moveit_arm_repo/moveit_arm_node" ] || moveit_arm_repo="$HOME/.octos/skills/skills/moveit-arm-dora-node"
    cat > "$venv_py" <<EOF
#!/usr/bin/env bash
export PYTHONPATH="$extra_pythonpath:$BRIDGE_REPO/bridge:$moveit_arm_repo:$rebot_hw_repo:$dora_moveit2:$dora_moveit2/examples:$dora_moveit2/examples/move_group_demo:\${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$extra_pythonpath:\${LD_LIBRARY_PATH:-}"
if [ "\$#" -eq 1 ]; then
  case "\$1" in
    "-m "*)
      _module="\${1#-m }"
      set -- -m "\$_module"
      ;;
  esac
fi
exec "$py" "\$@"
EOF
    chmod +x "$venv_py"
  fi

  local resolved="$RUN_DIR/so101-hw-bridge.yml"
  sed -e "s|path: ./venv-python|path: $venv_py|g" \
      -e "s|\${DORA_MOVEIT2}|$dora_moveit2|g" \
      -e "s|\${REBOT_HW_NODE}|$rebot_hw_repo|g" \
      "$template" > "$resolved"
  DATAFLOW="$resolved"
}

resolve_so101_114_dataflow() {
  local template="$BRIDGE_REPO/dataflows/SO101_1.14x-hw-bridge.yaml"
  [ -f "$template" ] || {
    echo "missing SO101_1.14x dataflow template: $template" >&2
    exit 1
  }

  local dora_moveit2
  dora_moveit2="$(find_dora_moveit2)" || {
    echo "DORA_MOVEIT2 is required; set DORA_MOVEIT2=/path/to/dora-moveit2" >&2
    exit 1
  }
  local rebot_hw_repo
  rebot_hw_repo="$(find_rebot_hw_repo)" || {
    echo "rebot-hw-dora-node is required; set REBOT_HW_NODE=/path/to/rebot-hw-dora-node" >&2
    exit 1
  }

  local venv_py="${SO101_VENV_PYTHON:-${ADORA_VENV_PYTHON:-$RUN_DIR/venv-python}}"
  if [ ! -x "$venv_py" ]; then
    local py
    py="$(find_default_python)" || {
      echo "could not find SO101_1.14x bridge dependencies; set SO101_VENV_PYTHON=/path/to/python-or-wrapper" >&2
      exit 1
    }
    local extra_pythonpath="${SO101_EXTRA_PYTHONPATH:-$(default_extra_pythonpath "$py")}"
    local moveit_arm_repo="$BRIDGE_REPO/../moveit-arm-dora-node"
    [ -d "$moveit_arm_repo/moveit_arm_node" ] || moveit_arm_repo="$HOME/.octos/skills/skills/moveit-arm-dora-node"
    cat > "$venv_py" <<EOF
#!/usr/bin/env bash
export PYTHONPATH="$extra_pythonpath:$BRIDGE_REPO/bridge:$moveit_arm_repo:$rebot_hw_repo:$dora_moveit2:$dora_moveit2/examples:$dora_moveit2/examples/move_group_demo:\${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$extra_pythonpath:\${LD_LIBRARY_PATH:-}"
if [ "\$#" -eq 1 ]; then
  case "\$1" in
    "-m "*)
      _module="\${1#-m }"
      set -- -m "\$_module"
      ;;
  esac
fi
exec "$py" "\$@"
EOF
    chmod +x "$venv_py"
  fi

  local resolved="$RUN_DIR/SO101_1.14x-hw-bridge.yml"
  sed -e "s|path: ./venv-python|path: $venv_py|g" \
      -e "s|\${DORA_MOVEIT2}|$dora_moveit2|g" \
      -e "s|\${REBOT_HW_NODE}|$rebot_hw_repo|g" \
      "$template" > "$resolved"
  DATAFLOW="$resolved"
}

resolve_so101_114_sim_dataflow() {
  local template="$BRIDGE_REPO/dataflows/SO101_1.14x-sim-bridge.yaml"
  [ -f "$template" ] || {
    echo "missing SO101_1.14x sim dataflow template: $template" >&2
    exit 1
  }

  local dora_moveit2
  dora_moveit2="$(find_dora_moveit2)" || {
    echo "DORA_MOVEIT2 is required; set DORA_MOVEIT2=/path/to/dora-moveit2" >&2
    exit 1
  }

  local venv_py="${SO101_VENV_PYTHON:-${ADORA_VENV_PYTHON:-$RUN_DIR/venv-python}}"
  if [ ! -x "$venv_py" ]; then
    local py
    py="$(find_default_python)" || {
      echo "could not find python with SO101_1.14x sim dependencies; set SO101_VENV_PYTHON=/path/to/python-or-wrapper" >&2
      exit 1
    }
    local extra_pythonpath="${SO101_EXTRA_PYTHONPATH:-$(default_extra_pythonpath "$py")}"
    local moveit_arm_repo="$BRIDGE_REPO/../moveit-arm-dora-node"
    [ -d "$moveit_arm_repo/moveit_arm_node" ] || moveit_arm_repo="$HOME/.octos/skills/skills/moveit-arm-dora-node"
    cat > "$venv_py" <<EOF
#!/usr/bin/env bash
export PYTHONPATH="$extra_pythonpath:$BRIDGE_REPO/bridge:$moveit_arm_repo:$dora_moveit2:$dora_moveit2/dora_moveit:$dora_moveit2/examples:$dora_moveit2/examples/move_group_demo:\${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$extra_pythonpath:\${LD_LIBRARY_PATH:-}"
if [ "\$#" -eq 1 ]; then
  case "\$1" in
    "-m "*)
      _module="\${1#-m }"
      set -- -m "\$_module"
      ;;
  esac
fi
exec "$py" "\$@"
EOF
    chmod +x "$venv_py"
  fi

  local skill_pack="${SO101_MOVEIT_SKILL_PACK:-$BRIDGE_REPO/../moveit-arm-dora-node/skill_pack}"
  [ -d "$skill_pack" ] || skill_pack="$HOME/.octos/skills/skills/moveit-arm-dora-node/skill_pack"
  local resolved="$RUN_DIR/SO101_1.14x-sim-bridge.yml"
  sed -e "s|path: ./venv-python|path: $venv_py|g" \
      -e "s|\${DORA_MOVEIT2}|$dora_moveit2|g" \
      -e "s|\${SKILL_PACK}|$skill_pack|g" \
      "$template" > "$resolved"
  DATAFLOW="$resolved"
}

if [ "${OCTOS_ROBOT:-}" = "so101" ] && [ -z "${SO101_BRIDGE_MODE:-}" ] && [ -z "${ADORA_BRIDGE_MODE:-}" ]; then
  SO101_BRIDGE_MODE=so101-hw
fi
if [ "${OCTOS_ROBOT:-}" = "SO101_1.14x" ] && [ -z "${SO101_BRIDGE_MODE:-}" ] && [ -z "${ADORA_BRIDGE_MODE:-}" ]; then
  SO101_BRIDGE_MODE=SO101_1.14x-hw
fi
if [ "${OCTOS_ROBOT:-}" = "SO101_1.14x" ] && [ -z "${SO101_DORA_NAME:-}" ]; then
  case "${SO101_BRIDGE_MODE:-}" in
    sim|mujoco|SO101_1.14x-sim|SO101_1.14x-mujoco)
      SO101_DORA_NAME=SO101_1.14x-sim
      ;;
    *)
      SO101_DORA_NAME=SO101_1.14x
      ;;
  esac
fi
if [ "${OCTOS_ROBOT:-}" = "adora_nano" ] && [ -z "${ADORA_BRIDGE_MODE:-}" ] && [ -z "${SO101_BRIDGE_MODE:-}" ]; then
  ADORA_BRIDGE_MODE=adora_nano_hw
fi
if [ "${OCTOS_ROBOT:-}" = "rebot" ] && [ -z "${REBOT_BRIDGE_MODE:-}" ]; then
  REBOT_BRIDGE_MODE=rebot_hw
fi

MODE="${REBOT_BRIDGE_MODE:-${ADORA_BRIDGE_MODE:-${SO101_BRIDGE_MODE:-hw}}}"
BRIDGE_LABEL="ADORA"
case "$MODE" in
  rebot_hw|rebot-hw)
    BRIDGE_LABEL="reBot B601-DM"
    ;;
  so101|so101-hw)
    BRIDGE_LABEL="SO101"
    ;;
  SO101_1.14x|SO101_1.14x-hw|SO101_1.14x-sim|SO101_1.14x-mujoco)
    BRIDGE_LABEL="SO101_1.14x"
    ;;
  adora_nano|adora-nano|adora_nano_hw|adora-nano-hw|adora_nano_sim|adora-nano-sim)
    BRIDGE_LABEL="ADORA Nano"
    ;;
esac
DATAFLOW="${REBOT_DORA_DATAFLOW:-${ADORA_NANO_DORA_DATAFLOW:-${ADORA_DORA_DATAFLOW:-${SO101_DORA_DATAFLOW:-}}}}"
DEFAULT_ADORA_DATAFLOW="$RUN_DIR/adora-hw-bridge.yml"
GENERATED_ADORA_DATAFLOW=0
if [ "$DATAFLOW" = "$DEFAULT_ADORA_DATAFLOW" ]; then
  DATAFLOW=""
elif [ -n "$DATAFLOW" ] && [ ! -f "$DATAFLOW" ]; then
  case "$DATAFLOW" in
    *)
      echo "configured dataflow does not exist: $DATAFLOW" >&2
      echo "unset ADORA_DORA_DATAFLOW/SO101_DORA_DATAFLOW, or point it at an existing resolved YAML" >&2
      exit 1
      ;;
  esac
fi

if [ -z "$DATAFLOW" ]; then
  case "$MODE" in
    rebot_hw|rebot-hw)
      resolve_rebot_hw_dataflow
      GENERATED_ADORA_DATAFLOW=1
      ;;
    so101|so101-hw)
      resolve_so101_dataflow
      GENERATED_ADORA_DATAFLOW=1
      ;;
    SO101_1.14x|SO101_1.14x-hw)
      resolve_so101_114_dataflow
      GENERATED_ADORA_DATAFLOW=1
      ;;
    SO101_1.14x-sim|SO101_1.14x-mujoco)
      resolve_so101_114_sim_dataflow
      GENERATED_ADORA_DATAFLOW=1
      ;;
    hw|hardware|adora|adora-hw)
      resolve_adora_dataflow
      GENERATED_ADORA_DATAFLOW=1
      ;;
    adora_nano|adora-nano|adora_nano_hw|adora-nano-hw)
      resolve_adora_nano_hw_dataflow
      GENERATED_ADORA_DATAFLOW=1
      ;;
    adora_nano_sim|adora-nano-sim)
      resolve_adora_nano_sim_dataflow
      GENERATED_ADORA_DATAFLOW=1
      ;;
    sim|mujoco)
      if [ "${OCTOS_ROBOT:-}" = "SO101_1.14x" ]; then
        resolve_so101_114_sim_dataflow
        GENERATED_ADORA_DATAFLOW=1
      elif [ -f "$BRIDGE_REPO/so101-mujoco-bridge-ballstate.yaml" ]; then
        DATAFLOW="$BRIDGE_REPO/so101-mujoco-bridge-ballstate.yaml"
      elif [ -f "$BRIDGE_REPO/so101-mujoco-bridge-resolved.yaml" ]; then
        DATAFLOW="$BRIDGE_REPO/so101-mujoco-bridge-resolved.yaml"
      else
        DATAFLOW="$BRIDGE_REPO/dataflows/so101-mujoco-bridge.yaml"
      fi
      ;;
    *)
      echo "unknown bridge mode=$MODE; expected hw, sim, so101-hw, adora_nano_hw, or rebot_hw" >&2
      exit 1
      ;;
  esac
fi

if [ "$GENERATED_ADORA_DATAFLOW" != "1" ]; then
  case "$MODE" in
    rebot_hw|rebot-hw)
      VENV_PY="${REBOT_VENV_PYTHON:-${ADORA_VENV_PYTHON:-${SO101_VENV_PYTHON:-}}}"
      ;;
    *)
      VENV_PY="${ADORA_VENV_PYTHON:-${SO101_VENV_PYTHON:-}}"
      ;;
  esac
  if [ -z "$VENV_PY" ]; then
    if [ -x "$BRIDGE_REPO/venv-python" ]; then
      VENV_PY="$BRIDGE_REPO/venv-python"
    else
      PY="${PYTHON:-python3}"
      cat > "$RUN_DIR/venv-python" <<EOF
#!/usr/bin/env bash
exec "$("$PY" -c 'import sys; print(sys.executable)')" "\$@"
EOF
      chmod +x "$RUN_DIR/venv-python"
      VENV_PY="$RUN_DIR/venv-python"
    fi
  fi

  if grep -q 'path: ./venv-python' "$DATAFLOW"; then
    RESOLVED="$RUN_DIR/$(basename "$DATAFLOW")"
    VENV_PY_S="$(sed_replacement_escape "$VENV_PY")"
    sed "s|path: ./venv-python|path: $VENV_PY_S|g" "$DATAFLOW" > "$RESOLVED"
    DATAFLOW="$RESOLVED"
  fi
fi

COORD_PORT="${REBOT_DORA_DAEMON_PORT:-${ADORA_NANO_DORA_DAEMON_PORT:-${ADORA_DORA_DAEMON_PORT:-${SO101_DORA_DAEMON_PORT:-6113}}}}"
CONTROL_PORT="${REBOT_DORA_CONTROL_PORT:-${ADORA_NANO_DORA_CONTROL_PORT:-${ADORA_DORA_CONTROL_PORT:-${SO101_DORA_CONTROL_PORT:-6112}}}}"
DAEMON_LISTEN_PORT="${REBOT_DORA_LISTEN_PORT:-${ADORA_NANO_DORA_LISTEN_PORT:-${ADORA_DORA_LISTEN_PORT:-${SO101_DORA_LISTEN_PORT:-6114}}}}"
NAME="${REBOT_DORA_NAME:-${ADORA_NANO_DORA_NAME:-${ADORA_DORA_NAME:-${SO101_DORA_NAME:-Adora-RGB-pick}}}}"
BRIDGE_HTTP_HOST="${REBOT_HTTP_HOST:-${ADORA_NANO_HTTP_HOST:-${ADORA_HTTP_HOST:-127.0.0.1}}}"
BRIDGE_HTTP_PORT="${REBOT_HTTP_PORT:-${ADORA_NANO_HTTP_PORT:-${ADORA_HTTP_PORT:-8768}}}"

if [ "${REBOT_GENERATE_ONLY:-}" = "1" ]; then
  echo "$DATAFLOW"
  exit 0
fi

case "$MODE" in
  rebot_hw|rebot-hw)
    preflight_rebot_hardware_start
    ;;
esac

if ! dora list --coordinator-port "$CONTROL_PORT" >/dev/null 2>&1; then
  setsid bash -c 'exec "$@"' _ dora coordinator --port "$CONTROL_PORT" --store "redb:$RUN_DIR/coordinator.redb" \
    </dev/null > "$RUN_DIR/coordinator.log" 2>&1 &
  echo "$!" > "$RUN_DIR/coordinator.pid"
  sleep 2
  setsid bash -c 'exec "$@"' _ dora daemon --coordinator-addr 127.0.0.1 --coordinator-port "$CONTROL_PORT" \
    --local-listen-port "$DAEMON_LISTEN_PORT" --allow-shell-nodes </dev/null > "$RUN_DIR/daemon.log" 2>&1 &
  echo "$!" > "$RUN_DIR/daemon.pid"
  sleep 3
fi

pid_file_alive() {
  local f="$1"
  [ -f "$f" ] || return 0
  local pid
  pid="$(cat "$f" 2>/dev/null || true)"
  [ -n "$pid" ] && kill -0 "$pid" >/dev/null 2>&1
}

control_plane_alive() {
  pid_file_alive "$RUN_DIR/coordinator.pid" && pid_file_alive "$RUN_DIR/daemon.pid"
}

bridge_state_fresh() {
  ADORA_HTTP_HOST="$BRIDGE_HTTP_HOST" ADORA_HTTP_PORT="$BRIDGE_HTTP_PORT" python3 - "$RUN_DIR" <<'PY'
import json
import os
import sys
import urllib.request

try:
    host = os.environ.get("ADORA_HTTP_HOST", "127.0.0.1")
    port = os.environ.get("ADORA_HTTP_PORT", "8768")
    req = urllib.request.Request(
        f"http://{host}:{port}/tools/get_state",
        data=b'{"args":{}}',
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=2) as resp:
        payload = json.loads(resp.read().decode())
    data = payload.get("data", {})
    if data.get("stale"):
        raise SystemExit(1)
    if not data.get("stream"):
        raise SystemExit(1)
except Exception:
    raise SystemExit(1)
PY
}

START_OUT="$RUN_DIR/start.out"
if ! dora start "$DATAFLOW" --name "$NAME" --detach --coordinator-port "$CONTROL_PORT" > "$START_OUT" 2>&1; then
  if grep -q "already a running dataflow with name" "$START_OUT"; then
    dora stop --name "$NAME" --coordinator-port "$CONTROL_PORT" --force >/dev/null 2>&1 || true
    if dora list --coordinator-port "$CONTROL_PORT" --name "$NAME" 2>/dev/null | awk 'NR > 1 {found=1} END {exit found ? 0 : 1}'; then
      dora destroy --coordinator-port "$CONTROL_PORT" >/dev/null 2>&1 || true
    fi
    sleep 1
    if dora start "$DATAFLOW" --name "$NAME" --detach --coordinator-port "$CONTROL_PORT" > "$START_OUT" 2>&1; then
      :
    else
      echo "dora start failed; output:" >&2
      cat "$START_OUT" >&2
      echo "coordinator log:" >&2
      cat "$RUN_DIR/coordinator.log" >&2 2>/dev/null || true
      echo "daemon log:" >&2
      cat "$RUN_DIR/daemon.log" >&2 2>/dev/null || true
      "$SKILL_DIR/stop_bridge.sh" >/dev/null 2>&1 || true
      exit 1
    fi
  else
  echo "dora start failed; output:" >&2
  cat "$START_OUT" >&2
  echo "coordinator log:" >&2
  cat "$RUN_DIR/coordinator.log" >&2 2>/dev/null || true
  echo "daemon log:" >&2
  cat "$RUN_DIR/daemon.log" >&2 2>/dev/null || true
  "$SKILL_DIR/stop_bridge.sh" >/dev/null 2>&1 || true
  exit 1
  fi
fi
UUID="$(awk '/dataflow started:/ {print $3}' "$START_OUT" | tail -1)"
if [ -n "$UUID" ]; then
  echo "$UUID" > "$RUN_DIR/dataflow.uuid"
fi
ps -eo pid=,args= | awk '
  /octos_spec_bridge|moveit_arm_node|rebot_hw_node\.node|planning_scene\.py|planner\.py|ik_solver\.py|trajectory_executor\.py/ &&
  !/awk/ {print $1}
' > "$RUN_DIR/node.pids"

for _ in $(seq 1 60); do
  if control_plane_alive &&
     curl -fsS -m 2 "http://$BRIDGE_HTTP_HOST:$BRIDGE_HTTP_PORT/healthz" >/dev/null 2>&1 &&
     bridge_state_fresh; then
    ps -eo pid=,args= | awk '
      /octos_spec_bridge|moveit_arm_node|rebot_hw_node\.node|planning_scene\.py|planner\.py|ik_solver\.py|trajectory_executor\.py/ &&
      !/awk/ {print $1}
    ' > "$RUN_DIR/node.pids"
    echo "$BRIDGE_LABEL bridge ready at http://$BRIDGE_HTTP_HOST:$BRIDGE_HTTP_PORT (name=$NAME)"
    exit 0
  fi
  sleep 1
done

echo "bridge did not become ready; dora start output:" >&2
cat "$START_OUT" >&2
echo "health check output:" >&2
curl -fsS -m 2 "http://$BRIDGE_HTTP_HOST:$BRIDGE_HTTP_PORT/healthz" >&2 2>/dev/null || echo "healthz unreachable" >&2
echo "state check output:" >&2
curl -fsS -m 2 -X POST "http://$BRIDGE_HTTP_HOST:$BRIDGE_HTTP_PORT/tools/get_state" \
  -H 'Content-Type: application/json' -d '{"args":{}}' >&2 2>/dev/null || echo "get_state unreachable" >&2
echo "matching processes:" >&2
ps -eo pid=,args= | awk '
  /dora coordinator|dora daemon|octos_spec_bridge|moveit_arm_node|rebot_hw_node\.node|planning_scene\.py|planner\.py|ik_solver\.py|trajectory_executor\.py/ &&
  !/awk/ {print}
' >&2 || true
"$SKILL_DIR/stop_bridge.sh" >/dev/null 2>&1 || true
exit 1
