#!/usr/bin/env bash
# ============================================================================
#  octos LLM agent client for SO101_1.14x hardware.
#
#  This is a hardware client entry, not a dataflow generator. The only supported
#  dataflow entry is octos-dora-bridge/scripts/start_bridge.sh with
#  OCTOS_ROBOT=SO101_1.14x, so the SO101_1.14x path stays first-class and shares
#  the same bridge lifecycle as the base SO101 hardware path.
#
#  BRIDGE_ONLY=1 starts/checks the SO101_1.14x bridge and exits without motion.
#  For pick/place, provide a real object-state HTTP endpoint with BALL_URL or
#  SO101_114_OBJECT_URL after hand-eye/perception calibration is installed.
# ============================================================================
set -uo pipefail
export DISPLAY="${DISPLAY:-:0}"
export PATH="$HOME/.conda/envs/gosim/bin:$HOME/.conda/envs/adora/bin:$HOME/.cargo/bin:$PATH"

PY=/home/HwHiAiUser/octos-deploy/octos-dora-bridge/.adora-hw-run/venv-python
ROOT=/home/HwHiAiUser/octos-deploy
BRIDGE=$ROOT/octos-dora-bridge
SKILL=$ROOT/moveit-arm-dora-node/skill_pack
MANIFEST="${ROBOT_MANIFEST:-$SKILL/manifests/SO101_1.14x.json}"
URL=http://127.0.0.1:8768
BALL="${BALL_URL:-${SO101_114_OBJECT_URL:-}}"
MODEL=/home/HwHiAiUser/octos-deploy/dora-moveit2/examples/move_group_demo/models/so101_pickplace_hw_scaled_114.xml
OLLAMA_BASE="${OLLAMA_BASE:-http://127.0.0.1:11434/v1}"
OLLAMA_MODEL="${OLLAMA_MODEL:-qwen3:8b}"
LOG=/tmp/SO101_1.14x-bridge.log
SENTENCE="${*:-Pick up the red cube and place it on the green plate}"
DRIVER="${DRIVER:-agent}"
BRIDGE_ONLY="${BRIDGE_ONLY:-0}"

die() { echo "[so101-agent] ERROR: $*" >&2; exit 1; }

echo "[so101-agent] preflight checks…"
[ -d "$BRIDGE" ]   || die "bridge repo not found: $BRIDGE"
[ -f "$MODEL" ]    || die "kinematics model not found: $MODEL"
[ -f "$MANIFEST" ] || die "manifest not found: $MANIFEST"
[ -x "$BRIDGE/scripts/start_bridge.sh" ] || die "start_bridge.sh not found/executable: $BRIDGE/scripts/start_bridge.sh"

if [ "$BRIDGE_ONLY" != "1" ] && [ -z "$BALL" ]; then
  die "no object-state URL configured; set BALL_URL or SO101_114_OBJECT_URL after perception/hand-eye calibration, or use BRIDGE_ONLY=1"
fi

echo "[so101-agent] preflight OK (model, manifest, bridge)"

if ! curl -fsS -m2 "$URL/healthz" >/dev/null 2>&1; then
  echo "[so101-agent] starting SO101_1.14x bridge via start_bridge.sh (log: $LOG)…"
  (cd "$BRIDGE" && OCTOS_ROBOT=SO101_1.14x ./scripts/start_bridge.sh > "$LOG" 2>&1) &
fi

echo "[so101-agent] waiting for bridge (up to 60s)…"
bridge_ok=0
for _ in $(seq 1 60); do
  curl -fsS -m2 "$URL/healthz" >/dev/null 2>&1 && { bridge_ok=1; break; }
  sleep 1
done
[ "$bridge_ok" = 1 ] || die "bridge /healthz never came up — see $LOG (tail: $(tail -3 "$LOG"))"

if [ "$BRIDGE_ONLY" = "1" ]; then
  echo "[so101-agent] bridge ready at $URL; no motion requested."
  exit 0
fi

[ -x "$PY" ] || die "bridge python wrapper not found after bridge start: $PY"

if [ "$DRIVER" = "agent" ]; then
  curl -fsS -m4 "${OLLAMA_BASE%/v1}/api/tags" >/dev/null 2>&1 \
    || die "Ollama not reachable at $OLLAMA_BASE (start it: 'ollama serve')"
  curl -fsS -m4 "${OLLAMA_BASE%/v1}/api/tags" 2>/dev/null | grep -q "$OLLAMA_MODEL" \
    || die "Ollama model '$OLLAMA_MODEL' not pulled (run: 'ollama pull $OLLAMA_MODEL')"
  OCTOS_PY_DIR="${OCTOS_PY_DIR:-$ROOT}" "$PY" - <<'PYCHK' || die "python deps missing (need openai + octos_py)"
import os, sys
sys.path.insert(0, os.environ.get("OCTOS_PY_DIR"))
import openai            # noqa
import octos_py.agent    # noqa
PYCHK
fi

echo "[so101-agent] checking object-state endpoint: $BALL"
curl -fsS -m2 "$BALL" >/dev/null 2>&1 \
  || die "object-state endpoint is not reachable: $BALL"

echo
if [ "$DRIVER" = "agent" ]; then
  echo "[so101-agent] >>> handing this sentence to the octos agent ($OLLAMA_MODEL):"
  echo "[so101-agent] >>> \"$SENTENCE\""
  CMD=("$PY" "$SKILL/arm_agent.py" "$SENTENCE")
else
  echo "[so101-agent] >>> running deterministic skill-level pick-and-place (no LLM)"
  CMD=("$PY" "$SKILL/skill_pickplace.py")
fi
echo
ARM_BRIDGE_URL="$URL" BALL_URL="$BALL" MODEL_NAME="$MODEL" ROBOT_MANIFEST="$MANIFEST" \
  OCTOS_PY_DIR="${OCTOS_PY_DIR:-$ROOT}" \
  OLLAMA_BASE="$OLLAMA_BASE" OLLAMA_MODEL="$OLLAMA_MODEL" \
  "${CMD[@]}"
