#!/usr/bin/env bash
set -euo pipefail

BRIDGE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export PATH="/home/HwHiAiUser/.conda/envs/gosim/bin:${PATH:-}"
export OCTOS_ROBOT=SO101_1.14x
export SO101_BRIDGE_MODE=SO101_1.14x-hw
export SO101_DORA_NAME=SO101_1.14x

exec "$BRIDGE_DIR/start_bridge.sh"
