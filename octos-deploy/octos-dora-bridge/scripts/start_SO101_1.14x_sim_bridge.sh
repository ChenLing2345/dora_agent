#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export OCTOS_ROBOT=SO101_1.14x
export SO101_BRIDGE_MODE=SO101_1.14x-sim
export SO101_DORA_NAME=SO101_1.14x-sim

exec "$SCRIPT_DIR/start_bridge.sh" "$@"
