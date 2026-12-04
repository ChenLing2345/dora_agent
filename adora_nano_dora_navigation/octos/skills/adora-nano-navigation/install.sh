#!/usr/bin/env bash
set -euo pipefail

SKILL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR=/home/HwHiAiUser/ADORA-NANO-Navigation
TARGET_DIR="$PROJECT_DIR/skills/adora-nano-navigation"
OCTOS_BIN=/home/HwHiAiUser/.octos/bin/octos

for required in "$SKILL_DIR/SKILL.md" "$SKILL_DIR/manifest.json" \
  "$SKILL_DIR/main" "$SKILL_DIR/references/task-skill-contract-zh.md"; do
  if [[ ! -f "$required" ]]; then
    echo "Skill installation input unavailable: $required" >&2
    exit 1
  fi
done

install -d "$TARGET_DIR" "$TARGET_DIR/references"
install -m 0644 "$SKILL_DIR/SKILL.md" "$TARGET_DIR/SKILL.md"
install -m 0644 "$SKILL_DIR/manifest.json" "$TARGET_DIR/manifest.json"
install -m 0755 "$SKILL_DIR/main" "$TARGET_DIR/main"
install -m 0644 "$SKILL_DIR/references/task-skill-contract-zh.md" \
  "$TARGET_DIR/references/task-skill-contract-zh.md"
"$OCTOS_BIN" skills -c "$PROJECT_DIR" install "$TARGET_DIR" --force
echo "Installed project-local Octos Skill: $TARGET_DIR"
