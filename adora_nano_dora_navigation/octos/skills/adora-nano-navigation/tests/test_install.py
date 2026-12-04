#!/usr/bin/env python3
from pathlib import Path

root = Path(__file__).resolve().parents[1]
text = (root / "install.sh").read_text(encoding="utf-8")
project_dir = "/home/HwHiAiUser/ADORA-NANO-Navigation"
assert f"PROJECT_DIR={project_dir}" in text
assert 'TARGET_DIR="$PROJECT_DIR/skills/adora-nano-navigation"' in text
assert '"$SKILL_DIR/SKILL.md" "$TARGET_DIR/SKILL.md"' in text
assert '"$SKILL_DIR/main" "$TARGET_DIR/main"' in text
assert '"$SKILL_DIR/manifest.json" "$TARGET_DIR/manifest.json"' in text
assert '"$OCTOS_BIN" skills -c "$PROJECT_DIR" install "$TARGET_DIR" --force' in text
assert "cargo build" not in text
assert '.octos/skills' not in text
for forbidden in [".octos/skills/nav-base", "/opt/octos-dora-bridge", "sudo ", "rm "]:
    assert forbidden not in text, forbidden
print("ADORA NANO Bash skill installer boundary: PASS")
