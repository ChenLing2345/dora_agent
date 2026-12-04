# adora-nano-meter-detect skill

仪表数字与文本识别 skill（部署到 20T `~/.octos/skills/adora-nano-meter-detect/`）。

流程：机械臂运动到 detect-pose → Gemini335 采集 RGB → PC 端 VLM（`/detect-meter`）识别数字读数与文字标签 → 结果写入 `~/meter_results/*.txt` → 机械臂保持 detect-pose。

## 文件

```text
main                 octos 工具入口（gosim python3.11；只暴露 meter_detect 一个工具）
capture_orbbec.py    Gemini335 RGB 采集 helper（跑在 orbbec venv，避开 numpy2 与 SDK 不兼容）
manifest.json        工具清单
SKILL.md             skill 说明书（octos 读取）
```

## 现场使用

```bash
octos chat --profile coding-full "直接调用 meter_detect 工具执行仪表检测，等它跑完报告结果。"
```

工具会自动：拉起/自愈 bridge → 运动到 detect-pose → 拍照 → 识别 → 写 txt。识别后臂停在 detect-pose。

## 部署

本机仓库根目录：

```bash
./scripts/deploy_skill_to_20t.sh
```

默认目标 `HwHiAiUser@192.168.1.32:/home/HwHiAiUser/.octos/skills/adora-nano-meter-detect/`，同时同步 `meter_config.yaml` 到 20T `~/meter_config.yaml`。
