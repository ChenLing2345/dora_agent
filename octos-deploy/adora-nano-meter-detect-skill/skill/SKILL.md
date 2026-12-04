---
name: adora-nano-meter-detect
description: Detect meter readings and text labels in photos via Qwen2.5-VL. Moves SO-101 to a detect pose, opens the gripper, captures RGB with the Orbbec 335, recognizes all numeric readings and text labels, writes them to meter_latest.txt/jpg under ~/Pictures/meter_results/, and holds the arm at the detect pose. The tool execution IS a dora run of meter-detect.yaml (start-on-boot dataflow, self-destructs on terminal state). Triggers: 仪表识别, 读取仪表, 仪表数字, 仪表文字, 识别仪表读数
version: 0.2.0
author: gosim
always: false
hardware_requirements: SO-101 bridge (8768, auto-restarted when unhealthy); Orbbec 335 + pyorbbecsdk (orbbec venv); PC VLM service /detect-meter (8789)
---

# Meter Detect Skill（启动即跑的 dora dataflow）

调用本 skill = 执行 `dora run dataflows/meter-detect.yaml`（与 adora-nano-valve-operate 同架构）：

```
octos 调工具 meter_detect（无参数）
  └─ main（bash 适配层：前台 dora run → 读结果文件 → stdout JSON）
       └─ dataflow 启动即跑（无 HTTP 触发、无常驻）
            orchestration：bridge 自愈 → detect-pose → 张开夹爪
              → 触发采集 → VLM /detect-meter → 写 meter_latest.txt
            终态（DONE/FAILED）：
              → 结果写 /tmp/meter_result.json
              → dora 消息广播 done → keepalive 收到后退出
              → os._exit → daemon 级联停 camera（相机释放）
              → dora run 判 AllInputsClosed 自拆 → 进程返回
       └─ main 读结果文件 → stdout 结构化 JSON 回传 octos
```

**无 8791 端口、无常驻进程、main 无编排逻辑**——任务编排与资源释放全在 dataflow 内。

## Tools

### meter_detect

无参数（配置全部来自 `meter_config.yaml`）：

```json
{}
```

流程：bridge 自愈 → 运动到 detect-pose（`[0, -85, 0, 85, 0]`°，config 可改）→ 张开夹爪 → Gemini335 采一帧 RGB（坏帧自动重试）→ VLM 识别数字+文本 → 写 `~/Pictures/meter_results/meter_latest.txt` + `meter_latest.jpg`（同名覆盖式，照片直存无 /tmp 中转）→ **机械臂保持 detect-pose、夹爪保持张开**。

## 环境变量

- `METER_SKIP_BRIDGE_CHECK=1`：跳过 bridge 自愈（调试）
- `METER_TASK_RELEASE=0`：禁用终态自拆（调试）；`METER_TASK_RELEASE_DELAY_S` 终态延迟（默认 5s）
- `METER_TASK_RESULT_FILE`：结果文件（默认 `/tmp/meter_result.json`）
- `METER_RESULTS_DIR`：输出目录（默认 `~/Pictures/meter_results/`）

## 相机互斥（谁占用谁释放）

- 任务终态后 dataflow 自行拆除（done 广播 → keepalive 退出 → AllInputsClosed 自拆），Gemini335 随之释放，零 pkill
- 与阀门闭环交替使用：valve_operate_loop 任务结束也自行释放；两个 skill 可任意顺序调用
- 异常中断残留手动停：`pkill -f 'meter[_]task_nodes'` + `pkill -f 'dora run.*meter[-]detect.yaml'`

## 已知边界

- 采集跑在 orbbec venv（numpy<2 与 pyorbbecsdk 兼容，2026-09-07 坑）；主 gosim 环境不直接碰 SDK
- VLM 输出超长截断已处理（num_predict 4096 + 紧凑 prompt + 解析重试）
- bridge 重启会把臂先带到 SAFE_CONFIG，随后本任务再运动到 detect-pose（正常行为）
