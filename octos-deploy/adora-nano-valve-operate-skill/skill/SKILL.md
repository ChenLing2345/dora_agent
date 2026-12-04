---
name: adora-nano-valve-operate
description: Valve operation closed loop: move SO-101 to detect pose, capture with Orbbec 335, VLM detection, 3D localization, press the handle with the gripper, verify and re-press. The tool execution IS a dora run of valve-task.yaml (start-on-boot dataflow, self-destructs on terminal state). Triggers: 阀门操作, 关闭阀门, 打开阀门, 操作阀门, 阀门闭环
version: 0.2.0
author: gosim
always: false
hardware_requirements: SO101_1.14x bridge (8768, auto-restarted when unhealthy); Orbbec 335 + pyorbbecsdk (orbbec venv); PC VLM service (8789)
---

# Valve Detect Skill（启动即跑的 dora dataflow）

调用本 skill = 执行 `dora run dataflows/valve-task.yaml`：

```
octos 调工具 valve_operate_loop（stdin JSON 参数）
 └─ main（bash 适配层：参数 → VALVE_TASK_PARAMS env → 前台 dora run）
 └─ dataflow 启动即跑（无 HTTP 触发、无常驻）
 orchestration：bridge 自愈 → MOVING_TO_DETECT（arm 也执行）
 → 开爪 → 采集 → VLM 检测 → 3D → 决策 → 按压 → 回位 → 验证
 终态（DONE/FAILED/异常）：
 → 结果写 /tmp/valve_task_result.json
 → dora 消息广播 done → keepalive 收到后退出
 → os._exit → daemon 级联停 camera/geometry（相机释放）
 → dora run 判 AllInputsClosed 自拆 → 进程返回
 └─ main 读结果文件 → stdout 结构化 JSON 回传 octos
```

**无 8791 HTTP 端口、无常驻闭环、无进程编排**——main 只是协议适配（约 30 行 bash），任务编排与资源释放全在 dataflow 内（架构重构，验证 dora 原生级联停止机制）。

## Tools

### valve_operate_loop

```json
{"target_state": "open", "decision": "rule", "max_attempts": 2, "dry_run": "arm"}
```

- `target_state`：`open` / `closed`
- `decision`：`rule`（默认，规则查表）/ `vlm`（VLM 建议行程，失败自动降级）
- `max_attempts`：1-5 重压上限
- `dry_run`：`none`（真动真压）/ `arm`（去检测位+采集识别，不动按压）/ `full`（假照片全模拟，无需 bridge）

环境变量：`VALVE_TASK_PARAMS`（参数 JSON，main 自动注入）、`VALVE_TASK_RESULT_FILE`（结果文件，默认 `/tmp/valve_task_result.json`）、`VALVE_TASK_SKIP_BRIDGE_CHECK=1`（跳过 bridge 自愈，调试）、`VALVE_TASK_RELEASE=0`（禁用终态自拆，调试）、`VALVE_TASK_RELEASE_DELAY_S`（终态延迟，默认 5s）。

## 相机互斥（谁占用谁释放）

- 任务终态后 dataflow 自行拆除（dora 原生：done 广播 → keepalive 退出 → AllInputsClosed 自拆），**Gemini335 随之释放**，全程零 pkill
- meter-detect 等共用相机的 skill 可直接接着调用
- 异常中断残留时手动停：`pkill -f 'valve[_]task_nodes'` + `pkill -f 'dora run.*valve[-]task.yaml'`

## 规则

- bridge 不健康（healthz 假健康/状态陈旧，/20）时 orchestration 自动 stop/start bridge 自愈（bridge 为 daemon 模式 coordinator 6112，脚本内部精确清理，不影响本 dataflow 自己的 coordinator）
- `node is estopped` 不一定是人工急停（rebot_hw 丢包崩溃历史）；闭环遇到 move_to_joint_state 超时会核对 live joints
- Gemini335 采集走 orbbec venv（numpy<2），坏帧按通道标准差拦截并软重启相机；OCTOS_CAMERA_GAIN=4 钉死增益
- 闭环每轮采集图片归档 `~/Pictures/valve-task/`（current_rgb.jpg 覆盖式）

## 已知边界

- VLM 只能给 bbox 对角当端点（无 box token）；侧面视角框可能标大
- 按压行程/方向已按标定（press_travel_m=0.075）；换场景需重新标定
- octos 调用超时上限 900s（manifest timeout_secs），闭环内部 600s deadline
