---
name: adora-nano-meter-detect
description: At point2, photograph the meter with the wrist camera and use Qwen2.5-VL to read one complete six-digit display. If incomplete, try up to four bounded shoulder-pan views, save the evidence and stop without inventing missing digits. The arm remains at its reading pose after completion. Triggers: 仪表识别, 读取仪表, 仪表数字, 仪表文字, 识别仪表读数
version: 0.2.1
author: gosim
always: false
hardware_requirements: SO101_1.14x bridge (8768, auto-restarted when unhealthy); Orbbec 335 + pyorbbecsdk (orbbec venv); PC VLM service /detect-meter (10.0.0.113:8789)
---

# Meter Detect Skill（启动即跑的 dora dataflow）

调用本 skill = 执行 `dora run dataflows/meter-detect.yaml`（与 adora-nano-valve-operate 同架构）：

```
octos 调工具 meter_detect（无参数）
 └─ main（bash 适配层：前台 dora run → 读结果文件 → stdout JSON）
 └─ dataflow 启动即跑（无 HTTP 触发、无常驻）
 orchestration：bridge 自愈 → detect-pose → 张开夹爪
 → 触发采集 → VLM /detect-meter；未读全六位时有限换视角并重拍
 → 仅完整六位读数写 meter_latest.txt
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

流程：bridge 自愈 → 张开夹爪 → 机械臂已接近 detect-pose 时跳过重复大幅动作，否则运动到 detect-pose（`[0, -85, 0, 85, 0]`°，config 可改）→ Gemini335 拍照 → VLM `/detect-meter` 读数。只接受从左到右、无歧义的六个数字，可为一条六位字符串或六个单独字符。首张不完整时按 `meter_config.yaml` 的 `meter_task.scan_pan_offsets_deg` 向两侧各转一次肩部 pan，逐张重新拍照和调用 VLM；每个底盘站位最多三张，单次偏移不得超过 25°。point2 三张仍读不全时，巡检用完整导航栈前进约 8 cm 到 `point2_close` 后再执行一轮；第一轮成功则跳过靠近。第二轮仍失败就记录并继续 point3，不补造数字。识别成功保存 `~/Pictures/meter_results/meter_latest.txt`、照片及尝试记录。**机械臂保持最后拍照姿态、夹爪保持张开**。

## 环境变量

- `METER_SKIP_BRIDGE_CHECK=1`：跳过 bridge 自愈（调试）
- `METER_TASK_RELEASE=0`：禁用终态自拆（调试）；`METER_TASK_RELEASE_DELAY_S` 终态延迟（默认 5s）
- `METER_TASK_RESULT_FILE`：结果文件（默认 `/tmp/meter_result.json`）
- `METER_RESULTS_DIR`：输出目录（默认 `~/Pictures/meter_results/`）
- `METER_DETECT_TIMEOUT_S`：单张照片 VLM 请求超时（默认 30s）
- `METER_CAPTURE_ONLY=1`：只拍当前腕部视角，不移动机械臂、不调用 VLM（排查视野用）

## 相机互斥（谁占用谁释放）

- 任务终态后 dataflow 自行拆除（done 广播 → keepalive 退出 → AllInputsClosed 自拆），Gemini335 随之释放，零 pkill
- 与阀门闭环交替使用：valve_operate_loop 任务结束也自行释放；两个 skill 可任意顺序调用
- 异常中断残留手动停：`pkill -f 'meter[_]task_nodes'` + `pkill -f 'dora run.*meter[-]detect.yaml'`

## 已知边界

- 采集跑在 orbbec venv（numpy<2 与 pyorbbecsdk 兼容， 坑）；主 gosim 环境不直接碰 SDK
- VLM 输出超长截断已处理（num_predict 4096 + 紧凑 prompt + 解析重试）
- 当前 Bridge 启动会同步实际关节位置；meter_detect 调用本身才会运动到 detect-pose。任务结束时臂保持检测位，未回到用户认可的行驶收纳位，因此不能直接继续底盘导航。

## 站点衔接

由 patrol 确认 `point2` 的导航返回 `REACHED` 后调用本工具。VLM 使用照片读数，不能凭点位名推测数字。无目标、模糊或 VLM 失败时返回失败，不补造数字。机械臂留在检测位；正式连续巡检前必须完成可命令回位姿态标定和导航前的机械臂净空验证。换视角角度也须在现场确认不碰桌面或管线。
