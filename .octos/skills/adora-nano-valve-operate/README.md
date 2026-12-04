# valve-detect-skill

阀门操作闭环 Octos skill（GOSIM 2026 多机协同智能体黑客松）。

机械臂到检测位 → Gemini335 采集 → VLM 识别阀门手柄 → 3D 定位 → 夹爪按压 → 回位验证 → 自动重压，全流程由 **dora dataflow 编排**。

**调用 skill = 执行 `dora run`**（2026-09-11 架构重构）：工具执行体就是 dataflow 本身——启动即跑、终态自拆，main 只是协议适配层。

## 架构

```
octos 调工具 valve_operate_loop（stdin JSON 参数）
  └─ main（bash 适配层 ≈30 行：参数 → 文件/env → 前台 dora run → 读结果回传）
       └─ dora run dataflows/valve-task.yaml（dataflow 即任务本体）
            ├─ orchestration：bridge 自愈 → MOVING_TO_DETECT（arm 也执行）
            │   → 开爪 → 采集 → VLM → 3D → 决策 → 按压 → 回位 → 验证
            ├─ camera：Gemini335 常驻单例（orbbec venv，坏帧自愈）
            ├─ geometry：RGB-D → 3D 点（手眼标定 + FK）
            └─ keepalive：done 消息驱动退出（840s 超时兜底）
            终态：结果写 /tmp/valve_task_result.json → 广播 done
              → keepalive 退出 → dora 原生级联拆除（相机释放，零 pkill）
```

**无 8791 HTTP 端口、无常驻闭环、main 无进程编排**——任务编排与资源释放全在 dataflow 内。

## 工具

### valve_operate_loop

| 参数 | 取值 | 说明 |
|---|---|---|
| `target_state` | `open` / `closed` | 目标阀门状态（默认 open） |
| `decision` | `rule`（默认）/ `vlm` | 按压行程决策：规则查表 / VLM 建议（VLM 失败降级 rule） |
| `max_attempts` | 1-5 | 重压上限；不传则使用 `valve_config.yaml` 的 `valve_task.max_attempts` |
| `dry_run` | `none` / `arm` / `full` | none=真动真压；arm=去检测位+采集识别不按压；full=假照片全模拟（无需 bridge） |

## 目录结构

```text
valve-detect-skill/
├── skill/                        # 部署到 20T ~/.octos/skills/adora-nano-valve-operate/
│   ├── main                      # bash 协议适配层（octos 工具入口）
│   ├── manifest.json             # 工具清单（timeout_secs: 900）
│   ├── valve_task_nodes/         # 闭环 dataflow 节点
│   │   ├── orchestration.py      # 状态机 + 启动即跑 + bridge 自愈 + 终态自拆
│   │   ├── camera_node.py        # Gemini335 采集（orbbec venv）
│   │   ├── geometry_node.py / geometry.py   # 3D 点计算（手眼标定、按压 IK）
│   │   ├── keepalive_node.py     # done 消息驱动退出
│   │   └── ...
│   ├── valve_nodes/              # 8790 视觉 pipeline 节点（valve_detect 旧工具，已无入口）
│   └── dataflows/
│       ├── valve-task.yaml       # 闭环 dataflow（本 skill 的核心）
│       └── valve-detect.yaml     # 8790 pipeline（遗留）
├── valve_config.yaml             # 配置真相源
├── server/                       # PC 端 VLM 服务（8789，含 /detect-meter 与 meter 共用）
├── scripts/                      # 部署/环境脚本
├── tests/                        # 129 passed
└── PROGRESS.md                   # 完整过程记录（含遗留问题）
```

## 配置（valve_config.yaml）

| 字段 | 说明 |
|---|---|
| `vlm_server` | PC 端 VLM 服务（默认 `http://10.0.0.113:8789`） |
| `arm.detect_pose_deg` | 检测位姿（默认 `[0, -85, 0, 85, 0]`°，闭环 MOVING_TO_DETECT 执行） |
| `valve_task.*` | 按压行程/接近偏置/采集停稳/相机窗口等闭环参数 |

环境变量：`VALVE_TASK_RESULT_FILE`（结果文件）、`VALVE_TASK_SKIP_BRIDGE_CHECK=1`（跳过 bridge 自愈，调试）、`VALVE_TASK_RELEASE=0`（禁用终态自拆，调试）、`VALVE_TASK_RELEASE_DELAY_S`（终态延迟，默认 5s）。参数文件固定 `/tmp/valve_task_params.json`（wrapper 写入，orchestration 读取；dora run 不传父 env，2026-09-11 实测）。

## 结果回传

闭环终态写入 `/tmp/valve_task_result.json`，main 读取后输出结构化 JSON 给 octos：

```json
{"output": "闭环失败：共 4 轮，重压 3 次；最后检测：{...}；错误：max attempts reached",
 "success": false,
 "detail": {"run_id": "...", "state": "FAILED", "attempt": 3, ...}}
```

## 部署到 20T

```bash
./scripts/deploy_skill_to_20t.sh
```

默认目标 `HwHiAiUser@192.168.1.32:/home/HwHiAiUser/.octos/skills/adora-nano-valve-operate/`。rsync 带 `-c`（checksum）——main 新旧版 mtime/size 相近时曾因快速检查被跳过。

## 现场使用

```bash
octos chat --profile coding-full "直接调用 valve_operate_loop 工具执行阀门操作闭环，参数：target_state=open、decision=rule、max_attempts=2、dry_run=arm。不要探索环境，直接调用工具并等它跑完报告结果。"
```

## 资源协作（谁占用谁释放）

- 任务终态后 dataflow 自行拆除（done 广播 → keepalive 退出 → AllInputsClosed 自拆），Gemini335 随之释放
- meter-detect 等共用相机的 skill 可直接接着调用；下次调 valve_operate_loop 自动重新拉起
- 异常残留手动停：`pkill -f 'valve[_]task_nodes'` + `pkill -f 'dora run.*valve[-]task.yaml'`（字符类防 pkill 自伤）

## 测试

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q     # 129 passed
bash -n skill/main
python3 -m py_compile skill/valve_task_nodes/*.py
```

## 已知问题（2026-09-11 遗留）

- **参数传递待排查**：真机上传 `max_attempts=1/dry_run=arm` 实际按默认跑（已确认 dora run 不传父 env 并改文件传递，但 scp 放置参数文件后仍未生效）。排查方向：run 日志 `run accepted` 行、部署是否生效（md5）、StateMachine 初始化时机
- 8790 pipeline（valve_nodes/ + valve-detect.yaml）是旧 valve_detect 工具遗留，已无工具入口
- dora 多机集群（`dora cluster`）待接入第二个机器人时研究（daemon 模式已可用，coordinator 6112）
