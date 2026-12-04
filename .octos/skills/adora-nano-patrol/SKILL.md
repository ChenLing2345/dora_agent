---
name: adora-nano-patrol
description: 多点自动巡检：按巡检计划逐站导航（adora-nano）并执行站任务（阀门闭环/仪表识别/螺丝刀抓取与放置），归档照片并生成巡检报告。工具执行本体是 dora run of dataflows/patrol_task.yaml（启动即跑、终态自拆）。Triggers include 巡检, 开始巡检, 自动巡检, 跑一圈, 巡逻, patrol
version: 0.2.0
author: gosim
robot_type: adora-nano+SO101_1.14x
required_safety_tier: safe_motion
always: false
hardware_requirements: 常驻导航数据流 8769（含 MS200 雷达 + adora-nano 底盘，巡逻全程不重启）；SO101_1.14x bridge 8768（各站臂类 skill 自起自愈）；PC VLM 服务 8789（站任务内部使用）
ready_check:
  - label: ADORA navigation bridge responds
    command: curl -fsS -m 2 http://127.0.0.1:8769/healthz
    timeout_secs: 3
    retries: 10
    critical: true
---

# Patrol Skill（多点自动巡检）

调用本 skill = 执行 `dora run dataflows/patrol_task.yaml`：

```
octos 调工具 run_patrol（stdin JSON 参数）
 └─ main（bash 适配层：参数 → /tmp/patrol_params.json → 前台 dora run）
 └─ dataflow 启动即跑（无 HTTP 触发、无常驻）
 keepalive（tick 时钟） ⇄ patrol_orchestration（巡检状态机）
 preflight：8769 healthz + 8768 healthz + 定位分数 + 计划校验 + 工具冒烟
 → 逐站：子进程调导航 skill main → 子进程调站任务 skill main
 → 归档照片/结果 → 增量写报告 → 站间检查停止请求
 终态：结果写 /tmp/patrol_result.json → 广播 done → 节点退出
 → keepalive 退出 → dora run 判数据流结束自拆（零 pkill）
 └─ main 读结果文件 → stdout 结构化 JSON 回传 octos
```

**无 HTTP 端口、无常驻进程、无进程编排**——main 只是协议适配（bash），巡逻编排、子进程调用与资源释放全在 dataflow 内。站间触发不在 dora 消息层：orchestration 顺序起各 skill 的 main 子进程，**子进程退出就是"这一站结束了"**（同一形态覆盖成功/失败/超时）。

## Tools

### run_patrol

```json
{"from_station": 0, "dry_run": false}
```

- `from_station`：从第几站开始（0 起，默认 0）——用于中途重跑、跳过前几站
- `dry_run`：`true` = 只做 preflight + 计划校验，不导航、不执行站任务（改完计划先这么验）

**本调用会阻塞到整轮巡检结束**（可能几十分钟）：每站导航最长 700s、站任务最长 960s（硬上限 1800s）。返回 envelope：

- `success=true` ⇔ `overall` 为 `ALL_DONE`（全部站成功）或 `DONE`
- `detail` = 报告 JSON 全文（`overall`/`stations[]`/`started_at`/`finished_at`）
- `output` = 中文摘要：共几站、成功/失败/中止数、**首处未成功站及其原因**、报告路径

返回 `success=false` 且 `detail.state=NO_RESULT_FILE` 表示 dataflow 根本没跑起来或 orchestration 崩溃未写结果——用 `dora run dataflows/patrol_task.yaml` 前台复现。

### patrol_status

```json
{}
```

只读最近一次巡检报告 `~/Pictures/patrol_results/patrol_latest.txt`，返回整轮结果 + 各站状态/耗时。没跑过巡检时 `success=false`、`detail.state=NO_REPORT`，`output` 是"尚无巡检报告"的友好提示（不是错误）。巡检跑着时随时可查（报告是**增量写盘**的，跑到哪站写到哪站）。

### patrol_stop

```json
{}
```

写停止标志 `/tmp/patrol_stop`，orchestration 在**下一站间隙**检查到它 → 剩余站记 `SKIPPED`、`overall=ABORTED` 收尾。**当前正在跑的站任务会自然跑完或按其超时结束**——不硬杀机械臂运动中的进程（软件停止≠急停）。没有巡检在跑时只提示并写文件（残留标志会被下次 `run_patrol` 启动时清理）。

## 巡检前置条件

1. **常驻导航数据流（8769）已在跑**——含定位、雷达、底盘、A*、RPP 与安全监督；**巡逻全程不重启它**（重启会丢定位）。
2. **定位预检可配**：本 skill **不建图、不设初始位姿、不自动重定位**。定位初始化期间必须保持零速度；只有 8769 提供新鲜位姿且导航工具接受新 goal 后才允许移动。定位未就绪时记录失败并继续等待外部正确初始化，不得通过发 `start` 目标来替代重定位。
3. **巡检计划已内嵌在 `dataflows/patrol_task.yaml`**（选手修改面）：站序 / 点位名（必须是导航栈 waypoints.yaml 里存过的名字）/ 工具 / 参数 / 重试次数，全部写在 `patrol_orchestration` 节点 env 的 `PATROL_PLAN_YAML` 里。改完直接 `dora run` 即生效，无需重装。
4. 各站任务 skill 自己的硬件（SO101_1.14x bridge 8768、Gemini335、VLM 8789）由**站任务 skill 自起自愈**，patrol 不碰它们的内部协议；8768 不健康时 preflight 会警告但臂类站仍会各自尝试自愈。

计划加载优先级：`PATROL_PLAN_FILE`（显式文件覆盖，调试）> `PATROL_PLAN_YAML`（内嵌计划，选手修改面）> `dataflows/patrol_plan_template.yaml`（注释版参考模板，兜底）。

## 安全边界

- **不做建图（mapping）、不设初始位姿、不编辑点位、不改导航参数**——这些只由导航栈负责。
- **不发送原始速度、不绕过 `nav_supervisor`**；所有运动都走各 skill 的高级工具调用。
- **导航主动避障**：常驻导航栈用 MS200 雷达持续更新障碍，全局 A* 重规划、局部控制器逐周期检查车体包络；只有旋转受阻时才允许有限后退/横移恢复。patrol 对稳定 `BLOCKED` 或 `TIMEOUT` 最多重发同一点一次；定位丢失、雷达过期、目标无效等不重发。仍不可通行则停车并记录障碍与导航状态，不把失败写成成功。
- **导航失败先做瞬态确认**（`failure_policy.nav_transient_check: true`）。稳定失败后按站点 `on_nav_failure` 处理；最终比赛计划的四站都是 `skip`，因此某一点不可达仅记录失败，不阻断后续点位。这不绕过底层碰撞停车；下一点仍由导航栈独立规划和避障。
- **阀门站是纯导航站**：`point1` 到点后停留 2 秒，不启动相机、VLM 或机械臂阀门动作。
- **视觉和机械臂失败不中断路线**：point2 每个站位最多三个观察视角；若仍读不全，导航器前进约 8 cm 到 `point2_close` 再识别，首轮成功则自动跳过靠近。point3 最多两次抓取，第二次使用新照片和新抓点，并以支架格清空确认成功；point4 到篮筐中心上空若首次关节未到位可重发一次。三项都设置 `on_failure: skip`并有硬超时，VLM、相机或桥接错误写入报告后进入下一站。
- **point4 始终导航**：已移除对 point3 成功的导航前依赖。point3 成功并存在持物记录时执行放置；无持物记录时放置任务快速失败并跳过，但 point4 到点导航仍记录。
- **软件停止不是急停**：`patrol_stop` 只在站间生效、不在运动中打断；异常一律**先按实体急停**，再考虑 `patrol_stop`。
- 站任务内部的安全边界（按压行程、夹持宽度、视野确认）由各 skill 自己的 SKILL.md 约束，patrol 不放松也不代为设定。

## octos 调用指令模板（明确禁止探索环境）

```bash
octos chat --profile coding-full "直接调用 run_patrol 工具执行巡检，不要探索环境，不要自己写 bash 脚本，等它跑完报告结果。"
```

一次工具调用跑完全程（阻塞式），LLM 迭代预算零压力。查询进度/中止用 `patrol_status` / `patrol_stop`（两者立即返回）。

**deck 上的三个工具必须加进 `~/.config/octos/config.json` 的 `tool_policy.allow`**，否则 LLM 完全看不到。

## 手动操作（正常不需要）

```bash
# 20T 前台直接跑（调试：改完计划先 dry_run 验一遍）
echo '{"dry_run":true}' | bash ~/.octos/skills/adora-nano-patrol/main run_patrol

# 后台跑 + 随时查
nohup bash ~/.octos/skills/adora-nano-patrol/main run_patrol >/tmp/patrol_run.log 2>&1 &
echo '{}' | bash ~/.octos/skills/adora-nano-patrol/main patrol_status

# 异常中断残留时强杀（字符类防 pkill 自伤。dataflow 自身不做任何 pkill）
pkill -f 'patrol[_]nodes'; pkill -f 'dora run.*patrol[_]task.yaml'
```

数据流 yaml 的路径假设：部署到 `~/.octos/skills/adora-nano-patrol/`（`PYTHONPATH` 指该目录，orchestration 以 `-m patrol_nodes.orchestration` 启动）。换部署路径时需同步改 `dataflows/patrol_task.yaml` 的 `PYTHONPATH`/`path` 与 `dataflows/patrol_plan_template.yaml` 的 main 路径。

## 当前四站计划与未完成校准

计划顺序：point1 到点停留 2 秒（不操作阀门）→ point2 六位数字识别 → 仅在读数不完整时前进到 point2_close 再识别 → point3 `object_operate_loop(phase=pick)` → point4 到点并尝试 `object_operate_loop(phase=place)` → start。所有任务依次尝试；单站导航、VLM 或机械臂失败写入 `PARTIAL` 报告后继续。`mission_ready: true` 已启用该最终比赛计划。
