---
name: adora-nano-navigation
description: Navigate the ADORA NANO mobile base to one saved absolute waypoint and wait for real arrival. Triggers include 导航到点位, 前往point1, 返回起点, 按顺序巡航.
version: 0.2.0
author: adora
robot_type: adora-nano
required_safety_tier: safe_motion
hardware_requirements: persistent Dora navigation stack, mobile base, MS200 lidar
ready_check:
  - label: ADORA navigation bridge responds
    command: curl -fsS -m 2 http://127.0.0.1:8769/healthz
    timeout_secs: 3
    retries: 10
    critical: true
---

# ADORA NANO Navigation（常驻导航数据流）

本Skill在Octos侧表现为一个同步高级工具，但不会为每个点位重新启动导航数据流。
定位、雷达、底盘、A*、RPP及安全监督必须通过
`adora_nano_persistent_navigation.yml`保持运行。

## Tool

### navigate_to_waypoint

调用示例：

```json
{"waypoint":"point1"}
```

允许的点位只有：`start`、`point1`、`point2`、`point3`、`point4`。

`main`通过现有`octos-spec-bridge`发送命名点位，并等待属于本次请求的新
`goal_id`进入终态。只有`REACHED`返回`success=true`；`BLOCKED`、`TIMEOUT`、
`LOCALIZATION_LOST`、`CANCELLED`、`WAIT_TIMEOUT`、`POSE_TIMEOUT`或其他失败
均返回`success=false`。

## 多点顺序

当用户给出多个点位时，Octos必须逐次调用本工具。前一个调用返回
`success=true`后才能调用下一个点。例如：

```text
navigate_to_waypoint(point1)
→ success=true
→ navigate_to_waypoint(point3)
→ success=true
→ navigate_to_waypoint(start)
```

任何点返回失败时立即停止序列，并询问用户重试、跳过还是取消。

## 安全边界

- 定位初始化必须在下发第一个导航目标之前完成。
- 不通过本Skill启动建图、设置初始位姿、编辑点位或修改导航参数。
- 不发送原始速度，不绕过`nav_supervisor`。
- 等待超时后`main`会调用Bridge请求取消当前导航。
- 软件取消不能替代实体急停。
- 到达点位后调用其他成员的任务Skill时，遵循
  `references/task-skill-contract-zh.md`。
