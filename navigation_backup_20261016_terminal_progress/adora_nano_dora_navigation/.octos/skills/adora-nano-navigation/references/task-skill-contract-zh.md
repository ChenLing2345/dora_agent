# 点位任务 Skill 对接要求

其他成员实现“导航到点后做什么”，不控制导航和任务排序。

## 接口

1. `start`：收到该点位导航 `REACHED` 后，先检查视觉目标、朝向及机械臂工作范围，再执行物理任务。
2. `cancel`：立即停止任务并进入安全状态。
3. 结果只能是 `SUCCEEDED`、`FAILED` 或 `CANCELLED`，并提供可展示的 `reason`。

```json
{"status":"SUCCEEDED","reason":"task_completed"}
```

目标不在视野或不可达时返回失败，例如：

```json
{"status":"FAILED","reason":"target_not_in_reach"}
```

## 执行规则

- `REACHED` 是导航系统对底盘**估计位姿**的判定，不是桌面目标对准或任务成功证明。
- 收到 `start` 前不得动作；物理任务真正完成后才能返回 `SUCCEEDED`。
- 目标不匹配、不可见或超出机械臂范围时停止动作并返回明确失败原因；
  报告当前点位以便现场复核，不静默移动底盘、不自行改写点位。
- 必须具有超时与安全停止机制；不得调用 `dora-nav` 或自行前往下一点。
- Octos 只在导航返回 `REACHED` 后调用任务 Skill；任务返回 `SUCCEEDED` 后
  才安排下一点。任一环节失败时停止序列，交由操作者决定检查、重采或重试。
