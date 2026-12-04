# 点位任务 Skill 对接要求

其他成员只需要实现“到达指定点后做什么”，不负责导航和任务排序。

## 必须提供的能力

1. `start`：开始执行该点位的任务，并在真实任务结束后返回结果。
2. `cancel`：立即停止任务并进入安全状态。
3. 结果只能是：`SUCCEEDED`、`FAILED` 或 `CANCELLED`。

建议统一返回：

```json
{"status":"SUCCEEDED","reason":"task_completed"}
```

失败示例：

```json
{"status":"FAILED","reason":"target_not_found"}
```

## 执行规则

- 收到 `start` 后才能动作。
- 物理任务真正完成后才能返回 `SUCCEEDED`，不能在“已接收”时返回成功。
- 失败必须提供明确、可展示给用户的 `reason`。
- 必须具有超时和安全停止机制。
- 不得控制移动底盘，不得调用 `dora-nav`，不得自行前往下一点。
- Octos 只在导航返回 `REACHED` 后调用任务 Skill；任务返回 `SUCCEEDED` 后，Octos 才安排下一点。
- 返回 `FAILED` 或 `CANCELLED` 时，Octos 询问用户重试、跳过或取消。
