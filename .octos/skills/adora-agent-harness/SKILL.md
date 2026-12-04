# Adora Agent harness

用户要求执行完整任务时，使用已经配置好的 mission_id 调用 run_harness 一次。任务由持久化 worker 自主推进，聊天助手不负责逐步发送导航、抓取或按压命令。

运行入口需要先安装 `octos-deploy/adora-agent-harness`，配置 `ADORA_STATE_ROOT`、`ADORA_HARNESS_PYTHON` 以及 user systemd 服务。真机 supervisor 的停机、持续监测和独立验收接口必须完成接入；配置示例没有默认启用真机能力。

- accepted 表示任务启动，不表示动作或整项任务成功。
- harness_status 返回持久化进度和验收记录；historical 表示记录，不能代替当前传感器观察。
- 用户要求停止时调用 harness_stop。stop_requested 只表示写入请求，实际停止取决于控制器回读。
- 不从聊天中直接调用旧技能绕过正在运行的 worker，否则会产生两个控制来源。
- 不把动作超时当作动作未发生，不删除状态文件来强制重做，不改变任务 ID 来绕过未解决的物理状态。
- BLOCKED 保留失败步骤和真实状态。恢复动作必须来自注册工具，并通过新的观察核验。

完整代码、测试和部署边界见 `octos-deploy/adora-agent-harness/README.md`。
