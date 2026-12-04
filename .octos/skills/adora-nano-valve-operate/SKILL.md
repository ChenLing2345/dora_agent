---
name: adora-nano-valve-operate
description: Point1 valve observation and guarded operation. The arm moves from its measured stow pose to a forward camera pose, checks the handle in RGB and depth, and only presses after physical calibration is explicitly verified.
version: 0.3.1
author: gosim
always: false
hardware_requirements: SO101 bridge 8768, Gemini335 camera, VLM 8789 at 10.0.0.113
---

# Point1 阀门任务

调用 `valve_operate_loop` 时，dataflow 执行：Bridge 状态检查 → 开爪并到前视检测姿态 → 停稳拍摄 RGB/深度 → VLM 阀门与把手检测 → 对开/关判定作图像颜色复核 → 在橙色把手中后段选压点 → 手眼/FK 计算该像素的三维位置 → 决策 → 若校准通过才按压 → 新照片复核。`REACHED` 只代表底盘定位，不能替代相机和机械臂检查。

## 当前可运行的原地预览

```bash
printf '%s\n' '{"target_state":"open","decision":"rule","dry_run":"arm","max_attempts":1}' \
  | bash ~/.octos/skills/adora-nano-valve-operate/main
```

`dry_run=arm` **真的会抬臂到检测姿态、拍照、识别和计算位置**，但不会下压；若周围无阀门会返回识别失败。小车底盘保持不动。`dry_run=full` 是模拟输入，不验证摄像头或实体运动。

## 实压门与回位

`~/valve_config.yaml` 的 `press_calibration_verified: false` 禁止任何真实下压；必须在 point1 用新照片/深度重新核对压点在把手上、木板净空、可达关节轨迹与短行程，才可改为 true。不要通过提示词或调用参数绕过。

用户人工收纳姿态记录在 `initial_pose_observed_20261016.json`，实际关节约 `[-0.122,-1.926,1.699,-2.036,-0.074]` rad。它超出当前模型的部分关节限位，旧配置的 `safe_pose=[0,-57.3,57.3,0,0]` 也不是用户认可的收纳姿态。因此 `auto_return_to_travel_pose: false`，任务结束后**保留当前机械臂姿态**，不得将识别成功解释为已可安全继续底盘导航。完成新的可命令回位标定前，巡检实体模式被 `mission_ready: false` 阻止。

## 结果与失败

结果 `/tmp/valve_task_result.json`，照片 `~/Pictures/valve-task/`。VLM 无响应、画面无把手、深度无效、颜色复核冲突、关节目标不可达或校准门关闭均返回失败；不把“看似靠近”当作操作成功，不自动重复实压。Bridge 启动读取当前关节姿态，不应再把启动本身描述为自动转到 SAFE_CONFIG。

