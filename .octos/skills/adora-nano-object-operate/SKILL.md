---
name: adora-nano-object-operate
description: Point3 screwdriver pickup and Point4 basket placement. Use object_operate_loop with phase=pick at point3 and phase=place at point4. Physical action is blocked until the corresponding calibration flags are verified.
version: 0.2.0
author: gosim
always: false
hardware_requirements: SO101 bridge 8768, Gemini335 camera, VLM 8789 at 10.0.0.113
---

# 螺丝刀抓取与放置

比赛顺序是 point3 抓取螺丝刀 → **保持夹持并以已验证的携带姿态导航** → point4 放入篮子。不能在 point3 一次完成抓放，也不能在未证实持物的情况下执行 point4 放置。

## 工具调用

```json
{"phase":"pick","target_object":"screwdriver","dry_run":"none","max_attempts":2}
```

到 point4 后另起一次调用：

```json
{"phase":"place","target_object":"screwdriver","dry_run":"none"}
```

`phase=full` 保留旧版单站抓放流程，只用于实验；正式巡检必须用 pick/place 分站。`dry_run=detect` 会移动到检测姿态、拍照并调用 VLM，但不抓取；`dry_run=arm` 会尝试抓取并停在抓取处，不可用于巡检。无论 `dry_run` 名称如何，检测姿态运动是真实机械臂动作。

`dry_run=trial` 是有人监护时的一次性实物试抓：重新拍照和深度定位，要求 VLM 抓点位于单个螺丝刀目标框的手柄上部，并对接近、抓取位置做逆解预检；随后接近、闭爪，以闭爪后的实时关节位置为起点，逆解一次约 8 cm 的竖直上提并执行一次。执行前检查预测轨迹，执行后检查实时关节反馈、上提幅度及水平漂移；失败立即结束，不重复试抓。腕部相机在夹取姿态无法拍全螺丝刀，因此不用它的 `not_grasped` 结果否定夹持；是否真正夹住由现场人员观察。此模式不需要把正式抓取和携带姿态校准开关改为 true，也不产生 point4 所需的持物记录。成功或失败时机械臂都停在试验结束位置、夹爪保持当前状态；现场人员按结果接管。

pick 流程：检查桥接与校准 → 张爪、到检测姿态、拍 RGB+深度 → 用目标框上半部和近距离 OpenCV 重新定位手柄 → 深度/手眼/FK 算 3D → 锁腕姿态接近并夹紧 → 回到检测/携带姿态 → 重拍支架格。只有新图确认原支架格中已没有同尺寸螺丝刀才写 `/tmp/object_carry_state.json` 并返回 `picked=true`。若仍在原格或视觉请求报错，张爪后用新照片和新坐标再尝试一次；第二次仍未确认就记录失败并让巡检继续 point4，不原样重复同一抓点。

place 流程：检查桥接、篮子位姿校准和 20 分钟内同一目标的 pick 记录 → 运动到已验证篮筐中心上空；第一次关节到位检查失败时重发一次目标 → 到位后张爪 → **立即清除持物记录** → 回检测姿态。释放动作只执行一次，避免已经落下后再次空放。

## 当前校准门

`~/object_config.yaml` 的 `task.grasp_calibration_verified`、`carry_pose_verified`、`basket_calibration_verified` 已按 2026-10-17 实车结果启用。篮子中心使用当天确认的固定位姿；螺丝刀正式抓取最多两次，并以“原支架格是否清空”作为成功判据。

VLM 只负责目标语义和图像像素点；深度与坐标计算由几何链完成。VLM 缺席、图像无目标、深度失效或桥接状态陈旧时，返回失败，不猜目标位置。`/detect-cola` 是仍沿用的兼容端点名，参数 `target_object=screwdriver` 才是目标类别；不可把旧文档中的可乐瓶盖参数视为螺丝刀标定值。

## 任务三快速测试

把螺丝刀放在腕部相机可见的目标区域后，在 20T 终端执行：

```bash
printf '%s\n' '{"phase":"pick","target_object":"screwdriver","dry_run":"detect","max_attempts":2}' | bash ~/.octos/skills/adora-nano-object-operate/main object_operate_loop
cat /tmp/object_task_result.json
```

这一步真实移动机械臂到检测位并调用 VLM，但不夹取；照片保存在 `~/Pictures/object_results/object_latest.jpg`。只有确认螺丝刀手柄抓点、深度、手眼标定、夹持宽度和携带位姿均可用，并将 `grasp_calibration_verified` 与 `carry_pose_verified` 在 `~/object_config.yaml` 标为 true 后，下面的指令才会执行真实抓取：

```bash
printf '%s\n' '{"phase":"pick","target_object":"screwdriver","dry_run":"none","max_attempts":2}' | bash ~/.octos/skills/adora-nano-object-operate/main object_operate_loop
```

抓取成功后机械臂停在携带姿态并保留 `/tmp/object_carry_state.json`，随后才能在 point4 执行放置。

当前支架上的一次性实物试抓命令（螺丝刀须保持在已查看的支架位置，现场有人急停）：

```bash
printf '%s\n' '{"phase":"pick","target_object":"screwdriver","dry_run":"trial","max_attempts":1}' | bash ~/.octos/skills/adora-nano-object-operate/main object_operate_loop
cat /tmp/object_task_result.json
```

结果写入 `/tmp/object_task_result.json` 和 `~/Pictures/object_results/`。巡检使用该结果确认 pick 成功，随后导航到 point4。任何失败都不让模型自行下发裸底盘速度或臂关节值。
