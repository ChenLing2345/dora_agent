---
name: adora-nano-valve-operate
description: Detect valves and their blue handles in photos via Qwen2.5-VL. Returns valve state and handle position; can use Orbbec 335 RGB-D to compute a 3D handle operation point, optionally move SO-101 to a safe pre-approach pose, and run an experimental safety-bounded VLM control trial. Triggers: 阀门识别, 检测阀门, 阀门状态, 手柄位置, 识别照片里的阀门, 移动到阀门手柄, VLM控制阀门
version: 0.1.0
author: gosim
always: false
hardware_requirements: PC inference service reachable via HTTP (VALVE_SERVER, default http://127.0.0.1:8789); Orbbec 335 + pyorbbecsdk for 3D handle targeting; SO-101 bridge at ARM_BRIDGE_URL for motion
---

# Valve Detect Skill

阀门识别：照片 → 千问 Qwen2.5-VL 推理服务 → 阀门检测结果。

识别服务运行在 PC（ollama + FastAPI :8789），本 skill 是 20T 侧的调用入口。

## Tools

### valve_detect

识别一张照片中的阀门和蓝色手柄。

```json
{"image": "/path/to/photo.jpg"}
```

- `image`：图片路径。**不传则用板子相机（video4）现场拍照**
- 返回：阀门开闭状态（closed=手柄朝右 / open=手柄朝下）、手柄朝向、手柄质心（机械臂操作位置，像素坐标）、手柄像素长度（可估距）

### valve_move_so101_to_handle

从奥比中光 335 采集一帧 aligned RGB-D，识别蓝色阀门手柄，取手柄质心作为可操作点，并用深度图反投影成 3D 点。

默认会先移动到阀门检测初始姿态，再计算坐标；不会继续移动到手柄：

```json
{"execute": false}
```

确认深度稳定且手眼标定正确后，才允许移动 SO-101 到手柄前方预接近点：

```json
{"execute": true, "approach_offset_m": 0.04}
```

参数：

- `execute`：默认 `false`。`false` 只返回检测和坐标；`true` 才会继续运动到手柄预接近点
- `move_to_initial`：默认 `true`，skill 入口先移动到阀门检测初始姿态再采集 RGB-D；调试时可显式设为 `false`
- `handle_index`：多个手柄时选择第几个，默认 `0`
- `depth_window_px`：手柄像素点周围取深度中位数的窗口半径，默认 `15`
- `approach_offset_m`：离手柄目标点后撤距离，默认 `0.04m`
- `approach_vector_base`：SO-101 base 坐标系下的接近方向，默认 `[0,0,-1]`

手眼标定文件默认路径：

```text
~/.octos/skills/valve-detect/gemini335_hand_eye.json
```

也可用环境变量 `VALVE_HAND_EYE_FILE` 覆盖。默认使用本机已有 Gemini335 eye-in-hand 标定：

```json
{
  "T_cam_in_wrist": {
    "rpy": [2.5847, -0.0451, -1.5138],
    "translation": [0.0612, 0.0133, -0.0381]
  },
  "verification": {
    "max_deviation_mm": 2.76
  }
}
```

执行时会读取当前 SO-101 关节角，通过 FK 将 `T_cam_in_wrist` 转换为实时的 `T_base_camera`。仍兼容旧的固定相机 4x4 格式：

```json
{
  "T_base_camera": [
    [1, 0, 0, 0],
    [0, 1, 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1]
  ]
}
```

没有手眼标定文件时，工具只返回相机坐标系下的 3D 点；如果 `execute=true` 会失败并提示缺少标定文件。

### valve_vlm_control_trial

实验模式：让 VLM 参与阀门操作流程，但只允许它选择离散、安全受限动作。

默认会先移动到阀门检测初始姿态，再生成计划和坐标；不会执行后续 VLM 动作：

```json
{"goal": "open", "execute": false}
```

受控环境中确认无误后，可允许小步执行：

```json
{"goal": "open", "execute": true, "max_steps": 3, "max_step_m": 0.01}
```

VLM 只能输出以下动作：

- `move_to_handle`：移动到蓝色手柄前方预接近点
- `nudge`：按 left/right/up/down/forward/back 做小步微调
- `retreat`：小步后退
- `stop`：停止

安全限制：

- `max_step_m` 在 skill 内部会限制到最大 `0.02m`
- VLM 输出的任意 3D 坐标、关节角、轨迹都不会被接受
- `execute=true` 必须存在手眼标定矩阵
- 每轮都会重新拍照、重新检测、重新询问 VLM
- 这是可行性试验工具，不是正式阀门操作闭环

## 阀门检测初始姿态

2026-09-02 从本机 `/dev/ttyACM0` 读取并保存为阀门检测初始姿态：

```json
{
  "shoulder_pan": -7.516,
  "shoulder_lift": -74.066,
  "elbow_flex": 45.0,
  "wrist_flex": 90.0,
  "wrist_roll": -4.615,
  "gripper": 80.934
}
```

运动到初始姿态时，前 5 个关节会转换成弧度后调用 `vendor.moveit.arm.move_to_joint_state`。`gripper` 当前只记录，不通过该 joint-state 工具自动控制。

## 领域规则（重要）

- 手柄水平指向右（right）= 阀门关闭（closed）
- 手柄竖直指向下（down）= 阀门打开（open）
- 介于右与下之间 = 半开（half_open）

## 输出格式

`{"output": "<人类可读摘要>", "success": true, "detail": {<完整识别 JSON>}}`

## 已知边界

- 侧面视角下框可能标大、朝向可能误判（img_020 类）
- 坐标是像素坐标（相对 1920x1080）
- 奥比中光 335 在小于 0.2m 时深度可能无效或漂移；第一步必须用 `execute=false` 检查 `depth_m` 和 `depth_samples`
- 第一版运动只到预接近点，不直接拨动或旋转阀门
- `valve_vlm_control_trial` 是实验工具：VLM 只做上层动作选择，实际运动仍由几何计算、手眼标定和 SO-101 bridge 执行
