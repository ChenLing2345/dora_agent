# 用自己的策略控制抓取和放置

Kimi 通过 `choose_next` 选择步骤。任务定义把 `pick` 和 `place` 映射到 `object_operate_loop`，启动参数决定该工具使用的操作后端。导航、读表和阀门控制沿用各自技能。推理发生在动作后端，任务进度仍由 Harness 保存。这个入口目前连接 MuJoCo。

## 给已有模型接一个服务

如果已有推理进程，可以直接实现下面的 HTTP 契约。仓库也带了可运行的 [TorchScript 服务](examples/serve_policy.py)。它加载本地导出的模型，在独立环境安装 PyTorch、NumPy 和 Pillow 即可。模型文件需包含该 checkpoint 自己的图像预处理、文本编码、关节映射与反归一化。参考服务默认监听本机；跨机部署可用 SSH 端口转发。

```bash
# 终端一，使用装有 PyTorch 的模型环境，从本目录执行
python examples/serve_policy.py --backend vla --model /path/to/adapted-policy.pt --device cuda --port 8950

# 终端二，使用项目的物理仿真环境
MUJOCO_GL=egl adora-physics --planner fixture --speed 0 --manipulation vla \
  --policy-url http://127.0.0.1:8950/infer --directory ./out/vla-patrol
```

WAM 将两个终端的 `vla` 改为 `wam`，并指定对应权重。实机分支尚未接入这些控制器。

| 仿真发送 / 服务返回 | 约定 |
| --- | --- |
| 请求 | HTTP POST JSON。含 `version=1`、唯一 `id`（任务尝试编号和观测序号）、`backend`、`phase`、英文 `instruction`、`images.chest` 和 `images.wrist`（各自是 base64 JPEG）、`joint_names`、`q_rad`、`dt_s=0.1`。 |
| 关节 | 依次是 shoulder_pan、shoulder_lift、elbow_flex、wrist_flex、wrist_roll、gripper。单位为弧度，夹爪数值增大表示张开。 |
| 共同返回 | 回显 `id` 和 `backend`，`actions` 为 1 到 64 行，每行六个**绝对关节目标**。控制器检查当前要执行的第一行是否有限、在关节行程内，每个手臂关节单步变化不超过 0.15 rad，夹爪不超过 0.30 rad；执行 0.1 秒仿真时间后取新观测重新推理。 |
| WAM 额外返回 | `next_wrist_jpeg`，预测执行**第一行**后腕部相机看到的 RGB 图，base64 JPEG。下一轮把预测帧与实测帧缩到 64×48，记录 RGB 平均绝对误差。相机、视角和预测时刻需对齐。这一数值只作诊断。 |
| TorchScript 输入输出 | 调用 `forward(chest, wrist, q, instruction)`。两路图为 RGB float32、BCHW、范围 0–1，q 为 [1,6]。VLA 返回 [1,H,6]；WAM 返回同一个动作张量和下一帧腕部图 [1,3,h,w]。 |

**接具体 checkpoint 时，先核对它训练时学的动作。** 例如 OpenVLA 的演示用数据集统计量反归一化，某些权重输出末端位姿增量。如果接这种权重，适配器要把增量转到本机坐标系、求五轴机械臂可达的关节目标，并单独映射夹爪。SmolVLA 的多相机输入需要按训练时的相机名与顺序配对。WAM 则需要从对应时间步解码动作和腕部预测图。如果模型只预测未来视频，还需动作解码器或逆动力学模型才能接这个执行接口。官方原始 checkpoint 和原生服务协议需要各自的适配。[OpenVLA](https://github.com/openvla/openvla) · [SmolVLA](https://huggingface.co/docs/lerobot/main/smolvla) · [DreamZero](https://github.com/dreamzero0/dreamzero)

**谁决定成功。** 试提时，仿真检查两侧指垫接触、物体与夹爪的距离及视觉高度，满足条件后再切到搬运姿势。放置检查是否脱爪、入篮和相机可见。两条分支最终都经过 `PhysicalBackend.verify()`。超时、超限、过期响应和用满 120 次推理预算会给 Harness 一个失败原因。一个操作尝试最多发出 120 次策略推理；0.1 秒是仿真动作时长，实际频率还取决于模型推理和相机渲染。项目没有随附在这台车上训练过的抓取权重。

## 从 MuJoCo 示范微调 π0.5

几何控制器示范一次靠近手柄、合爪、抬升和入篮。采集器每 0.1 秒同时渲染胸部和腕部相机，保存当前关节角及下一周期的控制目标。每个 episode 单独保存抓取和放置两段；抓取、搬运或入篮检查失败的 episode 会丢弃。各 episode 的工具架和篮子停靠位置各自随机偏移，每个水平轴最多 6 mm。

以下命令在 Harness 目录运行。采集和巡检使用安装了 `.[physics]` 的环境。拟合与模型服务使用带 CUDA 的 PyTorch、兼容的 LeRobot PI0.5 实现、对应的 Transformers 补丁和 PaliGemma tokenizer。设置 `PI05_BASE` 和 `PI05_TOKENIZER` 指向本地基础模型与 tokenizer 目录。

```bash
# 仿真环境
MUJOCO_GL=egl python examples/pi05/collect.py --directory ./out/demos --episodes 12

# π0.5 模型环境
python examples/pi05/fit.py --base "$PI05_BASE" --tokenizer "$PI05_TOKENIZER" \
  --data ./out/demos --output ./out/fit --validation-seed 9
python -m examples.pi05.serve --base "$PI05_BASE" --tokenizer "$PI05_TOKENIZER" \
  --head ./out/fit/pi05-head.npz --port 8950

# 另一终端，仿真环境。新 seed 使用与训练不同的停靠位置。
MUJOCO_GL=egl adora-physics --planner fixture --manipulation vla \
  --policy-url http://127.0.0.1:8950/infer --speed 0 --dock-seed 24 --directory ./out/pi05-eval
```

双相机输入基础模型的 base 与 left_wrist 槽，缺失的第三视角用 mask 表示。五个手臂关节和夹爪按物理行程归一化，再离散化写进语言提示。这里使用一个简化的单步解码条件：初始动作噪声固定为零，只做一步 Euler 更新。视觉语言主干和动作专家主体冻结，拟合其原生动作输出层的前六行和偏置。以三条完整留出示范选择正则强度，闭环测试使用另外的 seed。应用该权重时需要相同的输入、解码与缩放约定。断开模型服务会让学习分支失败，不会悄悄切回几何抓取。
