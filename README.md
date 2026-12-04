# ADORA · 移动操作机器人 Agent

ADORA 把底盘导航和机械臂操作封装成工具，让 Kimi 根据用户指令组织巡检、观察和取放任务。Harness 管理工具参数、执行状态、验收证据与故障恢复，MuJoCo 提供机械臂、底盘、双相机和激光观测。仓库同时保留原 Dora 真机工程、固定任务基准与交互式 Agent 控制台。

[交互式 Agent](#输入指令再执行) · [Agent 执行流程](#一次抓取是怎样完成的) · [π0.5 实验](#π05-学会了哪一段) · [固定任务基准](#运行一次巡检) · [真机源码导读](COMPETITION.md)

## 输入指令再执行

交互入口启动后保持待命。用户输入“检查阀门，如果没打开就打开”“去仪表处读数”等指令，Kimi 将其解释为已有技能或已登记的组合技能。执行期间保留目标与已完成步骤；默认完成后留在原地，返航需要明确指令。

```bash
cd octos-deploy/adora-agent-harness
python -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[physics,test]'
MUJOCO_GL=egl adora-patrol --directory ./out/interactive --port 8917 --layout-seed 42
```

打开 http://127.0.0.1:8917/。未设置 KIMI_API_KEY 时终端会隐藏输入密钥。场内随机生成三个障碍物；规划器依据激光观测更新障碍信息。窗口显示全景、双相机、任务进度、模型输入输出、工具参数与验收结果。

| 能力 | 当前实现 |
| --- | --- |
| 自然语言任务 | Kimi 解析目标、对象状态和条件，编译到已有原语；支持运行时组合技能 |
| 阀门操作 | 先观察状态，再执行开启或关闭闭环；已经达到目标时跳过重复操作 |
| 随机障碍 | 可复现布局、激光扫描和 A* 路径规划；控制器处理执行期间的障碍 |
| 新视觉测量技能 | 隐藏内置读表后，模型编写受限测量程序，经独立渲染样例与留出检验通过后登记 |
| 运行记录 | 操作账本、物理快照与会话事件；基础 Harness 的 SQLite 恢复与交互会话续接分别实现 |
| 可选 VLA / WAM | 相同操作工具可切换到外部策略服务；π0.5 有小规模仿真实验，WAM 仅完成接口测试 |

新技能试验：启动命令追加 `--without-meter`，再输入读表要求。程序生成受限的点云测量表达式，不开放任意 Python 或电机代码。试验依赖已知仪表量程、几何约定和独立验收器；它不等于任意新物体都能自主学会操作。

交互模式可续接已完成会话，尚不支持任意活动任务断电后的完整世界恢复。下面的录像是此前固定任务基准的回放，不是新交互指令的实时录像。

## Dora 真机演示

[![真机片段：机械臂在桌边取物，底盘移动到下一处操作位置](docs/media/dora-hardware.gif)](docs/media/dora-hardware.mp4)

[观看完整真机视频 · 7 分 13 秒](docs/media/dora-hardware.mp4?raw=true)　原片 10 分 49 秒，按 **1.5 倍速**连续播放。上方动图节选了桌边取物、底盘移动和机械臂持物的画面。

## MuJoCo 任务回放

| Kimi 巡检与故障恢复 | π0.5 双相机抓放 |
| :--- | :--- |
| [![小车在四个工位间巡检，绕开运送途中的路障](docs/media/kimi-patrol.gif)](docs/media/kimi-patrol.mp4) | [![左侧胸部相机与右侧腕部相机记录抓起、运送和释放螺丝刀](docs/media/pi05-pick-place.gif)](docs/media/pi05-pick-place.mp4) |
| [观看完整巡检 · 2 分 10 秒](docs/media/kimi-patrol.mp4?raw=true) | [观看完整实验 · 1 分 06 秒](docs/media/pi05-pick-place.mp4?raw=true) |
| 开阀 → 读表 → 抓取 → 放置 → 返航。第一次试提时握力不足，恢复后抓稳；去篮子的途中遇到路障，重新规划路线。 | 到达工具架后，π0.5 读取双相机和关节角，控制夹爪抓住手柄。动图将胸部和腕部画面并排放大，完整录像保留了场地全景。 |

左侧使用 **Kimi 规划器和几何控制器**，录像中九个任务步骤全部完成，墙体、货架和临时路障接触计数为 0。右侧使用**固定规划器和真实 π0.5 权重**，取自独立停靠位置 seed 25。[逐轮验收数据](docs/pi05-validation.json) · [机械臂与工位建模图](docs/adora-workcells.jpg)

<details>
<summary>查看采用精细 CAD 模型的几何控制器对照结果</summary>

另一次固定规划器实验中，阀门铰链转过 83.7°，相机从橙柄画面估出 86.2°。第一次抓取因夹持力不足失败，第二次试提通过；小车绕过搬运途中出现的路障，将螺丝刀放入篮中并返航。这组测量来自 CAD 场景的独立运行。

</details>

## 一次抓取是怎样完成的

小车停在螺丝刀架前，任务进度里已经有了“到达工具架”的验收记录。Harness 将目标、当前观测和可以执行的步骤交给规划器。选择 Kimi 时，Kimi 用结构化工具调用选中 `pick`。运行时查到对应技能 `object_operate_loop`，校验参数，先写操作日志，再派发动作。

| 这一层决定什么 | 项目中发生的事 |
| --- | --- |
| 哪一步可以做 | LangGraph 运行任务图。前置步骤通过验收后，抓取才进入候选列表。当前巡检规定了工位次序，恢复分支允许规划器选择处理方式。 |
| 手怎样伸过去 | 默认控制器用胸部和腕部 RGB-D 定位红色握柄，解逆运动学，合爪并试提。也可给同一工具配置 VLA 或 WAM 服务，由模型根据画面和关节位置给出下一小步关节目标。 |
| 怎么知道拿稳了 | MuJoCo 检查两个指垫是否都接触手柄、物体是否在夹爪附近，相机点云检查握柄是否抬高。放置时另验物体是否已脱爪、落在篮内且相机可见。 |
| 这次没抓起来怎么办 | 在几何控制器的夹持力故障实验里，试提失败会生成故障原因。恢复工具把驱动力恢复、张爪、回观察位；再次验收后，任务图重新派发抓取。已完成的开阀、读表保留。 |

```mermaid
flowchart LR
  A[观测与已完成步骤] --> B[规划器选择可执行步骤]
  B --> C[记录操作意图]
  C --> D[执行技能]
  D --> E{传感器验收}
  E -->|通过| F[保存进度]
  F --> A
  E -->|可恢复| G[恢复工具]
  G --> C
  E -->|结果不明或超限| H[停车并记录原因]
```

## π0.5 学会了哪一段

从 MuJoCo 几何控制器采集了 12 条完整抓放示范。每条记录包含同一仿真时刻的胸部图、腕部图、五个手臂关节和夹爪角，以及下一控制周期的动作目标。9 条用来拟合，3 条整条留出。此次冻结视觉语言主干和动作专家主体，用 497 个训练观测更新 π0.5 原生动作输出层中的 6,150 个参数。控制器每次重新看图，只执行一小步，抓稳后交给原有搬运技能。

在上方的 seed 25 录像中，π0.5 为抓取给出了 105 次动作，为放置给出了 8 次。验收同时读到双侧指垫接触和手柄抬升，之后检测到脱爪并入篮。[抓起后的腕部原图](docs/pi05-pick-wrist.jpg) · [入篮后的胸部原图](docs/pi05-place-chest.jpg)

初次测试时，开阀留下的闭爪状态被带进抓取，而示范以张爪开始；该次用满 120 步仍未抓起。统一抓取入口后，原失败点 seed 24 和另两个未参与拟合的停靠位置 seed 25、26 均完成九步巡检。扰动范围仅覆盖工位附近每个水平轴 ±6 mm。WAM 通信测试使用可控测试策略，并未训练或评测 WAM 权重。[逐轮验收与动作数](docs/pi05-validation.json) · [采集、拟合和复现命令](octos-deploy/adora-agent-harness/POLICY.md)

## 运行一次巡检

从仓库根目录执行。下面的命令使用确定性规划器和几何控制器，适合第一次复现。它会注入夹爪驱动力不足和搬运途中出现路障两种故障。需要 Python 3.10+、可用的 OpenGL/EGL 渲染环境与 DejaVu Sans 字体。

```bash
cd octos-deploy/adora-agent-harness
python -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[physics]'
MUJOCO_GL=egl adora-physics --planner fixture --speed 0 --faults \
  --obstacle-leg point4 --directory ./out/patrol --port 8895
```

打开 [本地仿真界面](http://127.0.0.1:8895/)。运行时能看到全景、胸部和腕部相机，完成后页面切到录像。目录内的 `mission-result.json` 记录整轮结果，`verification-*.json` 保存各步的测量值。只想看任务决策和恢复分支时，可以安装基础依赖并运行 `adora-harness demo --faults --state-dir ./out/state-demo`，这条命令只做状态级测试。

**替换规划器**时，配置环境变量 `KIMI_API_KEY`，将 `--planner fixture` 改为 `--planner kimi`。**替换抓取和放置控制器**时，保留所选规划器，增加以下一组参数。模型服务独立运行，可以部署在另一台有 GPU 的机器上。[推理服务、输入输出与坐标约定](octos-deploy/adora-agent-harness/POLICY.md)

| 操作方式 | 参数 | 每次观测后谁给动作 |
| --- | --- | --- |
| 几何闭环（默认） | `--manipulation geometry` | 双相机定位、逆运动学和指垫接触控制 |
| VLA | `--manipulation vla --policy-url http://127.0.0.1:8950/infer` | 外部视觉语言动作策略 |
| WAM | `--manipulation wam --policy-url http://127.0.0.1:8950/infer` | 外部世界动作模型，另返回下一时刻腕部画面用于对照 |

## 源码入口

| 可以复查的内容 | 代码入口 |
| --- | --- |
| Kimi 怎么返回工具调用，如何限制候选步骤 | [planner.py](octos-deploy/adora-agent-harness/adora_harness/planner.py) |
| 如何恢复任务、避免未知动作被重复派发 | [runtime.py](octos-deploy/adora-agent-harness/adora_harness/runtime.py) · [storage.py](octos-deploy/adora-agent-harness/adora_harness/storage.py) |
| 九个步骤、工具参数、独立验收 | [mission.py](octos-deploy/adora-agent-harness/adora_harness/physics/mission.py) |
| A* 绕障、阀柄按压、手柄抓取和放置 | [skills.py](octos-deploy/adora-agent-harness/adora_harness/physics/skills.py) |
| 模型如何读传感器、发送关节目标 | [policy.py](octos-deploy/adora-agent-harness/adora_harness/physics/policy.py) |
| 原车 Dora 节点、地图、标定与任务入口 | [竞赛版本说明](COMPETITION.md) · [run_final_mission.sh](run_final_mission.sh) |

原车竞赛入口按预设计划运行，第一站只停靠。上面的开阀、双相机验收与可选学习策略属于后续 MuJoCo 任务链。模型权重和训练示范保留在本地；仿真所需的相机碰撞网格和本项目 CAD 外观网格随源码提供。真机部署、持久化能力与历史实验记录见 [Harness 说明](octos-deploy/adora-agent-harness/README.md)。
