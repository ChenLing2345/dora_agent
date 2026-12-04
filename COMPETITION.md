# dora_agent：Dora 小车具身智能 Agent 项目

这是 ADORA Nano 小车与 SO-101 1.14× 机械臂的工程源码备份：把**导航、拍照识别、抓取、放置**包装成可调用的工具，再用任务状态机把它们串成一轮巡检。Dora 负责启动节点和传递数据，视觉服务负责识别，传统导航、几何计算、运动学与驱动负责真正运动。

**本次按项目所有者的选择先上传源码。模型权重、样例数据、大型三维网格和预编译依赖暂留本地，不启用 Git LFS。代码、配置、地图、航点、标定和历史源码快照保留；因此远端仓库不是原始完整目录的字节级镜像。**

如果你熟悉端到端 VLA、世界模型或运动控制，但不熟悉 Agent，可以先记住一句话：

> **这里不是“大模型直接生成电机动作”，而是“大模型或任务程序提出一个有名字、有参数的请求，普通代码执行这个请求，再把结果返回”。**

本 README 依据 2026-10-17 小车备份中的实际入口与配置编写，整理于 2026-10-19。它区分“当前整轮真正使用的路径”“保留的示例/备用实现”和“未来迁移建议”。代码中部分旧注释、模板与部署副本不一致，不能只看函数名或说明文字判断当前行为。

## 阅读导航

- [1. 当前能做什么，不能据此声称什么](#1-当前能做什么不能据此声称什么)
- [2. 从端到端视角理解 Agent 的前置知识](#2-从端到端视角理解-agent-的前置知识)
- [3. 项目目录与应该优先看的代码](#3-项目目录与应该优先看的代码)
- [4. 大模型怎样调用 Python 函数](#4-大模型怎样调用-python-函数)
- [5. 从启动到返航：完整整轮执行链](#5-从启动到返航完整整轮执行链)
- [6. 导航如何真正让底盘运动](#6-导航如何真正让底盘运动)
- [7. 四个任务站的具体实现](#7-四个任务站的具体实现)
- [8. 部署、配置与安全运行](#8-部署配置与安全运行)
- [9. 失败、停止与已知限制](#9-失败停止与已知限制)
- [10. 能否迁移到 ROS 2](#10-能否迁移到-ros-2)
- [11. 上传范围、本地资源与访问权限](#11-上传范围本地资源与访问权限)

## 1. 当前能做什么，不能据此声称什么

当前自主入口是 [`run_final_mission.sh`](run_final_mission.sh)。它执行的是一份已经写好的巡检计划：

```text
机器人已摆在 start 附近
  → 初始化定位
  → point1：停留 2 秒，不按阀门
  → point2：识别六位数字
      └─ 失败时才到 point2_close 补拍
  → point3：抓螺丝刀，并检查原货架位置是否还存在目标
  → point4：依据标定好的篮子坐标放下物体
  → start：返航
```

| 事项 | 当前代码中的真实情况 |
| --- | --- |
| “阀门、仪表、抓取、放置”四类任务 | 四类相关代码均保留；当前整轮关闭了阀门物理操作，只导航到站停留 |
| 每一步是否由大模型临时决定 | 不是。当前整轮主要由 YAML 计划和 Python 状态机顺序执行 |
| 是否有真正的 function calling 示例 | 有，`skill_pack/arm_agent.py` 和随附 `octos_py` 展示了模型选工具、程序执行、结果回传的循环 |
| 这个示例是否就是整轮巡检的上层主程序 | 不是。它是机械臂取放演示，不能与当前固定巡检入口混为一谈 |
| 是否包含完整生产 Octos 主程序和视觉服务器源码 | 本备份未包含完整生产 Octos 上层运行时；也未找到 `10.0.0.113:8789` 视觉服务端实现 |
| 是否已经迁移到 ROS 2 | 没有。含相关框架、桥接示例和可迁移模块，不等于当前小车运行在 ROS 2/Nav2 上 |
| 是否属于端到端 VLA / 学习式世界模型运控 | 不是当前这条主路径。它是视觉识别 + 显式任务编排 + 几何/运动学/传统控制的组合 |
| 下载仓库能否立即运行真机 | 不能。部署路径、环境、外部服务、串口、地图、标定与现场布局均须恢复或重新配置 |

**这份 README 是源码解释和部署说明，不是本次重新完成真机测试的报告。** 上传与文档整理不触发底盘或机械臂运动。

## 2. 从端到端视角理解 Agent 的前置知识

### 2.1 先区分“决定做什么”和“怎样把动作执行出来”

可以用两种简化结构帮助理解，但不要把它们当作所有系统的严格分类：

```text
端到端策略的一种形式：
图像 + 语言 + 本体状态 → 学习到的策略 → 动作序列 → 控制器/机器人

本项目的主要形式：
语言请求或固定计划 → 工具名 + 参数 → 技能程序
                                  ↓
                   识别、几何、规划、反馈检查、驱动
                                  ↓
                         状态/结果 → 下一步任务
```

例如，“去仪表前读出数字”可以拆成两个高层工具：

1. `navigate_to_waypoint(waypoint="point2")`：只管把底盘送到指定航点，并等待导航结果。
2. `meter_detect()`：在当前停靠位置移动机械臂到观测姿态、拍照、调用视觉服务、整理数字。

工具内部可能有几百行代码、多个进程和几次重试。模型不需要逐行控制这些细节。模型面向的是“能力接口”，控制程序面向的是“传感器、坐标系、执行器”。

### 2.2 几个容易混在一起的词

| 名词 | 通俗理解 | 本项目中的对应物 |
| --- | --- | --- |
| LLM | 处理语言和上下文、生成后续内容的模型 | 取放示例默认连接本地 Ollama 的 `qwen3:8b` |
| VLM | 能根据图像和文字进行识别/推理的模型或服务 | 仪表、物体和阀门技能访问的视觉 HTTP 服务；具体服务端模型不能从本备份确认 |
| Tool | 对外暴露的一个“可调用能力”：名字、说明、参数约定、执行实现 | `navigate_to_waypoint`、`meter_detect`、`object_operate_loop` |
| JSON Schema | 参数的机器可读说明书 | 参数是字符串还是数字、必填项、允许的枚举值 |
| Function calling | 模型输出结构化工具请求，宿主程序分发并执行，再返回结果的协议 | 示例中的 `tool_calls` 与 `ToolRegistry` |
| Agent | 围绕模型运行的程序系统，不等于模型本身 | 保存消息、提供工具、解析调用、执行工具、追加结果、决定是否继续 |
| Skill | 一包可部署的能力实现 | `manifest.json`、`main`、`SKILL.md`、数据流与任务代码 |
| Bridge | 把一种接口翻译成另一种接口的适配层 | 将 HTTP 工具请求转换成 Dora 命令或导航 CLI 调用 |
| Dora node / dataflow | 独立运行的节点 / 规定节点与连接方式的配置 | 相机节点、任务节点、规划器、硬件节点，以及对应 YAML |
| 状态机 | 明确规定“现在做什么、成功后去哪、失败后去哪”的普通程序 | `patrol_nodes/state_machine.py` |
| FK / IK | FK：关节角算末端位置；IK：目标末端位置反求关节角 | RGB-D 坐标变换、锁定 wrist roll 的抓取求解 |

不要把三个“模型”混淆：**语言/视觉模型**负责语义；**MuJoCo 机器人模型**描述连杆和关节几何；**学习式世界模型**预测环境动态。这里用 MuJoCo 做 FK/IK，并不意味着使用了学习式世界模型规划。

### 2.3 为什么需要结果反馈

发出“导航到 point3”的请求，不代表已经到达；发出“闭合夹爪”的命令，也不代表夹住了物体。

因此系统至少有三种不同的成功：

- **接口成功**：HTTP 请求被接收了。
- **执行成功**：导航到达、关节接近目标等执行条件满足。
- **任务成功**：目标真的被取走、数字真的读对、物体真的落入篮子。

当前代码对这三层的验证程度不同。理解这些差别，比记住“Agent”“闭环”等名称更重要。

## 3. 项目目录与应该优先看的代码

```text
dora_agent/
├── README.md                         本文：总览、原理与部署边界
├── BACKUP_MANIFEST.md                 原始备份来源与范围
├── run_final_mission.sh               最终自主整轮入口
├── run_keyboard_mission.sh            键盘导航备用入口
├── meter_config.yaml                 原机器人用户目录中的仪表配置
├── object_config.yaml                原机器人用户目录中的抓放配置
├── valve_config.yaml                 原机器人用户目录中的阀门配置
├── .octos/skills/                     现场已安装的 Skill 快照，优先阅读
│   ├── adora-nano-patrol/             整轮巡检与报告
│   ├── adora-nano-navigation/         导航工具适配器
│   ├── adora-nano-meter-detect/       数字识别
│   ├── adora-nano-object-operate/     螺丝刀抓取与放置
│   └── adora-nano-valve-operate/      阀门及共享相机/几何模块
├── adora_nano_dora_navigation/        导航、定位、底盘、雷达、地图、航点
├── octos-deploy/
│   ├── octos-dora-bridge/             HTTP ↔ Dora 桥接与数据流
│   ├── moveit-arm-dora-node/          机械臂工具分发与 Agent 示例
│   ├── rebot-hw-dora-node/            实机后端与 LeRobot 适配
│   ├── dora-moveit2/                  规划、运动学、轨迹与模型资源
│   ├── adora-nano-*-skill/            开发/部署副本，可能早于已安装版本
│   └── pyorbbecsdk/                   深度相机 SDK 源码，预编译库暂留本地
├── dora-main/                        Dora 框架源码快照
├── calibrate-so101/                  机械臂标定相关代码和数据
├── final_entrypoints/                最终入口副本与现场提示词
├── navigation_backup_*/              导航迭代历史快照
├── samples/                          示例代码/Notebook，权重与样例数据暂留本地
└── LOCAL_ASSETS_MANIFEST.json         暂未上传资源的路径、大小和 SHA-256
```

源码阅读建议从上往下：

1. [`run_final_mission.sh`](run_final_mission.sh)：先看实际启动了谁。
2. [`patrol_task.yaml`](.octos/skills/adora-nano-patrol/dataflows/patrol_task.yaml)：确认实际站序、开关、参数和失败策略。
3. [`state_machine.py`](.octos/skills/adora-nano-patrol/patrol_nodes/state_machine.py)：看站与站怎样衔接。
4. [`runner.py`](.octos/skills/adora-nano-patrol/patrol_nodes/runner.py)：看工具怎样变成子进程调用。
5. 各 Skill 的 `main` 与 `orchestration.py`：看单站如何完成。
6. 导航数据流、机械臂桥接、硬件后端：最后看运动指令怎样到达电机。

**版本判断原则：** 说明当前整轮时，以根目录入口、`.octos/skills/` 已安装实现和实际生效配置为准。不要用 `octos-deploy/*-skill/skill/` 的旧副本替代它，也不要把 `navigation_backup_*` 当作主运行目录。保留历史快照是为了追溯，不代表要同时启动它们。

## 4. 大模型怎样调用 Python 函数

### 4.1 模型不会隔空执行 Python，也不会自动认识你的类

假设程序里有一个函数：

```python
def navigate_to_waypoint(waypoint):
    ...  # 参数检查、请求导航、等结果
```

仅仅定义这个函数，模型**不会自动知道它存在**。开发者还要做两件事：

1. 把“工具叫什么、能做什么、接受哪些参数”提供给模型。
2. 在宿主程序中建立“这个名字对应哪个函数/对象/可执行文件”的映射。

本项目的导航 [`manifest.json`](.octos/skills/adora-nano-navigation/manifest.json) 包含如下参数约定（节选）：

```json
{
  "name": "navigate_to_waypoint",
  "input_schema": {
    "type": "object",
    "properties": {
      "waypoint": {
        "type": "string",
        "enum": ["start", "point1", "point2", "point3", "point4"]
      }
    },
    "required": ["waypoint"],
    "additionalProperties": false
  }
}
```

模型看到的是这样的接口描述，而不是 Python 函数指针、进程内存或电机寄存器。工具说明越清楚，模型越容易选择正确能力；但说明书不是安全机制，执行端仍需检查参数和当前状态。

注意一个实际差异：**当前导航 `main` 和巡检计划还支持 `point2_close`，但这份 manifest 的枚举没有它。** 固定巡检通过子进程调用它可以走到实现；严格按照该 schema 暴露给模型时，这个额外航点没有被完整声明。这是需要后续统一的接口差异，本次发布不擅自改动运行逻辑。

### 4.2 “只能输出文本”与 function calling 不矛盾

模型本质上生成 token。工具调用不是让模型突然拥有执行 Python 的能力，而是让生成结果遵守某种协议。

在随附示例采用的兼容聊天接口中，宿主程序向模型发送 `messages` 和工具 schema，响应可包含 `tool_calls`。一个**说明协议用的示例**是：

```json
{
  "tool_calls": [{
    "id": "call_example_1",
    "type": "function",
    "function": {
      "name": "navigate_to_waypoint",
      "arguments": "{\"waypoint\":\"point2\"}"
    }
  }]
}
```

其中 `arguments` 仍然可以是 JSON 字符串。SDK 将响应组织成对象，宿主程序读取名字并解析参数。**这不是在一段随意的自然语言中搜索“导航”“point2”两个关键词后就驱动车辆。** 它使用明确字段；如果模型不支持这种协议，另一种方案才是让模型输出约定格式再自行解析，但解析和执行仍然属于普通程序。

下面是解释原理的伪代码，不是应直接接到实机上的新增实现：

```python
registry = {"navigate_to_waypoint": navigate_to_waypoint}
name = response.tool_calls[0].function.name
args = json.loads(response.tool_calls[0].function.arguments)

# 真实系统还需校验允许的工具、参数、权限、机器人状态等。
handler = registry[name]
result = handler(**args)
```

这里的关键动作是最后两行：**查字典得到函数对象，再由 Python 解释器调用它。** 不需要 `eval()` 执行模型生成的任意代码，也不应该把自由文本直接拼成 shell 命令。

### 4.3 仓库里可以逐行对照的真实实现

[`arm_agent.py`](octos-deploy/moveit-arm-dora-node/skill_pack/arm_agent.py) 是最直观的入门例子，注册了四个工具：

- `get_ball_position`：获取目标物位置。
- `get_plate_position`：获取放置位置。
- `pick_at(x, y)`：执行抓取。
- `place_at(x, y)`：执行放置。

它定义 `_Fn(Tool)`，把说明和真实函数绑定到同一个对象中：

```python
class _Fn(Tool):
    def __init__(self, name, desc, schema, fn):
        self._n, self._d, self._s, self._fn = name, desc, schema, fn

    def execute(self, args):
        return ToolResult(output=str(self._fn(**(args or {}))))
```

例如 `pick_at` 注册时，`fn` 是调用 `arm_skills.pick_at(x, y)` 的 lambda。模型请求 `pick_at` 后：

```text
ToolRegistry.get("pick_at")
  → 找到 _Fn 对象
  → tool.execute({"x": ..., "y": ...})
  → self._fn(**args)
  → arm_skills.pick_at(x, y)
  → 机械臂桥接接口
```

这就是“模型调用 Python 类”的实际含义：**模型选择一个公开名字，程序找到已经创建好的对象，调用对象的方法。** 模型并没有进入这个类的内部，也没有负责实例化所有硬件对象。

对照源码：

- [`octos_py/tools.py`](octos-deploy/moveit-arm-dora-node/skill_pack/octos_py/tools.py)：工具注册表、名字检索、schema 转换。
- [`octos_py/provider.py`](octos-deploy/moveit-arm-dora-node/skill_pack/octos_py/provider.py)：发送工具描述，从模型响应中取出调用。
- [`octos_py/agent.py`](octos-deploy/moveit-arm-dora-node/skill_pack/octos_py/agent.py)：消息循环、工具参数处理、执行回调和结果回传。
- [`arm_agent.py`](octos-deploy/moveit-arm-dora-node/skill_pack/arm_agent.py)：把以上部件装配起来；示例默认最多 15 次循环、600 秒。

### 4.4 执行结果怎样回到模型

模型提出调用后，程序执行工具，把结果作为与 `tool_call_id` 对应的工具消息追加到对话，再请求模型生成下一步。

```text
用户：把红球放到绿盘
  → 模型：调用 get_ball_position
  → 程序：执行函数，返回坐标
  → 模型：调用 get_plate_position
  → 程序：执行函数，返回坐标
  → 模型：调用 pick_at，参数来自刚才的结果
  → 程序：执行抓取并返回结果
  → 模型：调用 place_at
  → 程序：执行放置并返回结果
  → 模型：向用户总结
```

上述是工具循环的示意，不是本次实机记录。模型的“理解”表现为：根据语言、工具说明和返回结果选择下一次输出。它是否真的选对坐标、是否漏掉步骤，必须由实际返回、约束和测试判断，不能仅靠一句系统提示词保证。

### 4.5 当前巡检工具用的另一种封装：进程协议

现场技能不一定是同一个 Python 进程里的函数。很多技能的对外入口是一个可执行的 `main`，协议为：

| 通道 | 内容 |
| --- | --- |
| 命令行 `argv[1]` | 工具名，例如 `object_operate_loop` |
| 标准输入 stdin | JSON 参数，例如 `{"phase":"pick","target_object":"screwdriver"}` |
| 标准输出 stdout | 日志，以及含 `success` 字段的 JSON 结果 |
| 执行结束 | 调用方取回结果，决定下一步 |

[`runner.py`](.octos/skills/adora-nano-patrol/patrol_nodes/runner.py) 中实际使用 `subprocess.Popen([main_path, tool], ...)`，然后 `communicate(json.dumps(params), timeout=...)`。它从 stdout 中取**最后一个含 `success` 字段的 JSON 对象**，归一化为：

```json
{
  "output": "人类可读的摘要",
  "success": true,
  "detail": {"state": "具体状态"}
}
```

这是本项目的工具结果封装，`detail` 会随工具而变化；不是说每个工具都返回同一份字段。多个 `main` 最后总是 `exit 0`，所以不能只看退出码就宣称任务成功。

**Python 函数工具与进程工具在概念上相同：输入是受约束参数，输出是结构化结果，执行权掌握在宿主程序中。**

## 5. 从启动到返航：完整整轮执行链

### 5.1 两种上层入口必须区分

```mermaid
flowchart TD
    A[语言请求 + 工具描述] --> B[Agent / 模型工具调用循环]
    B --> C[Skill main 入口]
    D[run_final_mission.sh 固定入口] --> E[run_patrol]
    E --> F[YAML 计划 + Python 巡检状态机]
    F --> C
    C --> G[导航 / 仪表 / 抓取 / 放置技能]
    G --> H[HTTP Bridge + Dora 节点]
    G --> V[视觉 HTTP 服务]
    H --> I[规划 / IK / 轨迹 / 硬件驱动]
    I --> J[机器人与反馈]
    J --> H
```

左上方说明 Agent 可以如何接入工具；当前固定整轮走的是 `run_final_mission.sh → run_patrol` 这一支。不要把两条支路理解为每一步都会同时经过模型。

### 5.2 启动脚本先保证运行条件

[`run_final_mission.sh`](run_final_mission.sh) 大致按以下顺序执行：

1. 检查是否已有巡检任务，避免重复启动整轮。
2. 检查机械臂 bridge 的 `8768/healthz`，必要时启动桥接数据流；失败时警告，站内技能还有自愈尝试。
3. 检查导航 bridge 的 `8769/healthz` 和底盘节点数量，要求底盘节点只有一个；必要时重建导航数据流。
4. 检查视觉服务 `8789/healthz`，当前脚本在不可用时只警告，不取消全部导航。
5. 用 `dora-localize start --no-wait` 注入初始定位，并等待就绪。
6. 启动 worker，将 `{"from_station":0,"dry_run":false}` 交给巡检 `main run_patrol`。

**初始化定位不是导航到起点。** 它相当于告诉定位系统“机器人现在在这里”。只有机器人实际已摆在对应位置附近时才合理；在任意位置运行它会造成坐标与现实不符。

### 5.3 `run_patrol` 进入 Dora，但站间不是靠模型聊天驱动

巡检 [`main`](.octos/skills/adora-nano-patrol/main) 将参数写入 `/tmp/patrol_params.json`，前台执行 `dora run patrol_task.yaml`。数据流主要包含：

- `keepalive`：转发定时事件，并处理生命周期结束。
- `patrol_orchestration`：装配计划、预检、状态机、子进程调用器和报告逻辑。

[`orchestration.py`](.octos/skills/adora-nano-patrol/patrol_nodes/orchestration.py) 在首次输入事件后执行整轮阻塞流程。站与站的衔接主要是：

```text
启动本站导航子进程 → 等它退出并读结果
  → 启动本站任务子进程 → 等它退出并读结果
  → 记录报告 → 检查停止标志 → 下一站
```

Dora 在这里提供进程生命周期和事件基础设施。**站间顺序主要由同一个 Python 进程中的控制逻辑决定，不是每个站都靠 Dora 消息传递，也不是多个 LLM Agent 在协商。**

### 5.4 当前真正生效的计划

计划加载优先级是：

```text
PATROL_PLAN_FILE 指定文件
  > patrol_task.yaml 内嵌 PATROL_PLAN_YAML
  > patrol_plan_template.yaml 兜底模板
```

因此，只修改模板不一定会影响实际运行。当前内嵌计划如下：

| 顺序 | 站点与导航目标 | 本站任务 | 站内超时 / 重试 |
| --- | --- | --- | --- |
| 1 | `valve → point1` | `task_enabled: false`，只停留 2 秒 | 不执行阀门工具 |
| 2 | `meter → point2` | `meter_detect({})` | 180 秒 / 0 次 |
| 条件补拍 | `meter_close → point2_close` | 仅在 `meter` 没成功时再次读数 | 180 秒 / 0 次 |
| 3 | `screwdriver → point3` | `object_operate_loop`，`phase=pick`、`target_object=screwdriver`、`max_attempts=2` | 240 秒 / 巡检层 0 次 |
| 4 | `basket → point4` | 同一工具，`phase=place`、`max_attempts=2` | 120 秒 / 巡检层 0 次 |
| 最后 | `start` | 返航 | 采用导航相关策略 |

“工具内部最多 2 次尝试”和“巡检层重试 0 次”是两个层级，不矛盾。当前多数站失败后采用 `skip`，所以“整轮走完”不等于“每站任务都成功”。

### 5.5 正常路径的底层工具调用顺序

以下是从配置推导的**成功路径示意**，省略日志、健康检查、状态轮询和照片归档，不是一次真实运行的记录：

```text
1. navigation/main navigate_to_waypoint  ← {"waypoint":"point1"}
2. 停留 2 秒；不调用 valve_operate_loop
3. navigation/main navigate_to_waypoint  ← {"waypoint":"point2"}
4. meter/main meter_detect               ← {}
5. meter 成功，因此跳过 point2_close 的导航和读数
6. navigation/main navigate_to_waypoint  ← {"waypoint":"point3"}
7. object/main object_operate_loop       ← {"phase":"pick","target_object":"screwdriver","dry_run":"none","max_attempts":2}
8. navigation/main navigate_to_waypoint  ← {"waypoint":"point4"}
9. object/main object_operate_loop       ← {"phase":"place","target_object":"screwdriver","dry_run":"none","max_attempts":2}
10. navigation/main navigate_to_waypoint ← {"waypoint":"start"}
```

这里实际是 8 次子工具调用；停留和条件判断不是工具调用。如果 point2 读数失败，额外执行 `point2_close` 导航和一次 `meter_detect`。

整轮结束后写 `/tmp/patrol_result.json`，巡检数据流退出，`main` 读取结果并输出 envelope。导航与机械臂常驻 bridge 不因为一个站任务结束就都退出。

## 6. 导航如何真正让底盘运动

入口文件：

- [导航 Skill main](.octos/skills/adora-nano-navigation/main)
- [持久导航数据流](adora_nano_dora_navigation/apps/adora_nano_navigation/adora_nano_persistent_navigation.yml)
- [航点文件](adora_nano_dora_navigation/apps/adora_nano_navigation/waypoints.yaml)
- [底盘节点目录](adora_nano_dora_navigation/chassis/feetech_kiwi_chassis_dora_node)

### 6.1 从工具名到目标位姿

假设请求参数为 `{"waypoint":"point2"}`：

1. Skill 校验名称是否在允许集合中，检查地图上的目标点是否安全。
2. 检查导航 bridge 和当前定位状态，包括位姿是否足够新。
3. 记录旧 `goal_id`，然后向 `8769` 的 `/tools/vendor.adora.nano.navigation.go_to_named` 发送 `{"args":{"waypoint":"point2"}}`。
4. 导航适配器调用 `dora-nav point2`，读取航点并通过命令 FIFO 交给常驻导航系统。
5. Skill 持续查询状态，等待**新目标**的结果，避免把上一次的 `REACHED` 当成本次成功。

`QUEUED` 只表示目标进入系统，不表示到达。当前工具轮询间隔默认 0.5 秒，内部等待上限默认 210 秒；`REACHED` 才是导航成功终态。

### 6.2 从位姿到速度，再到电机

```text
激光扫描 + 底盘里程计
  → 定位：估计机器人在地图中的位置和朝向
  → 全局规划：在地图上找通路（A*）
  → 局部控制：根据当前位置和局部障碍生成底盘速度（RPP）
  → 速度平滑与安全监督
  → 底盘运动学：车体速度分解为三个轮子的速度
  → Feetech 驱动写入电机，读取反馈形成里程计
```

这里没有让模型每 50 毫秒输出一次轮速。任务层发目标，导航与驱动层维持更高频率的控制。当前数据流中局部规划约 10 Hz，速度平滑约 20 Hz。

三轮底盘中的一种具体换算形式为：

```text
轮速指令 = (-sin(轮子安装角) × vx + cos(轮子安装角) × vy) × 13350
           + wz × 1660
```

当前实现使用三个安装角和对应电机 ID，再做限幅并写速度寄存器。系数属于这台机器的实现/标定，不能拿到另一台车上直接照用。

### 6.3 到达位置不等于抓取对准

当前监督器的到达判据包含约 3.8 cm 位置误差、约 5° 朝向误差和稳定保持要求。它确认的是**估计底盘位姿达标**，并不直接确认夹爪与螺丝刀对准。

因此抓取仍需要相机观测、深度和手眼标定；固定篮子坐标的放置则尤其依赖停靠重复性。定位误差、底盘朝向误差、相机外参误差都会传到末端操作。

## 7. 四个任务站的具体实现

### 7.1 阀门站：代码保留，但当前整轮不按压

源码入口：[阀门任务 orchestration](.octos/skills/adora-nano-valve-operate/valve_task_nodes/orchestration.py)，配置：[valve_config.yaml](valve_config.yaml)。

当前计划中的 `task_enabled: false` 直接跳过物理阀门任务。根配置中的 `press_calibration_verified` 也为 `false`。因此，报告中该站导航/停留成功，**不能解释为已经把阀门打开**。

保留的阀门能力大致为：

```text
到观测姿态 → 拍照 → 识别阀门状态与把手位置
  → 图像交叉检查与按压点选择
  → RGB-D + 手眼标定 + FK 得到基座系位置
  → 根据状态决定是否按压、按多深
  → 标定门槛检查 → 求关节角 → 执行动作
  → 再拍照确认状态
```

规则决策可以区分已开、关闭和半开等状态；还保留了视觉决策相关路径。不能因为有视觉服务就断言每次动作都由 VLM 规划。更不能为了“跑通演示”把标定标志改成 `true`：该标志表达的是现场验证结论，不是解除报错的快捷开关。

### 7.2 仪表站：VLM 识别数字，程序负责流程与格式约束

源码入口：[meter orchestration](.octos/skills/adora-nano-meter-detect/meter_task_nodes/orchestration.py)，配置：[meter_config.yaml](meter_config.yaml)。

一次 `meter_detect()` 内部不是一句“让模型读数”这么简单：

1. 检查/尝试恢复机械臂 bridge。
2. 打开夹爪，必要时把五个关节移到观测姿态，读取关节反馈确认到位。
3. 等待稳定，向相机节点发带请求标识的拍照命令。
4. 等待对应的图像结果，读取 JPEG，并通过 multipart HTTP 上传给 `/detect-meter`。
5. 解析响应，规范化并校验六位数字格式。
6. 正面读数失败时，尝试配置中的左右转头角度 `-10°`、`+10°` 再拍。
7. 单站仍失败，巡检层才可能导航到 `point2_close` 再运行一次技能。

原观测姿态的五个关节角为 `[0, -85, 0, 85, 0]` 度，拍照稳定等待配置为 5 秒。这些是原机设置，不是通用机器人参数。

这里有两层“换个角度”：**技能内部转动机械臂**，以及**巡检层移动底盘到更近航点**。VLM 本身不负责发轮速，也不负责连接串口。

程序接受一串六位数字或六个单独数字等约定返回，做格式处理；这只能证明“形式上得到一个六位数”，不能单凭格式证明读数语义正确。视觉服务器具体使用什么模型、提示词和后处理，本备份不足以确定。

### 7.3 抓取站：视觉选目标，几何把像素变成动作

源码入口：[object orchestration](.octos/skills/adora-nano-object-operate/object_task_nodes/orchestration.py)、[grasp_geometry.py](.octos/skills/adora-nano-object-operate/object_task_nodes/grasp_geometry.py)、[共享几何模块](.octos/skills/adora-nano-valve-operate/valve_task_nodes/geometry.py)。

当前整轮传入 `phase=pick` 和 `target_object=screwdriver`。主要流程如下：

**第一步：准备观测。** 检查抓取与携带姿态的标定标志，打开夹爪，移到观测姿态，拍摄 RGB-D。

**第二步：请求物体检测。** 上传图像到历史命名的 `/detect-cola` 接口，同时传目标物参数。接口名虽然还写着 cola，当前目标可以是 screwdriver；程序对 `colas` / `objects` 等返回结构做兼容处理。

**第三步：选抓取像素。** 当前已标定螺丝刀分支由检测框构造抓取点，例如横向取框中心、纵向取框高度约 45% 处。此分支通常不需要再调用通用 `/plan-object-action` 去决定抓取动作。

**第四步：从二维像素恢复三维点。** 深度提供距离，内参把像素反投影到相机坐标系：

```text
Z = 深度值换算成米
X = (u - cx) × Z / fx
Y = (v - cy) × Z / fy
```

再结合眼在手上的标定和当前关节角：

```text
基座系目标点 = 基座到夹爪的变换 FK(q)
               × 夹爪到相机的手眼变换
               × 相机系目标点
```

也就是说，VLM 输出的检测框本身不是可执行的机器人三维坐标。**深度、内参、手眼标定、关节反馈、坐标变换**共同搭起了从图像到运动的桥梁。

**第五步：补偿与接近。** 当前配置包含沿光轴向物体内部的 18 mm 中心补偿、Z 方向补偿、接近距离，以及现场修正。接近点沿相机光轴退让，不应一律解释为“垂直向上抬 8 cm”。

**第六步：近距离重新观测。** 先到接近点，等待关节到位、相机稳定，再抓一帧。当前分支通过 OpenCV 对红/橙/黄手柄做颜色区域精修，并应用配置中的像素与三维偏移。它不是全流程都只依赖一次 VLM 判断。

**第七步：求关节角并执行。** `solve_locked_roll_joints()` 复用阀门几何中的求解方法：用 MuJoCo 做几何计算、SciPy 优化前四个关节，锁定第五个腕部滚转角。随后 `_move_locked()` 向 bridge 的 `vendor.moveit.arm.move_to_joint_state` 发送关节目标。

**第八步：闭爪、回到携带姿态、复核原货架。** 代码等待关节/夹爪反馈，并重新拍摄原货架位置，检查目标是否仍占据原位置。失败时可以在 `max_attempts` 限制内重新尝试。

这里必须准确理解验证含义：**原位置看不到物体，是“取走”的间接证据，不是夹爪持物的绝对证明**；物体也可能掉落。夹爪宽度达到命令值同样不是持物检测。

确认该分支成功后，写 `/tmp/object_carry_state.json`，记录 `picked`、目标名、时间和运行标识，供放置站检查。

### 7.4 机械臂关节目标如何到电机

从抓取程序向下，链路是：

```text
目标三维点 → 本地 IK 求出关节角
  → HTTP :8768 工具请求
  → octos_spec_bridge 转为 Dora 命令
  → moveit_arm_node 按动词名找到处理方法
  → planner 生成轨迹
  → trajectory_executor 定时输出关节命令
  → rebot_hw_node / LeRobotBackend
  → 角度、方向、零偏、夹爪单位转换
  → robot.send_action(...) → 串口/舵机
```

[`moveit_arm_node/node.py`](octos-deploy/moveit-arm-dora-node/moveit_arm_node/node.py) 也使用“名字 → 处理函数”的注册分发。这一层名字形如 `vendor.moveit.arm.move_to_joint_state`，与最上层 `object_operate_loop` 的技能粒度不同。

当前 [SO101 硬件数据流](octos-deploy/octos-dora-bridge/dataflows/SO101_1.14x-hw-bridge.yaml) 中，轨迹执行 tick 为 50 ms，硬件 tick 为 20 ms。[LeRobot 后端](octos-deploy/rebot-hw-dora-node/rebot_hw_node/lerobot_backend.py) 再把桥接层的单位转换成硬件接口需要的表示。

特别注意：当前配置 `PLANNER_TYPE: simple` 使用简化关节插值，**不能把目录名 `dora-moveit2` 理解为已经具备完整 ROS 2 MoveIt 2 的碰撞规划能力**。本条运行路径不是完整环境碰撞检测的替代品。

### 7.5 放置站：当前使用固定标定篮子坐标

当前整轮调用的是 `phase=place`，进入 `_run_place()`：

1. 确认篮子标定标志有效。
2. 检查携带记录：目标一致、`picked=true`、时间在 1200 秒内。
3. 读取配置中的篮子位置，执行锁定 wrist roll 的关节运动，等待反馈到位；最多两次尝试。
4. 打开夹爪，等待，清除携带记录。
5. 返回观测姿态，报告 `DONE` 与 `placed=true`。

原机配置的篮子目标是基座坐标系中的约 `(0.350831, 0.177012, 0.340000)` 米。它不是从当前图像实时重新检测出来的世界坐标；底盘停得不准时，固定落点也会偏。

**当前 `phase=place` 路径没有在释放后再用 VLM 确认物体在篮子里。** 其他通用流程中存在视觉验证代码，不代表这一实际分支使用了它。

携带文件虽然写入 `run_id`，当前检查主要使用目标、picked 标志与时间窗口，并没有严格把它绑定到当前整轮的唯一运行标识。恢复异常任务时应检查残留状态，不能把一份旧记录当成实时持物传感器。

## 8. 部署、配置与安全运行

### 8.1 获取源码与理解缺失资源

本次是源码版，不使用 Git LFS。具备组织仓库权限后执行：

```bash
git clone git@github.com:810g/dora_agent.git
cd dora_agent
git status
```

SSH 身份必须具有该私有仓库的访问权限。需要恢复真机、仿真或样例时，向项目维护者获取 [本地资源清单](LOCAL_ASSETS_MANIFEST.json) 中相应资源，放回相同相对路径，并核对 SHA-256。预编译库必须匹配目标架构，也可按各依赖项目说明重新构建/安装。原完整备份位于维护机器的 `/mnt/sda/cl/dora_agent`；这个本机路径不会在其他成员机器上自动存在。

不要把成功 `git clone` 理解为环境、模型和数据已全部准备好。尤其是机器人 XML/URDF 可能引用暂未上传的网格，仿真加载前需要补齐。

### 8.2 备份目录与原机器人部署目录不是一回事

原机器人使用 `/home/HwHiAiUser`，多个脚本和数据流中写有绝对路径，例如：

```text
/home/HwHiAiUser/.octos/skills/...
/home/HwHiAiUser/adora_nano_dora_navigation/...
/home/HwHiAiUser/octos-deploy/...
/home/HwHiAiUser/.conda/envs/gosim/bin/python
```

把仓库克隆到任意位置，或者把文件夹改名为 `dora_agent`，**不会自动改写这些路径**。根目录 `object_config.yaml` 等文件，在原机对应的是用户 HOME 下的文件，不是所有技能都会相对仓库根目录寻找它们。

部署到新机器时，需要有意识地选择“恢复原布局”或“逐项调整路径并验证”；不要不加检查地全局替换所有历史文件，也不要直接覆盖已有机器人配置。本仓库没有声称提供一键可移植安装器。

### 8.3 环境和外部依赖

| 类别 | 需要检查的内容 |
| --- | --- |
| 系统与硬件 | 原机软硬件环境、CPU 架构、USB/串口权限、雷达、三轮底盘、SO-101 1.14×、RGB-D 相机 |
| Dora | 实际部署 CLI / Python API / Rust 节点版本相容；`dora-main` 是源码快照，不代表系统已安装该版本 |
| Python 环境 | 原配置引用 `gosim`、`adora`、`orbbec-cam` 等环境；检查解释器与各子项目依赖，不存在一个覆盖全部目录的顶层 requirements |
| 导航 | 导航程序已构建、地图和航点对应、雷达及底盘反馈正常、定位可初始化 |
| 机械臂 | Bridge、轨迹执行、LeRobot/Feetech 后端、关节零偏、串口与标定目录正确 |
| 视觉服务 | 可访问配置的 `http://10.0.0.113:8789`；需要另行准备服务端，仓库中的客户端不等于服务本身 |
| 视觉几何 | 相机内参、深度单位、手眼外参、机器人模型和现场偏移重新核对 |
| 现场布局 | 保存地图、航点、目标物、篮子相对位置与原标定一致，否则需要重新建图/采点/标定 |

可继续阅读各子项目原有说明，例如 [bridge README](octos-deploy/octos-dora-bridge/README.md)、[SO101 说明](octos-deploy/octos-dora-bridge/RUNNING_SO101.md)、[导航 README](adora_nano_dora_navigation/README.md)。其中也可能包含演示或旧部署路径，必须与本次实际数据流对照。

### 8.4 几个重要配置入口

| 配置 | 用途与注意事项 |
| --- | --- |
| `patrol_task.yaml` 内嵌计划 | 站序、任务开关、超时、失败处理；当前主要生效计划 |
| `waypoints.yaml` | 底盘地图系中的 x/y/yaw，不是机械臂基座系坐标 |
| 根目录 `object_config.yaml` | 原机 HOME 下的有效抓放参数快照，包含现场标定与修正 |
| Skill 内 `object_config.yaml` | 兜底版本，与根配置并不完全相同 |
| 根目录 `meter_config.yaml` | 观测姿态、扫描角度、视觉地址 |
| 根目录 `valve_config.yaml` | 阀门几何、按压参数与未通过的物理按压标定标志 |
| `gemini335_hand_eye.json` 等 | 手眼外参；必须和相机安装位置及机械臂模型对应 |
| `SO101_1.14x-hw.json` | 机械臂串口、电机名称、单位、零偏与标定目录 |

物体任务配置查找优先级是 `OBJECT_ROBOT_CONFIG` 指定文件、`~/object_config.yaml`、Skill 自带配置。若误用了兜底文件，标定开关或夹爪参数可能与现场版本不同；“我改了一个 YAML”不等于“进程加载的就是它”。

### 8.5 先检查，再启动

在完成部署后，可以先做只读检查。例如下列命令只查脚本语法或现有服务健康，不会主动下发运动目标：

```bash
bash -n run_final_mission.sh
bash -n run_keyboard_mission.sh
curl -fsS --max-time 3 http://127.0.0.1:8768/healthz
curl -fsS --max-time 3 http://127.0.0.1:8769/healthz
curl -fsS --max-time 3 http://10.0.0.113:8789/healthz
```

HTTP 可达只说明服务能响应，不能证明关节标定、碰撞安全、视觉准确度和急停都正常。

**下面是原机真实运动入口，不是桌面阅读或无硬件测试命令。** 只有在原部署环境恢复、机器人实际置于 start、场地清空、操作者在场且急停可用时，才按现场流程运行：

```bash
bash /home/HwHiAiUser/run_final_mission.sh
```

键盘导航备用入口为：

```bash
bash /home/HwHiAiUser/run_keyboard_mission.sh
```

不要同时启动两套底盘控制流程。自主脚本会检查和重建某些导航进程，本身并不是一个无副作用的“健康检查脚本”。

查看进度与结果：

```bash
tail -f /tmp/final_mission.log
cat /tmp/patrol_result.json
cat /home/HwHiAiUser/Pictures/patrol_results/patrol_latest.txt
```

请求巡检在允许的检查点停止：

```bash
printf '%s\n' '{}' | /home/HwHiAiUser/.octos/skills/adora-nano-patrol/main patrol_stop
```

`patrol_stop` 是软件停止请求，会等待当前任务自然结束或超时，**不是立即停止所有执行器的硬件急停**。紧急情况应使用现场已经验证过的物理急停流程。

### 8.6 本次文档整理做过哪些验证

2026-10-19 的发布准备检查包括：核心入口 Bash 语法、README 本地链接、拟上传文件的常见凭据模式，以及对真实 `plan.py` / `state_machine.py` 注入假 runner 的四种纯逻辑场景。全部工具成功时产生 8 次调用；首次读数失败后补拍产生 10 次调用且总体仍为 `PARTIAL`；返航失败记录在 extras 中；启动前停止不产生工具调用。

这些测试没有启动 Dora 数据流、HTTP 服务、相机或硬件，也没有执行 Skill 子进程。它们验证的是本文描述的控制流和状态语义，不能替代定位精度、数字识别准确率、碰撞安全或抓放成功率的真机测试。

## 9. 失败、停止与已知限制

### 9.1 不要把返回状态看得过于乐观

- `QUEUED`：目标收到，不是导航完成。
- `REACHED`：导航估计位姿满足条件，不是操作对象已经对准。
- 站 `SUCCEEDED`：本站按其配置完成；阀门站可能只是完成导航与停留。
- `placed=true`：当前放置动作流程结束，不是已经做了释放后视觉验收。
- `ALL_DONE`：根据站状态汇总的成功；返航结果另外保存在报告附加信息中，应同时检查。
- `PARTIAL`：有失败、跳过或未完成的站，但流程可以继续。
- `ABORTED`：发生中止，包括明确停止请求等情况。

当前补拍成功不会抹掉原 `meter` 站的失败记录，因此整轮仍可能是 `PARTIAL`。同样，返航失败的附加记录不一定改变前面站状态计算出来的 `ALL_DONE`。集成上层 Agent 时应读取完整结果，不能只让模型看一句“完成”。

### 9.2 明确存在的工程边界

1. **模型/服务缺失部分**：视觉服务端、生产 Octos 上层运行时和完整机器环境不在本快照中。不能从客户端请求反推其模型权重、完整提示词或训练方式。
2. **固定计划为主**：目前整轮不是一个自由探索、自动规划任意任务的通用机器人 Agent。
3. **路径与配置耦合**：硬编码原机 HOME、解释器、串口和局域网地址；需要部署适配。
4. **接口声明差异**：`point2_close` 已被运行实现支持，但导航 manifest 枚举尚未同步。
5. **注释与实现差异**：部分巡检注释仍写导航内部 660 秒，而当前导航 Skill 默认是 210 秒；以运行实现和参数覆盖为准。
6. **碰撞与接触**：当前 simple 规划器不是完整碰撞规划；标定好的接近点也不能保证整条关节插值轨迹处处安全。
7. **任务验证不足**：六位数字格式、原货架移除检查、夹爪宽度反馈、固定坐标放置都有各自的盲区。
8. **停止粒度与并发**：站间停止不是瞬时急停；固定 `/tmp` 文件与锁意味着不能假设支持多轮任务任意并发。
9. **多机代码不等于当前多机入口**：保留部分扩展模块，但当前巡检 `main` 明确走单机入口。
10. **发布不是运行逻辑修复**：本次整理保留原机器人行为，不通过修改安全开关、超时或标定值来“让仓库看起来可运行”。

## 10. 能否迁移到 ROS 2

**可以，但应迁移能力接口下面的执行后端，而不是把“有 Agent”误认为必须使用 Dora。** 工具名、参数、任务状态机和大部分视觉/几何逻辑都不依赖“消息究竟通过 Dora 还是 ROS 2 传输”。

以下是建议设计，**不是仓库已经实现或验证的 ROS 2 版本**：

| 当前部件 | 可以保留的部分 | ROS 2 侧可替换/新增的部分 |
| --- | --- | --- |
| 工具 manifest / schema | 工具名称、描述、参数语义 | 执行函数内部改用 ROS 2 client |
| 巡检计划与状态机 | 站序、失败策略、报告逻辑 | 将“等子进程结果”适配为“等 Action 结果” |
| 导航工具 | `navigate_to_waypoint(waypoint)` 外部接口 | 航点映射为 PoseStamped，调用 Nav2 `NavigateToPose` |
| 机械臂工具 | 抓放阶段、标定检查、任务结果约定 | 规划与硬件侧接 MoveIt 2 / ros2_control，轨迹执行使用 `FollowJointTrajectory` |
| 相机与几何 | 识别客户端、像素反投影、标定数学 | 用图像/深度/CameraInfo 消息、关节状态与 tf2 组织带时间戳的数据 |
| 任务反馈与取消 | 超时、失败、中止等业务语义 | 建立 goal ID、feedback、result、cancel 的明确映射 |
| 底盘驱动 | 轮组运动学与电机协议可复用 | 封装 ROS 2 节点，接速度指令并发布里程计/关节反馈 |

导航是持续一段时间、需要反馈和取消的动作，适合接 Action，而不是发完一个短请求就直接返回“导航成功”。Nav2 的 [Simple Commander](https://docs.nav2.org/rolling/configuration_and_development/simple_commander_api/simple_commander_api/) 提供发目标、查询反馈、等待完成和取消等接口；具体版本的函数签名需要跟随选用的 ROS 2/Nav2 发行版。

机械臂也应区分规划、执行和任务验收。ros2_control 的 [Joint Trajectory Controller](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html) 提供 `FollowJointTrajectory` 动作接口及容差/结果监控，但它本身不替你做物体抓稳检测，也不能因为换了中间件就消除碰撞风险。

建议按这个顺序迁移：

1. 先在纯软件中保留 Tool 协议与报告格式，用假后端验证正常、失败、取消、超时路径。
2. 只迁移导航后端，验证坐标系、目标 ID、定位初始化、取消和反馈；不要同时重写所有机械臂代码。
3. 迁移图像与关节状态，核对时间同步和 `map → base → arm → camera` 的变换。
4. 迁移机械臂轨迹执行，重新验证关节方向、单位、限位、反馈与急停。
5. 最后接回 Agent 或整轮状态机，做逐站验证后再跑整轮。

从研究视角看，未来也可以把“端到端策略执行一段抓取”包装成一个 Tool，例如 `pick_object(target)` 内部调用 VLA；或者让世界模型参与技能内部的候选动作评估。这是**Agent 负责高层调度，学习式策略负责某段执行**的混合设计，与当前仓库已经实现的内容应分开陈述。

## 11. 上传范围、本地资源与访问权限

### 11.1 这次保存的是什么

此次上传源码、配置、地图、航点、标定、示例代码和导航历史源码快照；保留各子项目原有说明与许可证。模型权重、样例数据、三维网格、预编译 SDK/库和打包的应用可执行文件暂留本地，列于 [LOCAL_ASSETS_MANIFEST.json](LOCAL_ASSETS_MANIFEST.json)。本次不上传 LFS 对象，不购买存储套餐，不调整组织预算。

此外，不提交可重建的 Python 缓存、临时 NPU kernel 编译缓存、Notebook 检查点、运行目录、日志、虚拟环境或新的构建目录；这些临时产物与需要另外恢复的资源区分处理。原始完整目录中的内容不会因本次上传或 Git 忽略规则被删除。具体规则见 [`.gitignore`](.gitignore)。

原完整备份 `samples` 中的示例模型也不是这里视觉服务端的模型来源证明，不能据此判断 `/detect-meter` 运行的是哪一个网络。

### 11.2 私有与组织内访问

目标仓库为 **`810g/dora_agent`，Private**。2026-10-19 创建时权限页显示：组织 Base role 为 Read，当前 4 名组织成员可读取，创建账号具有仓库管理权限；未额外添加组织外协作者。

后续维护时，应保持仓库私有，不给组织外账号添加访问权，不另行公开 Pages、镜像或附件。GitHub 管理员、组织策略和已授权应用的访问需要在权限页持续按实际配置核查；“Private”不意味着下载后的代码无法被成员复制。本 README 记录创建时状态，不自动强制后续权限。

将来若决定上传模型，可以另行选择 Git LFS 或受访问控制的资源存储。LFS 的存储与下载会占用组织配额，超过包含额度可能产生费用，详情以 [GitHub LFS 计费说明](https://docs.github.com/en/billing/concepts/product-billing/git-lfs) 与组织当前预算为准；本次未采用它。

### 11.3 来源与许可证

原始来源与归档信息见 [`BACKUP_MANIFEST.md`](BACKUP_MANIFEST.md)；它描述的是原始完整备份范围，而不是本次源码版上传清单。这是聚合备份，不假设所有子目录都由同一作者创作或使用同一许可证；本次不擅自为整个工程套用 MIT/Apache 等统一授权，也不删除第三方版权声明。组织私有保存不等于取得了所有第三方资源的再分发授权，未来对外发布前应逐项核对。

---

**理解本项目最重要的分界线：模型负责表达“调用哪项能力”，程序负责把它映射到真实实现，机器人系统负责执行与反馈。当前整轮把大部分任务顺序写成了确定的状态机；Agent、VLM、Dora 和电机驱动处在不同层，不能合并成一个“会思考并直接控制一切的大模型”。**
