# ADORA Agent Harness

这部分代码负责工具调度、证据验收和故障恢复。入口包括自然语言交互巡检、固定任务 MuJoCo 基准、状态级故障测试和车端客户端适配。

## 自然语言交互入口

`adora-patrol --directory ./out/interactive --port 8917` 启动后等待用户输入；与下文固定任务运行器是两个入口。Kimi 把指令编译为已有原语或注册技能，支持阀门开关状态、条件操作、随机障碍布局和受限视觉测量技能生成。完整命令见项目首页。

`patrol.py` 管理交互任务，`patrol_program.py` 定义可执行能力，`skill_lab.py` 验收新测量程序。当前交互层保存事件、技能和物理快照，只支持已完成会话的显式续接；以下基础 Harness 的 SQLite 进程恢复能力不能直接等同于活动交互任务的断电恢复。

对话上下文包含工位名称、别名、坐标和当前观测。“导航前往螺丝刀抓取区域”只生成 `visit(driver)`，不会附加抓取或返航。Kimi 返回的原生工具调用和普通文本中的完整 JSON 使用同一套参数、技能和返航依据校验；无效回复连同原始指令交回模型修正，最多请求三次。普通解释文字不会触发动作，事件中记录实际采用的返回格式和校验结果。

2026-12-04 协议修复验证：85 项本地测试通过，包含原故障回复回放、格式重试、非法参数拒绝和连续续接时的对话保留。使用故障时的原句与上下文真实调用 Kimi，成功解析为仅前往螺丝刀工位、完成后等待；该次接口验证没有执行导航动作。

[项目首页与可复现实验](../../README.md) · [VLA / WAM 抓取与放置接口](POLICY.md)

真机客户端还需要车端 supervisor 提供动作授权、停止锁存、操作查询和独立验收。下文的仿真结果只覆盖对应仿真后端。

## 固定任务基准如何继续执行

任务文件保存固定目标、步骤、依赖、允许的恢复操作和验收证据。示例依次执行：导航阀门 → 开阀 → 导航仪表 → 读数 → 导航螺丝刀 → 抓取 → 导航篮子 → 放置 → 回到起点 → 恢复机械臂和腕部。

每轮 Kimi 都收到原始目标、完成记录、当前观察、失败原因和最近八条事件。它通过 `choose_next` 选择当前依赖条件满足的步骤或恢复工具；Python 校验后调用已登记的原技能。这里的任务计划由应用预先配置，尚未实现任意自然语言自动生成新任务图。Kimi 负责执行期间的选择和恢复决策，原技能继续负责视觉定位、逆解、运动与任务内部闭环。

运行图为：

```text
observe → plan → prepare → execute → verify → observe
                                      ↓
                                   recover → execute → verify
                                      ↓
                                    halt
完成所有步骤 → 恢复初始姿态 → 独立验收 → SUCCEEDED
```

`prepare` 先把唯一动作 ID 和参数写入账本，再允许执行。动作执行完但回复丢失时，账本状态是 UNKNOWN；下一步查询结果，不直接重发。进程在动作之后退出，重启从检查点接续，同样先核对外部结果。SQLite 事务只能保证本地记录，物理动作还需要控制器端动作 ID 和状态查询配合。

`verify` 不看 Kimi 是否说“完成”，也不把技能返回的 `success:true` 当作完成。证据必须属于本次动作、当前小车、正确运行模式，且在有效时间内。抓取步骤要求相机、关节反馈和保持夹持结果；开阀要求相机与关节反馈；导航要求定位和控制器反馈。真实图像如何判别阀门到底、如何测量夹持保持，由独立验收接口实现。

## 如何恢复与停止

模型调用最多连续重试三次。观察和验证读取可重试三次；这些读取重试不重新发送动作。已确认未完成且现场允许重试时，Kimi 从步骤登记的恢复工具中选择，例如重新观察、重新定位，再执行下一次尝试。每步最多调用工具五次，示例设三次；真机任务示例把技能内部 max_attempts 设为一次，避免内外重试相乘。任务另有总时限与轮次上限。

动作超时但结果未知、反馈过期、停止未确认、持续机械故障，都会保留 BLOCKED 状态。恢复初始姿态需要空爪、停止确认和已验证退让路径；抓着东西时不会自动松爪收臂。用户明确停止时直接停止，不追加回位动作。

进程互斥锁防止本机两个 harness 同时操作同一机器人。真机 supervisor 还必须阻止其它进程或机器绕过授权直接写电机。模型无 shell 工具，也无修改控制代码、扩大限位或关闭检查的工具。任务中自动改运动代码不在此次实现范围内。

任务完成记录是历史事实。`status` 和已结束任务的 `resume` 标记 `historical`；它们不能证明物体现在仍在夹爪里。任务中的监测由 supervisor 持续提供。状态仿真还包含搬运途中掉落：预设目标仍可定位和可抓取，recover_payload 恢复工具重新抓稳并验收后，继续未完成的运输步骤。该恢复技能尚需车端实现，当前未验证真实地面重抓或任意落点恢复。

## 2026-11-30 验证结果

- 48 个故障、持久化及接口用例全部通过。这里的通过包括预期停机：结果未知、证据错误或停机未确认时，应保持 BLOCKED，不能算整项任务完成。
- 完整任务的测试决策器演练注入 11 次执行故障和 1 次模型超时，执行 10 次匹配原因的恢复，完成九个任务步骤并恢复初始姿态。
- 真实 Kimi API 演练完成九步任务及三次恢复选择。逆解失败选 change_approach，提起后掉落选 reopen_regrasp，搬运中掉落选 recover_payload。丢失回复的导航步骤通过结果核对，不重复执行。
- 在线检查发现思考模式不接受强制指定函数的 tool_choice，已改为 auto，仍严格校验单次工具调用。修复后相关五项协议/适配回归通过。
- 数据盘上的独立子进程在动作效果落盘后直接退出，另一个进程接续成功，首个动作发送一次。没有进行断电实验。
- 故障矩阵的临时数据库放在内存文件系统，减少数据盘同步写入等待；结果已复制到数据盘。进程恢复还单独在数据盘 SQLite 上验证。

原始报告位于 `/mnt/sda/ps/Codex/outputs/2026-11-30/adora-harness-validation/`，包含 summary.json、tests.xml、完整事件记录、仿真世界和检查点数据库。相机、深度、逆解和跟踪故障是状态级注入，没有进行动力学、碰撞、真实图像识别或接触力验证。

## 本地运行

在本目录安装到独立虚拟环境：

```bash
python3 -m venv /mnt/sda/ps/Codex/work/2026-11-30/adora-harness/venv
/mnt/sda/ps/Codex/work/2026-11-30/adora-harness/venv/bin/pip install -e '.[test]'
```

任务状态仿真，无机械臂、相机成像或动力学仿真：

```bash
adora-harness demo --state-dir /mnt/sda/ps/Codex/work/2026-11-30/adora-harness/my-demo --faults
adora-harness status --state-dir /mnt/sda/ps/Codex/work/2026-11-30/adora-harness/my-demo --mission-id demo
```

默认使用明确标记的确定性测试决策器，不调用 Kimi。设置 `KIMI_API_KEY` 后，加 `--planner kimi` 可用真实 Kimi 决策执行同一个模拟环境。接口回归测试使用 HTTP 测试替身；另已用真实 Kimi API 完成一次九步骤故障任务。该次在线任务注入逆解失败、动作回复丢失、提起后掉落和搬运中掉落，Kimi 共做出 12 次决策，最终完成并回位。

`--crash-after-action` 会在动作效果落盘、返回值尚未保存时模拟进程异常；用相同目录加 `--resume` 接续。已存在任务必须显式 resume；改变目标需新任务 ID，不能借此绕过未解决的真实现场状态。

```bash
python -m pytest -q tests
```

## 真机接入顺序

1. 对照当前车端代码确认实际工具能力、换臂标定、停机行为与相机时间戳。不要直接套用旧机械臂参数。
2. 将下述 supervisor 协议接入拥有实际控制权的服务。所有运动技能都必须通过同一授权入口；仅给旧串口脚本加环境变量不能形成互斥或安全限制。
3. 安装本包与 `.octos/skills/adora-agent-harness`，修改 `examples/deployment.real.example.json` 的 robot_id、标定 ID、工具目录。密钥只放环境变量。
4. 对配置执行只读检查：

```bash
adora-harness preflight --mission mission.json --deployment deployment.json --state-dir /path/to/mission-state
```

5. 真机入口为 `adora-harness run --mission ... --deployment ... --state-dir ... --real --resume`。在硬件能力未接通时不得跳过 preflight。
6. 将 `examples/adora-harness@.service` 安装到用户 systemd，配置 `runtime.env` 和每个任务的 mission.json。worker 异常退出可自动重启；五分钟内最多三次。正常 BLOCKED/CANCELLED 返回 2，不会无限重启。用户注销后继续运行需要部署时启用相应 user service 生命周期配置。

Octos 的 `run_harness` 只接受已配置的 mission_id，启动该 worker。`harness_status` 查询进度，`harness_stop` 写入停止请求。返回 accepted/stop_requested 不冒充真实完成或已停机。旧 `run_final_mission.sh` 没有被静默改成新入口，以免尚未适配的车端直接执行新控制链。

## Supervisor 接口约定

`ProjectBackend` 用 JSON HTTP 调用下列接口。该服务必须和实际控制器配合实现，不能用固定 true 的返回值替代。

| 接口 | 必须提供的事实或操作 |
| --- | --- |
| GET `/capabilities` | robot_id、mode=real、calibration_id，以及 exclusive_actuator_gate、latched_stop、watchdog、fresh_joint_feedback、independent_task_verification |
| POST `/supports` | 校验指定 tool、args、evidence 是否真实支持。特别区分抓取和放置 |
| GET `/observe` | Observation：设备身份、采样时间、motion_stopped、safe、holding、facts、reason。safe 覆盖当前任务约束，包含搬运时物体掉落 |
| POST `/claim` | 按 operation.id 持久化登记，返回 lease 与 already_dispatched；全机器人只能一个动作拥有控制权 |
| POST `/heartbeat` | 续租；失联后关闭运动指令入口并确认实际停止，保持承重/夹持，不随意断力 |
| POST `/release` | 关闭本次指令入口，返回 command_gate_closed；保持已建立的承重/夹持 |
| POST `/start` | 执行登记的恢复或回位操作。异步返回；不接受任意 shell |
| POST `/operation` | 查询异步恢复/回位状态，返回 status=returned/failed/stopped 或运行中 |
| POST `/verify` | 新采样得出 Verdict。不能照搬技能 success 或旧结果文件。passed 必须包含所需证据；unknown 不允许盲重试 |
| POST `/stop` | 锁存停机，阻止后续写入，返回 stop_latched；客户端再读 motion_stopped 验证 |

原技能执行时收到 `ADORA_OPERATION_ID`、`ADORA_SUPERVISOR_LEASE`、`ADORA_SUPERVISOR_URL`。实际桥接层须检查这些值；原代码不会因为收到环境变量就自动获得上述能力。

Verdict 示例结构：

```json
{"outcome":"passed","operation_id":"mission:pick:1","robot_id":"adora-10-42-0-61","mode":"real","at":0,"safe_to_retry":false,"reason":"","evidence":[{"source":"camera","at":0,"observed":true,"artifact":"/actual/capture.jpg"}]}
```

上面的 0 仅示意字段，真实请求必须使用新的采样时间；抓取还需 joint_feedback 和 retention 证据。当前结构校验检查身份、时间和证据来源，不检查图片内容；语义判别必须由可信的验收实现负责。

## 文件职责

- `contracts.py`：任务、工具、观察和证据约定。
- `runtime.py`：执行图及完成/恢复/停止规则。
- `storage.py`：SQLite 动作账本、事件和机器人互斥。
- `planner.py`：Kimi 的 OpenAI 兼容工具调用；同时提供明确标记的仿真决策器。
- `backend.py`：保留原技能 argv + stdin JSON 协议，与真机 supervisor 通信。
- `simulator.py`：独立的持久化任务世界和故障注入，验证状态变化。
- `cli.py`、`octos.py`：终端与现有 Agent 的任务生命周期入口。

## 设计依据

采用 [Anthropic 长任务 harness 的持久进度和交接设计](https://www.anthropic.com/research/effective-harnesses-for-long-running-agents)，把 [规划、执行与评价职责分开](https://www.anthropic.com/research/harness-design-long-running-apps)。这里使用一个决策模型和确定性运行时，没有额外堆叠多个聊天 Agent。

检查点使用 [LangGraph persistence](https://docs.langchain.com/oss/python/langgraph/persistence)。物理副作用额外记账，遵循其 [fault tolerance](https://docs.langchain.com/oss/python/langgraph/fault-tolerance) 对重试、外部副作用和幂等标识的要求。Kimi 参数参考 [官方模型配置](https://www.kimi.com/code/docs/kimi-code/models.html)，使用 Chat Completions、工具调用和 low 思考档位，模型和地址均可配置。


## MuJoCo 物理仿真与可视化（2026-11-30）

`physics/` 已接入同一个 Harness。机械臂复用项目 SO101 的连杆、关节限制和网格，底盘在平面内由速度执行器施力；阀柄是带被动卡位力矩的铰链，螺丝刀是受重力、接触和摩擦影响的自由刚体。删除原演示模型的抓取焊接约束与夹爪接触排除，夹持依靠两侧接触面的摩擦。动作不会直接修改物体位姿。胸口和腕部相机从 MuJoCo 渲染 RGB 与深度；工具使用深度反投影定位，Kimi 每次决策接收两张 RGB 图和持久任务状态。

安装和启动（在本包目录运行）：

```bash
pip install -e '.[physics,test]'
# 模型旁必须有 so101_assets/；本机默认路径指向原项目归档。
export ADORA_ARM_MODEL=/mnt/sda/cl/dora_agent/octos-deploy/dora-moveit2/examples/move_group_demo/models/so101_pickplace_hw_scaled_114.xml
MUJOCO_GL=egl python -m adora_harness.physics.app \
  --directory /mnt/sda/ps/Codex/outputs/2026-11-30/adora-mujoco-new-run \
  --planner kimi --faults --speed 1 --port 8895
```

未设置 `KIMI_API_KEY` 时在终端隐藏输入，密钥不写入任务文件。浏览器打开 `http://127.0.0.1:8895` 查看全场、双相机、决策和物理反馈。每轮使用新输出目录。`--planner fixture` 是调试控制器，不能冒充在线 Kimi；`--speed 0` 用于加速控制器验证，实时展示使用 `--speed 1`。`--preview` 只启动场景，`--exit-after-mission` 在任务结束后退出。默认任务结束后保留可视化。

回放已完成的真实 Kimi 仿真实验，无需 API：

```bash
python -m adora_harness.physics.app \
  --directory /mnt/sda/ps/Codex/outputs/2026-11-30/adora-mujoco-kimi \
  --replay --port 8895
```

本次在线任务 `physics-115106` 的 9 个任务步骤和最后复位均通过验收，Kimi 共做出 11 次选择。障碍出现在初始路径上后，前向测距在约 0.238 m 处触发停车，Kimi 选择 `replan_route`，A* 绕开仍留在场内的实体障碍。首次抓取将执行器力矩上限降为 0.004 N·m，物体没有被提起；视觉高度和双侧接触核验失败后，Kimi 选择 `restore_grip_force`，恢复配置并重抓成功。该恢复模拟可配置的驱动力限制故障，不表示软件能修好物理损坏的电机。

| 实测项目 | 在线 Kimi 物理仿真结果 |
| --- | --- |
| 开阀 | 铰链 84.816°，相机估计阀柄约 83.994° |
| 读表 | 图像读数 0.68018，场景参考值 0.675，刻度范围 0～1 |
| 抓取 | 第二次抓取通过双侧接触与视觉提起核验，物体中心高度约 0.712 m |
| 放置 | 松爪后物体中心落在篮子内，已脱离夹持，并由相机看到 |
| 返回 | 距起点约 0.02086 m |
| 复位 | 五个机械臂关节及夹爪回到本场景初始设定，验收通过 |

任务保存 `recording.mp4`、每个工具的结果、验收 JSON、双相机 JPEG、物理状态 NPZ 和 Harness SQLite。初次在线运行在任务完成后暴露了展示生命周期错误：闲置界面继续调用已关闭的 Journal。已解除任务回调后再关闭数据库，并用完整物理控制器任务验证结束后仍能继续保持界面。原在线实验文件保留，不改写历史；其中成功 Verdict 的 reason 曾误填通用失败文字且附带多余证据类别，现已修正生成逻辑。实际验收看各 `verification-*.json` 中的测量和 passed 字段。

当前范围需要讲清楚：场景是新建的四工位布局，未复原展区地图；底盘是平面动力学近似，没有麦克纳姆滚子、完整轮胎接触、SLAM 或 Nav2。定位用物理引擎位姿，避障使用二维雷达回波、矩形底盘轮廓和 A*。目标识别使用颜色分割和已知尺寸先验；Kimi 选择已登记任务及恢复工具，不逐帧生成关节控制，也不自行诊断未知机械故障。任务步骤和依赖由代码预先定义。放置验收检查物体中心位于篮子、解除夹持及可见性，未检查物体完整外形是否全部低于篮沿。

本次实际演示的是障碍和夹爪驱动力不足两类物理故障。旧状态仿真中的其他故障测试仍只证明 Harness 的流程行为。物理引擎进程崩溃后的完整世界恢复尚未接入：当前 NPZ 没保存全部积分器、模型参数和 mocap 状态，不能用 Harness 检查点直接宣称物理任务断点恢复已经完成。真机标定、摩擦、相机外参和通信链路仍需车端验证。

文件分工：`physics/scene.py` 构建场景，`world.py` 推进动力学、渲染和求逆解，`skills.py` 执行导航与操作闭环，`mission.py` 连接 Kimi、Harness 和独立验收，`app.py` 提供实时与录像界面。这条仿真链直接调用 MuJoCo Python 接口，尚未经过 ROS2 topic/action 桥接。

自 2026-12-01 起，默认场景把四个台面分散到不同区域。场内有中央隔断、南北两排货架和四面边墙。A* 使用 5 厘米栅格为车身预留间隙，底盘按路线拐点行驶，并在工位保持停靠姿态。前向测距遇到地图外的路障会触发停车和重规划。导航事件中的 route 保存规划栅格路径，trace 保存仿真中实际经过的底盘位置。mission-result.json 中的 physics.barrier_contacts 统计机器人与墙、货架及临时路障的物理接触次数。

每轮物理任务默认在去阀门的路径上随机放置一个实体路障。用 `--obstacle-leg point4` 可改到搬运路段。用 `--obstacle-seed 42` 可复现同场景、同路线上的放置位置，`--no-obstacle` 运行无新增路障的对照组。抓取力不足故障由 `--faults` 单独开启。实际使用的种子写入 `mission-result.json`。

仿真雷达位于底盘中心前方 0.14 m、高 0.20 m，每 0.1 仿真秒扫描 450 个方向。仿真使用完整 360° 视场；比赛雷达配置屏蔽了部分扇区，现场还有定位误差与历史回波。控制器检查底盘沿下一小段位移扫过的矩形范围，检测阻挡先停车，再把回波估计的位置加入 A*。仿真按时刻保存 `lidar-scans.jsonl.gz`，每行包含扫描原点、朝向和按角度排列的毫米量程，0 表示该方向没有有效返回。

### 打印件与工位模型（2026-12-01）

机械臂网格来自《机械臂-10-06-CAM335替换(1).step》。导出时保留各零件在装配体中的位置，将毫米转换为米，再以舵机输出端为参考将各段配准到已有的 MuJoCo 关节。原文件的 SHA-256 为 `c749da854ec67e764cff093b0a8201922127cd0902cdadc75949c2e6a8a2cd0d`。

| 仿真部件 | 来源与建模方式 |
| --- | --- |
| 底座、肩、大臂、小臂、腕 | 使用 STEP 的 DZ_ASM、A_ASM 至 D_ASM 外形。关节轴、质量和控制参数沿用工程已有配置。 |
| 腕部相机、夹爪 | 将 CAM335_ASM 装到末端；资产中的 gripper_cad.stl 是相机支架总成。活动夹爪、夹持接触面和按压点沿用仿真夹爪。腕部相机视点与支架碰撞包络为估算值。 |
| 移动底盘 | 按手册图 4 补充车身外壳、上盖、胸部相机立柱。底盘动力学仍用原模型。 |
| 阀门 | 参考手册图 5 重建白色管道、阀盘、转轴和橙柄。从工位正面看，阀柄初始朝右，绕水平轴向下打开。 |
| 螺丝刀和架子 | 参考图 7 重建红黄手柄、刀杆和双层穿孔板。可见孔是圆形，碰撞模型用贯穿上下板的方孔近似。红色握柄有收腰，夹持碰撞用胶囊体近似。 |

工位道具的孔距、层高和阀柄长度按照片比例估算。原 STEP 仅提供机械臂装配体。上述工位几何适用于任务仿真，尚无对应的实物尺寸或相机外参标定。
