---
name: adora-nano-navigation
description: Navigate ADORA NANO to a saved waypoint in the current map. A navigation arrival is an estimated base pose, not proof that a physical task target is aligned. Triggers include 导航到点位, 前往point1, 返回起点, 按顺序巡航.
version: 0.3.10
author: adora
robot_type: adora-nano
required_safety_tier: safe_motion
hardware_requirements: persistent Dora navigation stack, mobile base, MS200 lidar
ready_check:
  - label: ADORA navigation bridge responds
    command: curl -fsS -m 2 http://127.0.0.1:8769/healthz
    timeout_secs: 3
    retries: 10
    critical: true
---

# ADORA NANO Navigation（当前地图的命名点位导航）

本 Skill 只负责把底盘导航到**当前地图下已保存的命名点位**。Octos 工具是同步调用；
定位、雷达、底盘、全局/局部规划及安全监督由常驻的
`adora_nano_persistent_navigation.yml` 数据流执行。Skill 文档和模型提示词不决定
`x/y/yaw`，不得把曾经的坐标、地图图片中的像素或肉眼估计直接当作新目标。

## 点位来自哪里

- 仅接受 `start`、`point1`、`point2`、`point3`、`point4`。调用格式：

  ```json
  {"waypoint":"point1"}
  ```

- `dora-nav` 在**每次下发目标时**读取
  `apps/adora_nano_navigation/waypoints.yaml`；点位绑定的是当前保存地图的坐标系。
  点位名称不等于固定的世界坐标，也不保证桌面物体始终在机械臂可达位置。
- 2026-10-16 已切回第一张原始地图（PGM SHA-256 前缀 `9931f141`），
  `start` 和四个任务点已重新采集。下发前工具会实时读取**当前**地图和点位，
  不接受未保存、落在未知/占用栅格的目标。一般点位须通过 0.40 m 圆形
  静态预检；point4 可使用下述定向矩形例外。地图或点位再变化时必须重算。
- 当前点位文件 SHA-256 前缀 `e8ad566c`：point1、point2、point3、start
  的最近静态占用格中心距离分别约 0.498、0.787、0.892、0.491 m。
  point4 为 0.315 m，障碍在保存车头的前方。用户确认站位无法再后移；
  因此只对 **point4** 允许最近静态占用格中心距离至少 0.30 m，且
  以车体半长 0.185 m、半宽 0.325 m、0.02 m 余量及半个地图格对角线
  检查定向矩形不得触碰占用或未知格。当前 point4 通过此预检；
  其他点仍用 0.40 m 圆形规则。预检只说明保存地图中的几何条件。
- 若用户说“第一个点”“阀门”等语义目标，只在当前任务配置能明确对应某个点位时使用该名称；
  对应关系不明时先请用户指定点位。不得自行生成任意坐标或猜测最近点。
- 重新采点后，应结束正在运行的目标，并重新启动导航数据流以归档新的地图/点位版本。
  地图版本变化后需重新核对所有点位；不得沿用旧坐标作推断。

## 终点修正与障碍恢复

- 全局路径跟踪仍沿路径向前走。距目标 0.10 m 内，Kiwi 底盘局部控制器按
  目标的车体坐标误差，以不超过 `TERMINAL_LINEAR_SPEED` 的合速度低速前进、
  后退或横移，保持当前车头朝向；位置进入容差后再原地校准最终朝向。
  若校准朝向期间位置漂出容差，先做平移修正，避免反复转向目标点。
- 普通点位仍以 0.10 m 进入终点精调；若全局路径在最后 0.15 m
  只剩一个点而返回 `invalid_path`，则用同样的 0.40 m 圆形碰撞检查接管
  最后几厘米。最终位置及朝向容差不变。
- point4 的全局路径阶段仍使用 0.40 m 圆形包络。距其目标 0.15 m 内，
  仅 point4 的终点控制器使用与车体实际尺寸一致的矩形包络，低速平移到点；
  最终转向时检查扫过的矩形轨迹。当前地图的全局规划目标可能被投影到约
  0.104 m 外的安全栅格，0.15 m 接管范围使控制器能够从该处继续精确靠近。
- 实车记录显示，距 point4 约 0.31 m 时，圆形包络会把前方预测轨迹判为
  `collision_ahead`，虽然当前车体距离最近激光障碍约 0.68 m。
  因此在 point4 最后 0.45 m 路段，圆形预测失败时才用实车矩形对**完整预测轨迹**
  再检查一次；矩形通过才继续，未通过则让全局规划重算。该阶段不会因前方预测弧受阻
  而提前消耗后退/横移次数。其他点仍按普通圆形规则行驶。
- 此行为由底盘控制器执行，Skill 不下发裸速度，也不凭语言指令选择左右轮。
  路径转向被 0.40 m 圆形包络挡住时，控制器先检查整个转向过程的实际车体矩形；
  若矩形可安全转动，就直接继续。仅当转向持续受阻 1.5 s，或终点朝向调整
  确认无法安全旋转时，控制器才从实时及保留激光点中选一条安全的后退或横移方向。
  普通 `collision_ahead` 只触发路径重规划或停车，不触发后退/横移。
  恢复动作每步最多 0.12 m、
  速度 0.025 m/s，同一目标最多尝试 3 步。每一控制周期重新检查完整平移轨迹；
  障碍进入车体矩形或路径时立即停车。定位/激光超时、无安全平移方向、
  没有实际位移或尝试耗尽时返回失败。全局路径阶段的普通运动仍用 0.40 m 圆形包络。
- 静态预检通过只能排除当前栅格中**已保存**的近障碍。运行中的人员、桌腿、
  激光回波、定位误差、路径失效仍可能造成停车；全局规划会重规划，终点
  微调可前后横移，但无法保证所有现场条件下都到达。失败后应报告具体原因。
- 先前第二张地图（PGM SHA-256 前缀 `b3d04e5b`）的失败记录只用于诊断控制逻辑；
  其中 point4 的 0.327 m 静态间距**不适用于第一张地图的新采点**。
  每次采点后运行 `python apps/adora_nano_navigation/navigation_run_recorder.py
  --current-clearance`，逐点检查保存位置是否为 free、到静态占用格的间距；
  再在现场确认实时激光、相机视野与机械臂工作范围。

## 下发前

1. 确认小车**实际在场地内**。定位初始点必须靠近小车真实位置；不能因为任务将从
   `start` 开始，就在车位于场外或其他位置时执行 `dora-localize start`。
2. 先检查导航状态。工具 `main` 会拒绝未取得新鲜位姿、`POSE_TIMEOUT` 或仍在执行
   其他目标的情况；但软件状态不能证明物理位置正确。若车被搬动、地图已换或定位跳变，
   停止下发并让操作者重新定位和核对场地标记。
3. 用 `navigation_run_recorder.py --current-clearance` 检查**当前**地图和点位文件的
   SHA-256、栅格状态及静态间距；用 `--report` 查看每轮导航快照。
   point4 另需 `oriented_rectangle_clear=true` 且中心间距不少于 0.30 m。
   其他点不缩小 0.40 m 圆形安全包络。
   栅格间距不是实物碰撞证明；现场仍需核对定位、实时激光及车体转向空间。

## 如何理解返回结果

`main` 经 Bridge 下发点位并等待本次 `goal_id` 的终态。`success=true` 仅对应
`REACHED`，表示导航系统判断**估计的底盘中心位置和朝向**满足当前配置的容差和
稳定时间；不表示激光没有近物，也不保证桌面目标可见、机械臂可达或轮子完全进入
场地标线。当前配置示例为位置误差 ≤ 0.038 m、朝向误差 ≤ 0.087 rad、稳定 1 s；
实际值应以返回状态的 `goal_tolerance` 和 `yaw_goal_tolerance` 为准。地图栅格为
0.05 m，因此该数值不是实物测量精度的保证。

返回 `REACHED` 后，Octos 报告 `goal_id`、`goal_distance`、`goal_yaw_error`，
并让对应任务 Skill **重新确认视觉目标和机械臂工作范围**，然后才执行阀门、读表、
抓取或放置。任务目标不匹配时，把它作为点位复核问题记录，不擅自移动底盘补偿。

`BLOCKED`、`TIMEOUT`、`LOCALIZATION_LOST`、`CANCELLED`、`WAIT_TIMEOUT`、
`POSE_TIMEOUT` 及其他失败均为 `success=false`。出现 `terminal_collision`、
`collision_ahead`、`invalid_path` 或目标被判占用时：

- 底层已在同一次目标调用中尝试有限的安全转向、后退或横移。只有它返回
  `BLOCKED` 等终态后才停止本轮后续点位与任务；不把“差几厘米”解释成到达，
  也不要在同一障碍条件下依次重发 point1、point2、point3、start 作为脱困替代。
- 报告 `goal_id`、终态和原因、`goal_distance`（同时换算厘米）、
  `goal_yaw_error`、`local_reason`、`replan_count`，以及可用时的
  `nearest_live_obstacle_m`、`nearest_collision_obstacle_m` 和障碍点相对坐标。
- 激光点进入安全范围会**提前停车**，不等于发生实物碰撞。当前激光近点和保留障碍
  近点若差异明显，结合本轮记录检查回波、人员/桌腿、旧障碍点与定位；
  不凭肉眼或提示词单独判定地图/点位错误。
- `terminal_no_progress` 表示在终点附近连续 15 s 没有足够的距离或角度改善；
  小幅来回移动不算进展。报告为“近目标但未精确到点”，停车并给出剩余位置和角度
  误差，不继续磨点或把它写成 `REACHED`。若视觉显示已可操作，先做**只读**目标
  可见性、朝向和机械臂范围检查；是否在未达到导航精度时执行实体任务由操作者
  根据这些证据明确决定，不能由 VLM 单凭“看起来到了”自动放行。
- 根据记录区分临时障碍、定位漂移、过严的包络和点位本身不合适。
  失败时直接说明已尝试的恢复次数和阻挡原因，不给操作者列出重试/换点/改点的选择菜单。
  只有现场障碍或定位条件发生变化后，才重新发同一目标；地图不得手工编辑。

## 多点任务与等待

每次只调用一个 `navigate_to_waypoint`。纯导航序列在前一个点 `REACHED` 后
才安排下一点；若该点带阀门、读表、抓取等实体任务，还须等任务返回 `SUCCEEDED`。
任何失败都停止序列，说明可观察到的阻挡原因及确实需要的现场处理。
不要用“请选择下一步”把自主导航期间的微调决策交回操作者；
也不要声称在真实障碍封死全部安全方向时一定能够到达。
同步工具等待期间 Octos 聊天可能暂时无法接受新输入；需要立即停止时，操作者在
独立终端使用 `dora-nav cancel` 或实体急停，不要再下发另一个点。

任务 Skill 的到点后检查与失败约定见 `references/task-skill-contract-zh.md`。
