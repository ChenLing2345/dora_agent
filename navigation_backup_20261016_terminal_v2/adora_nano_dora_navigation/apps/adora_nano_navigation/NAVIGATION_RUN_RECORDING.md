# ADORA NANO 导航运行复盘

## 当前约束

- 手册明确禁止编辑地图；导航定位模式读取保存的地图，不会在每次导航时自动修图。
- `GOAL_TOLERANCE=0.038` 的含义是**地图坐标系下估计的底盘中心**距点位不超过 3.8 cm，同时朝向误差不超过 0.087 rad，持续 1 s 后才报告 `REACHED`。它不等于物理测量误差保证。
- 地图分辨率为 0.05 m。当前 `point4` 距最近静态占用格中心约 0.327 m，落在 0.40 m 安全膨胀范围内；现场复核后应重新采集这个点。

## 每次导航前

1. 确认小车实际处于场地内，并知道它大致位于哪个已保存点位附近。不能把“车在场外”时的定位结果当作场内误差。
2. 启动常驻导航流。此时 `navigation_run_recorder` 自动建立一次会话目录并备份地图、位姿图、点位及导航配置，保存 SHA-256 校验值。
3. 用小车**实际所在位置附近**的点位执行 `dora-localize <点位名>`。只有位于 start 附近才执行 `dora-localize start`。
4. 用 `dora-nav status --json` 检查 `state=WAIT_GOAL`、`have_pose=true`、`pose_age_ms<2000`。让人工确认估计位置与场地标记大致一致，再给 Octos 下发目标。

## 运行时记录

目录：`apps/adora_nano_navigation/out/navigation_runs/<UTC时间>_<进程号>/`

- `snapshots/`：本轮使用的地图 PGM/YAML/位姿图、点位文件、导航配置。
- `manifest.json`：上述文件的 SHA-256 和尺寸。
- `events.jsonl`：带接收时间的导航状态、定位位姿、局部规划、激光原始扫描、轮式里程计、目标和取消命令。这些数据可用于离线复现；不会自动改写比赛地图。
- `localization_quality.jsonl`：定位匹配结果与协方差，导航流正常停止时复制。
- `report.json`：每个 `goal_id` 的终态、最小目标距离、朝向误差、重规划次数和最近障碍距离；正常停止时生成，也可手工重算。

手工重算最新报告：

```bash
cd ~/adora_nano_dora_navigation
python apps/adora_nano_navigation/navigation_run_recorder.py --report
```

`nearest_live_obstacle_m` 是当前激光帧最近有效点；`nearest_collision_obstacle_m` 是局部控制器实际用于碰撞判断的障碍集合最近点，包含最多 10 秒的保留点。两者相差明显时检查旧障碍点与坐标变换；两者都小于 0.40 m 时检查桌腿、车体回波或真实近物。激光安全半径不是“已经碰撞”的判定。

## 复盘和更新

1. 把每轮报告按 `goal_id` 对齐，比较相同地图/点位 SHA-256 下的失败位置、激光最近点、定位匹配分数和终点偏差。
2. 仅凭一次失败或估计轨迹，不自动移动点位。先在现场确认小车中心、朝向及机械臂可达性，再用手册的定位采点流程停稳采点：`dora-point save pointN --force`。保留本轮快照用于回退。
3. 若静态地图确实漏掉固定障碍，按手册重新/继续建图并保存为新版本，检查质量，再运行 `python apps/adora_nano_navigation/adora_nav.py sync-map`，重新验证所有点位。不要直接编辑 PGM 或位姿图。
4. 对动态障碍，清除场地并重试；不要把短时激光回波写入静态地图，也不要为了通过终点而缩小安全半径。

## 本次变更

- 终点在位置、朝向容差内时报告到达并保持零速度；若对准朝向后位置略有漂移，则继续修正位置。
- 阻塞超过 5 秒、3 次重规划后返回 `BLOCKED`，结束同步等待。
- 最近激光点及碰撞障碍点进入状态和自动归档，便于区分真近物、传感器回波与保留障碍。
