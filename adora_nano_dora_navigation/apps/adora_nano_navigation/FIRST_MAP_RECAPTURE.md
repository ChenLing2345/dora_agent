# 第一张地图重采点位指南（2026-10-16）

## 已完成的准备

- 小车现用 11:42 归档的**第一张原始地图**，完整恢复了 PGM、YAML、metadata 和 posegraph；PGM SHA-256 为 `9931f141b3176290216228f218ae9be512497f77a04303d19011ee98a7757bb0`。
- 已同步地图参数：124×75 栅格、0.05 m/格、原点 `(-1.25,-1.30)`。定位采点和常驻导航 YAML 均已通过 `dora validate --offline`。
- 第二张地图、此前点位和 6 份地图相关配置完整备份在小车 `/home/HwHiAiUser/navigation_backup_20261016_before_first_map_restore/`。切图时曾清空旧点位；此后已重新保存 `start` 和四个任务点。
- Dora 数据流未运行，底盘没有收到运动指令。

两张图外轮廓相近：第一张已知区域约 49.7%，第二张约 51.3%；第一张 4 次闭环，第二张 5 次，均显示优化收敛。第一张中部回波更完整，但单凭这些统计不能证明它绝对更准。选第一张主要结合你的现场观察。桌面可能高于激光平面，地图里看不到桌面并不等于建图失败。

## 新点位复核结果

2026-10-16 新点位文件 SHA-256 前缀 `e8ad566c`；五点的地图栅格均为 `free`。
point1、point2、point3、start 到最近静态占用格中心分别约为
0.498、0.787、0.892、0.491 m，均大于 0.40 m。**point4 为 0.315 m**，
当前导航 Skill v0.3.6 对它采用定向矩形特例：栅格为 free、中心间距至少
0.30 m，且把地图格尺寸计入后车体矩形不触碰占用或未知格；当前点通过。
其余四点仍使用 0.40 m 圆形规则。point4 的实时激光碰撞检查仍会停车。

若现场实际激光或转向空间仍显示不安全，才重采 point4：启动下方的定位采点流，
把车移到更开阔且仍能操作目标的位置。地图几何显示，沿当前保存车头方向
**向后约 0.20 m** 的位置预计有约 0.515 m 静态间距，但这只是站位参考。
停稳后执行：

```bash
dora-point save point4 --force
python apps/adora_nano_navigation/navigation_run_recorder.py --current-clearance
```

若未重采，报告中 point4 的 `inside_0_4m_static_inflation` 仍会显示 `true`；
只有 point4 可以凭 `oriented_rectangle_clear=true` 和至少 0.30 m 间距
通过 Skill 预检。若重采，优先争取更大的静态间距，并重新核对目标可操作性。

## 重采前的站位原则

切换地图后，**start 也必须重新采集**，因此本轮需要保存 `start` 加 `point1`～`point4` 共 5 个点。不能把第二张地图的旧坐标直接用于第一张地图；不要手工修改 PGM、位姿图或点位坐标。

每个任务点让小车停稳、朝向能看见并操作任务目标，并尽量让底盘中心到地图静态障碍的距离超过 0.50 m，给当前 0.40 m 圆形碰撞包络留约 0.10 m 余量。这个地图检查只是初筛；现场还要检查实时雷达、人员、桌腿、机械臂和转向空间。若位置够宽但机械臂够不到，重新找折中位置，不要缩小安全包络。

## 首次全量采点操作（已完成，供再次采集时参考）

首次切图时需先把小车放到第一张地图中**已知的起始区域附近**。那时尚未保存 `start`，因此不能运行 `dora-localize start`。现在已有新 `start`，但仍只应在小车实际靠近该点时用它初始化定位。

终端 1（定位和点位采集流）：

```bash
ssh HwHiAiUser@10.0.0.120
conda activate gosim
cd ~/adora_nano_dora_navigation
python apps/adora_nano_navigation/adora_nav.py sync-map
dora up
cd apps/adora_nano_navigation
dora start --attach -n adora-localization localization_keyboard.yml
```

如果 Dora 已启动，`dora up` 可跳过。采点期间不要启动 `adora-persistent-navigation`，避免两个数据流同时控制底盘。

终端 2（初始位姿与键盘）：

```bash
ssh HwHiAiUser@10.0.0.120
conda activate gosim
cd ~/adora_nano_dora_navigation
python localization/initial_pose_dora_node/set_initial_pose.py 0 0 0
KEY_LINEAR_SPEED=0.06 KEY_ANGULAR_SPEED=0.12 \
python chassis/feetech_kiwi_chassis_dora_node/keyboard_control.py --teleop
```

手册中的 `(0,0,0)` 只是初始猜测，**仅在小车确实靠近第一张地图的起始区域时使用**；若不在附近，应先把小车放回该区域。观察定位稳定且估计位姿与场地一致后再保存。键盘 `W/S` 前后、`Q/E` 左右横移、`A/D` 左右旋转、空格停车、`X` 停车退出。采点流的键盘节点速度为 0.06 m/s、0.12 rad/s；上面终端命令的环境变量使显示数值与实际一致。相比此前 0.04 m/s、0.08 rad/s，速度提高 50%，自动导航的速度不受影响。

终端 3（每到一个目标站位，先在终端 2 按空格，确认车已停稳，再保存）：

```bash
ssh HwHiAiUser@10.0.0.120
conda activate gosim
cd ~/adora_nano_dora_navigation
dora-point save start
dora-point show start
```

然后依次移动、停车并执行相应的一条命令：

```bash
dora-point save point1
dora-point save point2
dora-point save point3
dora-point save point4
dora-point list
python apps/adora_nano_navigation/navigation_run_recorder.py --current-clearance
```

这四条 `save` **不能连着执行**：每条都必须在小车实际到达对应目标站位、定位稳定并停稳之后执行。上面是首次保存示例；当前五点已有记录，重采同一名称须使用 `dora-point save pointN --force`。

`--current-clearance` 报告每个点的 `map_cell` 和 `nearest_static_occupied_m`。`map_cell` 应为 `free`；除 point4 定向矩形特例外，`inside_0_4m_static_inflation` 应为 `false`。报告同时打印当前地图和点位 SHA-256，便于事后对应运行记录。

完成后，在键盘终端按空格再按 `X`，然后停止采点数据流：

```bash
dora stop adora-localization
```

## 重采后测试导航

在单独终端启动常驻导航流：

```bash
conda activate gosim
cd ~/adora_nano_dora_navigation/apps/adora_nano_navigation
dora start --attach -n adora-persistent-navigation adora_nano_persistent_navigation.yml
```

另一个终端在小车**实际所在点位附近**初始化定位。如果已返回 start 附近，运行 `dora-localize start`；若停在 point4 附近，运行 `dora-localize point4`。随后：

```bash
dora-nav status --json
dora-nav point2 --dry-run
```

确认定位与现场相符、地图和点位齐全后，再逐点做一次真实导航测试。遇到 `BLOCKED` 时先看本轮记录和障碍距离，不直接降低安全参数。
