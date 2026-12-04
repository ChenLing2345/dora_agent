# 小车项目源码备份

- 源主机：`HwHiAiUser@10.0.0.120`
- 同步日期：`2026-10-17` (Asia/Shanghai)
- VLM：`http://10.0.0.113:8789`
- 原始小车归档 SHA-256：`714c75c491b1d9fe007ddb089af244d97ce2ba021d4e1b71a0705977bf594bcd`

## 已备份

- `adora_nano_dora_navigation`：导航、建图、定位、底盘、雷达、路径规划、地图和航点。
- `.octos/skills`：小车上全部已安装 Skill，其中最终版导航、巡逻、数字识别、螺丝刀和阀门 Skill 已覆盖到最新代码。
- `octos-deploy`：机械臂 bridge、MoveIt2、相机、任务 Skill 部署源码。
- `dora-main`：Dora 框架源码。
- `calibrate-so101`：SO101 标定项目与标定数据。
- `samples`：小车用户目录中的项目示例源码。
- `navigation_backup_*`：2026-10-16 导航优化历史版本。
- 顶层 `*.yaml/*.yml/*.py`：实际任务配置、标定配置和辅助脚本。
- `final_entrypoints`：最终自主入口、键盘备用入口、最终 Octos/VLM 提示词和使用说明。

## 未重复打包的可重建内容

`build`/`target`/`install`/`out`、`.git`、Python 缓存、虚拟环境、`node_modules`和运行日志。这些是编译产物、下载依赖或运行时文件，源码、配置、地图、航点和标定数据均已保留。

## 最终入口

自主导航整轮：

```bash
bash ~/run_final_mission.sh
```

键盘导航备用整轮：

```bash
bash ~/run_keyboard_mission.sh
```

