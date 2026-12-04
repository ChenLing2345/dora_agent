部署目标：HwHiAiUser@10.0.0.120
VLM：http://10.0.0.113:8789

正式开始前：将小车放在已采集的 start 位姿，机械臂处于已记录的收纳初始姿态。

在小车上执行：
  bash ~/run_final_mission.sh

该脚本会检查/启动机械臂与导航 bridge，清理重复导航节点，用 start 航点初始化定位，然后在后台启动整轮任务。

查看进度：
  tail -f /tmp/final_mission.log

查看结果：
  cat /tmp/patrol_result.json

通过 Octos/VLM 启动时，复制《最终给Octos-VLM的提示词.txt》全文。

如果自主导航不可用，在交互式 SSH 终端执行纯键盘备用入口：
  bash ~/run_keyboard_mission.sh

键位：W/S 前后，Q/E 左右横移，A/D 旋转，空格停车，X 确认到站并自动进入该站任务。
备用顺序：point1 停留、point2 数字识别（不完整时最多 3 个人工视点）、point3 抓取、point4 放置、start。
