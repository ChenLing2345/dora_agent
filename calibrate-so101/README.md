# SO-101 标定程序使用说明

SO-101 机械臂(含 1.14 倍放大臂)的舵机标定工具。从 dorobot 平台移植,算法与 lerobot 同源:
标定内容为**编码器级标定**——homing offset(把当前位置定义为编码器半圈 2047)+ 各关节实测行程
range_min/max,与臂的连杆长度/几何尺寸**无关**。因此放大臂同样适用,但**新臂必须重新标定,
旧臂的标定值不能直接套用**。

部署位置:

- 20T 板:`~/calibrate-so101/`(主用,串口在板上)
- 本机:`~/gosim/calibrate-so101/`(源码备份)

## 一、环境要求(20T 上已验证)

- Python 环境:`/home/HwHiAiUser/.conda/envs/gosim/bin/python`(已装 dora、scservo_sdk、draccus 等)
- dora 运行时(gosim 环境已配好)
- 依赖清单见 `pyproject.toml`,缺包时:`pip install -e .`

## 二、前置步骤:确认端口(1 分钟)

串口名(ttyACM0/1)会因插拔顺序变化,标定前先确认哪个是机械臂:

```bash
/home/HwHiAiUser/.conda/envs/gosim/bin/python ~/identify_ports.py
```

当前实况(2026-10-11):**ttyACM0 = 机械臂(ID 1-6),ttyACM1 = 底盘总线(ID 7-11,含云台 10/11)**。
若输出与此不符,以脚本输出为准。

## 三、键盘标定流程(主力流程)

### 1. 改 yml 里的端口和名字

打开对应数据流文件,确认两个环境变量:

| 文件 | 用途 | 默认 PORT | 默认 ARM_NAME |
|---|---|---|---|
| `dora_calibrate_follower.yml` | 从臂(follower) | /dev/ttyACM0 | SO101_1.14x(1.14 倍放大臂) |
| `dora_calibrate_follower2.yml` | 第二从臂 | /dev/ttyACM3 | SO101-follower2 |
| `dora_calibrate_leader.yml` | 主臂(leader) | /dev/ttyACM0 | SO101-leader |
| `dora_calibrate_leader2.yml` | 第二主臂 | /dev/ttyACM2 | SO101-leader2 |

- `PORT` 改成 `identify_ports.py` 确认的机械臂端口
- `ARM_NAME` 决定输出文件名(`{ARM_NAME}.json`),主/从臂名字要区分开;放大臂当前用 `SO101_1.14x`

### 2. 在程序目录启动数据流

```bash
cd ~/calibrate-so101
dora up dora_calibrate_follower.yml
```

⚠️ 必须在程序目录下运行,否则标定结果会写到别处(默认 `CALIBRATION_DIR=./.calibration/` 是相对路径)。

### 3. 按提示操作(两个按键)

1. 终端出现 "Move ... to the middle of its range of motion" 后,**手动把每个关节摆到行程中位**,按 **`m`**
   → 程序把当前位置定义为编码器半圈(2047),写入 homing offset 到电机 EEPROM,开始实时记录行程
2. 出现 "Move all joints sequentially..." 后,**手动把每个关节从一端推到另一端(全行程)**,按 **`e`**
   → 程序把 `{drive_mode, homing_offset, range_min, range_max}` 写入每个电机 EEPROM,
   并保存到 `.calibration/{ARM_NAME}.json`

### 4. 结束

看到 "Calibration saved to ..." 后按 `Ctrl+C` 退出数据流。

## 四、GUI 行程精调(可选,需显示器)

键盘流程靠手推全程记录行程,较粗略;GUI 可目视找限位、精调到编码器单位。需要图形界面
(板子无显示器时跳过,或 X11 转发)。

```bash
cd ~/calibrate-so101
PORT=/dev/ttyACM0 ARM_NAME=SO101-follower \
  /home/HwHiAiUser/.conda/envs/gosim/bin/python gui_calibrate.py
```

- 拖动滑条关节跟随运动;把每个关节推到机械限位,range_min/max 手柄对准限位
- `SAVE` 随时写入 EEPROM;关窗后自动保存到 `.calibration/{ARM_NAME}.json`
- GUI 只改行程,**不动 homing offset**——建议先跑键盘流程定 homing,再用 GUI 精调行程

## 五、标定结果去哪了、给谁用

1. **电机 EEPROM**:homing offset + 限位直接写进每个舵机,断电不丢
2. **JSON 文件**:`~/calibrate-so101/.calibration/{ARM_NAME}.json`,控制节点 `main.py` 按
   `CALIBRATION_DIR/{ARM_NAME}.json` 读取(两边路径/名字要一致)
3. **bridge 同步**:板上 rebot-hw-dora-node 的 bridge 读
   `~/octos-deploy/rebot-hw-dora-node/calibration/so101.json`——重新标定后把新 JSON 同步过去,bridge 才用新值

## 六、注意事项与坑

1. **标定会覆盖 EEPROM 现有标定值**。现在臂上的 homing/限位是旧臂的标定;跑之前确认接的是要标定的臂。
   旧值备份:本机 `~/gosim/SO101-follower.json`、`~/Dorobot/operating_platform/robot/components/arm_normal_so101_v1/.calibration/`
2. **1.14 倍放大臂必须重标**:horn 安装角和机械限位都变了,旧 JSON 直接套用会导致零位错误
3. **端口会漂移**:ttyACM 编号随插拔变化,每次标定前用 `identify_ports.py` 确认
4. 标定期间舵机扭矩自动关闭(程序自己处理),手动推关节是安全的;标定完扭矩恢复 OFF,正常使用由控制节点使能
5. `dora up` 的目录就是标定文件落盘的目录,别从别的目录跑
6. 波特率不用管:板上的 WCH 适配器是 CDC-ACM 虚拟串口,主机端无需设置;舵机端是 1M(出厂即如此)
