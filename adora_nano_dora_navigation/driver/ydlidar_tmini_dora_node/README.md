# YDLIDAR T-mini Plus 原生 Dora 驱动

本目录用于以“项目内嵌厂商 SDK + C++ 原生 Dora 节点”的形式替换原 Oradar MS200 雷达。它不依赖 ROS1 或 ROS2，并且不得改变现有建图、定位、导航、避障、底盘控制和 Octos 的用户操作接口。

## 已验证硬件基线

- 测试日期：2026-10-11
- 主机：192.168.1.164（ARM64 Ubuntu 22.04）
- 设备：YDLIDAR Tmini Plus
- 固件版本：1.1
- 硬件版本：2
- 序列号：2026000800240132
- 串口：`/dev/ttyUSB0`
- 稳定串口路径：`/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`
- 波特率：230400
- SDK版本：1.2.3
- 健康状态：good
- 目标扫描频率：10 Hz
- 实测稳定扫描频率：约10 Hz
- 采样率：4 kHz
- 固定帧点数：404
- 扫描角输出范围：约 `[-180°, 180°]`
- 强度数据：有效

官方 `tmini_test` 已在164端完成连续静态扫描，连续有效帧超过20帧，未发生反复断连，并通过SIGINT完成正常停扫和断开。SDK编译期间的格式警告来自厂商源码，不影响本次静态库和官方测试程序的生成。

当前设备信息只报告型号 `Tmini Plus`，没有明确返回12 m或25 m子型号。因此最大量程必须保留为运行配置项；在型号资料或实测量程确认前，不能仅依据SDK所在资料文件夹名称判定。

## SDK构建

```bash
cd /home/HwHiAiUser/adora_nano_dora_navigation
cmake -S driver/ydlidar_tmini_dora_node/sdk \
  -B driver/ydlidar_tmini_dora_node/sdk-build \
  -DBUILD_SHARED_LIBS=OFF \
  -DBUILD_EXAMPLES=ON \
  -DBUILD_TEST=OFF \
  -DCMAKE_BUILD_TYPE=Release
cmake --build driver/ydlidar_tmini_dora_node/sdk-build --target tmini_test -j2
```

该过程只生成项目目录内的静态库和测试程序，不执行 `make install`，不会写入 `/usr/local`。

## 不可变兼容约束

以下用户侧名称和命令保持不变：

- `adora_nano_mapping.yml`
- `localization_keyboard.yml`
- `adora_nano_persistent_navigation.yml`
- `waypoints.yaml`
- `ms200_keyboard_map.*`
- `dora-point`
- `dora-localize`
- `adora_nav.py sync-map`
- `adora_nav.py quality`
- `adora-mapping`、`adora-localization`、`adora-navigation`
- 既有 Octos 启动命令

新硬件的角度方向、无效点和量程差异只允许在新驱动节点内部归一化。
