#!/usr/bin/env python
"""单独控制舵机运动(安全模式)。

用法:
  python move_servo.py <ID> <时长秒> [速度] [端口]

示例:
  python move_servo.py 8 5            # 舵机8 转5秒, 速度100, 端口 /dev/ttyACM1
  python move_servo.py 9 10 150       # 舵机9 转10秒, 速度150
  python move_servo.py 6 2 200 /dev/ttyACM0   # 机械臂舵机(位置模式, /dev/ttyACM0)

行为:
  - 先读工作模式(33): 速度模式(1) -> 定时速度脉冲, 到点自动停;
    位置模式(0) -> 以 速度*时长 估算步幅写目标位置
  - 停稳后自动关闭扭矩, 全程只动指定 ID
"""
import sys
import time
import scservo_sdk as scs


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return
    mid = int(sys.argv[1])
    duration = float(sys.argv[2])
    speed = int(sys.argv[3]) if len(sys.argv) > 3 else 100
    port = sys.argv[4] if len(sys.argv) > 4 else "/dev/ttyACM1"

    ph = scs.PortHandler(port)
    if not ph.openPort():
        print("open fail")
        return
    pkt = scs.PacketHandler(scs.SCS_END)

    mode, _, _ = pkt.read1ByteTxRx(ph, mid, 33)
    pos0, _, _ = pkt.read2ByteTxRx(ph, mid, 56)
    print("ID %d: 模式 %d, 初始位置 %d, 时长 %.1fs, 速度 %d" % (mid, mode, pos0, duration, speed))

    pkt.write1ByteTxRx(ph, mid, 40, 1)   # 只使能目标舵机扭矩
    time.sleep(0.1)

    if mode == 1:                        # 速度模式: 定时脉冲, 到点自动停
        pkt.write2ByteTxRx(ph, mid, 46, speed)
        time.sleep(duration)
        pkt.write2ByteTxRx(ph, mid, 46, 0)
        time.sleep(0.3)
    else:                                # 位置模式: 步幅 = 速度 * 时长
        pkt.write2ByteTxRx(ph, mid, 46, min(speed, 500))
        pkt.write2ByteTxRx(ph, mid, 42, pos0 + int(speed * duration))
        time.sleep(duration + 0.5)

    pos1, _, _ = pkt.read2ByteTxRx(ph, mid, 56)
    pkt.write1ByteTxRx(ph, mid, 40, 0)   # 停稳后关扭矩
    delta = pos1 - pos0
    if delta < -2048:
        delta += 4096
    print("到位 %d, Δ %+d, 扭矩已关闭" % (pos1, delta))
    ph.closePort()


if __name__ == "__main__":
    main()
