#!/usr/bin/env python
"""识别舵机总线:扫描每个串口,输出舵机数量,判断哪个是机械臂、哪个是移动底盘,
并在底盘总线上区分底盘舵机和环境相机云台舵机。

判定逻辑(两层):
  A. 已知映射优先 —— KNOWN_MAP 里的 ID 直接按角色判定
     (2026-10-11 经"动一动"实测确认:ID 1-6 机械臂关节、7-9 底盘、10-11 云台)
  B. 未命中的 ID 走指纹打分:
     1. 是否含 ID 1 —— SO-101 机械臂标准布局 ID 1-6
     2. 舵机数量 —— 机械臂 6 个(5 轴 + 夹爪);典型底盘 3 个
     3. 标定指纹 —— 标定过的舵机有自定义行程限位(≠ [0,4095]);
        出厂默认限位 = 从未标定
  所有证据都打印,已知映射与指纹不一致时打 ⚠ 告警。

用法:
  python identify_ports.py               # 扫描所有 /dev/ttyACM*
  python identify_ports.py /dev/ttyACM0  # 只扫指定端口
  python identify_ports.py --watch /dev/ttyACM1  # 动一动识别:扭矩 OFF 时手动
       转动设备,实时看各 ID 位置变化幅度(Ctrl+C 停止)
"""
import sys
import time
import glob

import scservo_sdk as scs

# ================= 已知设备映射(2026-10-11 "动一动"实测确认)=================
# 舵机 ID -> 角色。命中则直接判定,跳过指纹推断。
# 若以后换舵机/重配 ID,改这里即可;指纹与角色预期不符会打 ⚠ 告警。
KNOWN_MAP = {
    1: "机械臂关节", 2: "机械臂关节", 3: "机械臂关节",
    4: "机械臂关节", 5: "机械臂关节", 6: "机械臂关节",
    7: "底盘舵机", 8: "底盘舵机", 9: "底盘舵机",
    10: "环境相机云台", 11: "环境相机云台",
}
# 角色 -> 期望的标定状态:标定过的角色应有限位自定义值;底盘舵机应为出厂默认
ROLE_EXPECT_CALIBRATED = {
    "机械臂关节": True,
    "环境相机云台": True,
    "底盘舵机": False,
}

MODEL_NAMES = {777: "STS3215", 2825: "STS3250", 11272: "SM8512BL", 1284: "SCS0009"}
BAUD_NAMES = {0: "1M", 1: "500K", 2: "250K", 3: "128K", 4: "115.2K", 5: "57.6K", 6: "38.4K", 7: "19.2K"}

# STS3215 控制表: Min_Position_Limit=9, Max_Position_Limit=11, Homing_Offset=31(11位符号幅值), Baud_Rate=6
ADDR_LIMIT_MIN, ADDR_LIMIT_MAX, ADDR_HOMING, ADDR_BAUD = 9, 11, 31, 6
ADDR_POS = 56
FACTORY_LIMITS = (0, 4095)


def decode_sign_magnitude(val, bits=11):
    mag = val & ((1 << (bits - 1)) - 1)
    return -mag if (val & (1 << (bits - 1))) else mag


def scan_port(port_name):
    """ping ID 1-16,返回 {id: {model, limits, homing, baud}};打开失败返回 None"""
    ph = scs.PortHandler(port_name)
    if not ph.openPort():
        return None
    pkt = scs.PacketHandler(scs.SCS_END)
    servos = {}
    for mid in range(1, 17):
        model, result, _ = pkt.ping(ph, mid)
        if result != scs.COMM_SUCCESS:
            continue
        rmin, _, _ = pkt.read2ByteTxRx(ph, mid, ADDR_LIMIT_MIN)
        rmax, _, _ = pkt.read2ByteTxRx(ph, mid, ADDR_LIMIT_MAX)
        hom, _, _ = pkt.read2ByteTxRx(ph, mid, ADDR_HOMING)
        baud, _, _ = pkt.read1ByteTxRx(ph, mid, ADDR_BAUD)
        servos[mid] = {
            "model": model,
            "limits": (rmin, rmax),
            "homing": decode_sign_magnitude(hom),
            "baud": BAUD_NAMES.get(baud, "v=%s" % baud),
        }
    ph.closePort()
    return servos


def judge(servos):
    """返回 (总线判定, 证据列表, arm分, 底盘分)。

    已知映射命中时每个 ID 投 10 分(压过指纹推断);全部未知才走指纹打分。
    """
    ids = sorted(servos)
    n = len(ids)
    has_id1 = 1 in ids
    factory = [i for i in ids if servos[i]["limits"] == FACTORY_LIMITS]

    arm_score, chassis_score = 0, 0
    reasons = []

    # ---- A. 已知映射(权重 10/ID) ----
    known = {i: KNOWN_MAP[i] for i in ids if i in KNOWN_MAP}
    known_arm = [i for i, r in known.items() if r == "机械臂关节"]
    known_chassis = [i for i, r in known.items() if r in ("底盘舵机", "环境相机云台")]
    if known:
        if known_arm:
            arm_score += 10 * len(known_arm)
            reasons.append("已知映射: %s 为机械臂关节" % known_arm)
        if known_chassis:
            chassis_score += 10 * len(known_chassis)
            reasons.append("已知映射: %s 为底盘机构(底盘舵机/云台)" % known_chassis)

    # ---- B. 指纹打分(仅对未命中的 ID 起效) ----
    unknown = [i for i in ids if i not in KNOWN_MAP]
    if unknown:
        if 1 in unknown:
            arm_score += 2
            reasons.append("未命中已知映射的 ID 含 1(SO-101 标准布局)")
        else:
            chassis_score += 1
            reasons.append("未命中已知映射的 ID 从 %s 起(非机械臂标准布局)" % unknown[0])
        unknown_factory = [i for i in unknown if servos[i]["limits"] == FACTORY_LIMITS]
        if unknown_factory:
            chassis_score += 2
            reasons.append("%d 个未知 ID 为出厂默认限位(未标定)" % len(unknown_factory))
        else:
            arm_score += 2
            reasons.append("全部未知 ID 都有自定义限位(标定过)")
    else:
        if n == 6:
            arm_score += 1
            reasons.append("6 个舵机(机械臂 = 5 轴 + 夹爪)")
        if n == 3:
            chassis_score += 1
            reasons.append("3 个舵机(典型底盘配置)")

    # ---- 裁决 ----
    if known_arm and known_chassis:
        verdict = "混合总线(机械臂 + 底盘机构串在同一条链上)"
    else:
        verdict = "机械臂" if arm_score > chassis_score else "移动底盘"
    return verdict, reasons, arm_score, chassis_score


def watch_port(port_name):
    """动一动识别模式:实时读取各 ID 位置,打印累计变化幅度。Ctrl+C 停止。"""
    ph = scs.PortHandler(port_name)
    if not ph.openPort():
        print("%s: 打开失败" % port_name)
        return
    pkt = scs.PacketHandler(scs.SCS_END)
    ids = []
    for mid in range(1, 17):
        model, r, _ = pkt.ping(ph, mid)
        if r == scs.COMM_SUCCESS:
            ids.append(mid)
    if not ids:
        print("%s: 未发现舵机" % port_name)
        ph.closePort()
        return
    print("监控 %s, ID: %s" % (port_name, ids))
    print("现在手动转动设备(扭矩需 OFF)。每个设备动几秒;动的 ID 就是它。Ctrl+C 停止。")
    minv, maxv = {}, {}
    t0 = time.time()
    try:
        while True:
            for mid in ids:
                pos, _, _ = pkt.read2ByteTxRx(ph, mid, ADDR_POS)
                if mid not in minv:
                    minv[mid] = pos
                    maxv[mid] = pos
                else:
                    minv[mid] = min(minv[mid], pos)
                    maxv[mid] = max(maxv[mid], pos)
            amp = "  ".join("ID%d:Δ%d" % (m, maxv[m] - minv[m]) for m in ids)
            print("t=%4.0fs | %s" % (time.time() - t0, amp), flush=True)
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("停止。变化幅度大的 ID 就是你转动过的设备。")
    ph.closePort()


GROUP_ORDER = ["机械臂关节", "底盘舵机", "环境相机云台"]


def role_of(mid, servos):
    """返回 (角色标签, 告警或 None)。已知映射优先,否则指纹推断。"""
    s = servos[mid]
    calibrated = s["limits"] != FACTORY_LIMITS
    if mid in KNOWN_MAP:
        role = KNOWN_MAP[mid]
        if calibrated != ROLE_EXPECT_CALIBRATED[role]:
            return role, "⚠ 指纹与已知映射不一致(检查是否换过舵机/重配过 ID)"
        return role, None
    return ("指纹推断: 标定机构" if calibrated else "指纹推断: 未标定设备"), None


def print_bus(port, servos):
    verdict, reasons, a, c = judge(servos)
    ids = sorted(servos)
    print("\n===== %s ===== 判定: %s  (arm 分 %d vs 底盘分 %d)" % (port, verdict, a, c))
    print("舵机数量: %d, ID: %s" % (len(ids), ids))

    # 按角色分组展示:机械臂关节 / 底盘舵机 / 环境相机云台 各自独立成块
    groups, warnings = {}, {}
    for mid in ids:
        role, warn = role_of(mid, servos)
        groups.setdefault(role, []).append(mid)
        if warn:
            warnings[mid] = warn

    def order_key(item):
        role = item[0]
        return (0, GROUP_ORDER.index(role)) if role in GROUP_ORDER else (1, role)

    for role, gids in sorted(groups.items(), key=order_key):
        print("\n【%s】%d 个: ID %s" % (role, len(gids), gids))
        for mid in gids:
            s = servos[mid]
            warn = "  " + warnings[mid] if mid in warnings else ""
            print("  ID %d: 型号 %s, 限位 %s, homing %d, 波特率 %s%s" % (
                mid, MODEL_NAMES.get(s["model"], s["model"]), s["limits"], s["homing"], s["baud"], warn))
    for r in reasons:
        print("  · %s" % r)


def main():
    if len(sys.argv) >= 2 and sys.argv[1] == "--watch":
        watch_port(sys.argv[2])
        return
    ports = sys.argv[1:] if len(sys.argv) > 1 else sorted(glob.glob("/dev/ttyACM*"))
    for port in ports:
        servos = scan_port(port)
        if servos is None:
            print("\n===== %s ===== 打开失败" % port)
            continue
        if not servos:
            print("\n===== %s ===== 未发现舵机" % port)
            continue
        print_bus(port, servos)


if __name__ == "__main__":
    main()
