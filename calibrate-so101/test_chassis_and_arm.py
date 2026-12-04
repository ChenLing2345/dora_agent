#!/usr/bin/env python3
"""底盘舵机 + SO101 机械臂硬件冒烟测试.

默认只扫描和读取,不会让舵机运动。确认 ID 映射正确后,再显式加 --move
做当前位置附近的小幅往返测试。
"""

from __future__ import annotations

import argparse
import glob
import json
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path


SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from motors import Motor, MotorCalibration, MotorNormMode  # noqa: E402
from motors.feetech import FeetechMotorsBus, OperatingMode  # noqa: E402


ADDR_MODEL = 3
ADDR_MIN_LIMIT = 9
ADDR_MAX_LIMIT = 11
ADDR_HOMING = 31
ADDR_TORQUE = 40
ADDR_ACC = 41
ADDR_GOAL_POS = 42
ADDR_PRESENT_POS = 56
ADDR_PRESENT_VOLTAGE = 62
ADDR_PRESENT_TEMP = 63
ADDR_MOVING = 66

MAX_POS = 4095
FACTORY_LIMITS = (0, MAX_POS)

ARM_IDS = set(range(1, 7))
CHASSIS_IDS = {7, 8, 9}
GIMBAL_IDS = {10, 11}
KNOWN_IDS = ARM_IDS | CHASSIS_IDS | GIMBAL_IDS
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
ARM_MOTORS = {
    "shoulder_pan": Motor(1, "sts3215", MotorNormMode.DEGREES),
    "shoulder_lift": Motor(2, "sts3215", MotorNormMode.DEGREES),
    "elbow_flex": Motor(3, "sts3215", MotorNormMode.DEGREES),
    "wrist_flex": Motor(4, "sts3215", MotorNormMode.DEGREES),
    "wrist_roll": Motor(5, "sts3215", MotorNormMode.DEGREES),
    "gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
}

ROLE_LABELS = {
    "arm": "机械臂",
    "chassis": "底盘舵机",
    "gimbal": "环境相机云台",
    "unknown": "未知设备",
}

EXPECTED_IDS = {
    "arm": [1, 2, 3, 4, 5, 6],
    "chassis": [7, 8, 9],
    "gimbal": [10, 11],
}

MODEL_NAMES = {
    777: "STS3215",
    2825: "STS3250",
    11272: "SM8512BL",
    1284: "SCS0009",
}


@dataclass(frozen=True)
class PortScan:
    port: str
    servos: dict[int, dict[str, int | tuple[int, int]]]
    error: str | None = None


def decode_sign_magnitude(value: int, bits: int = 11) -> int:
    magnitude = value & ((1 << (bits - 1)) - 1)
    return -magnitude if value & (1 << (bits - 1)) else magnitude


def role_for_id(servo_id: int) -> str:
    if servo_id in ARM_IDS:
        return "arm"
    if servo_id in CHASSIS_IDS:
        return "chassis"
    if servo_id in GIMBAL_IDS:
        return "gimbal"
    return "unknown"


def expected_ids_for_role(role: str) -> list[int]:
    return list(EXPECTED_IDS.get(role, []))


def safe_target(position: int, delta: int, min_limit: int, max_limit: int) -> int:
    low = max(0, min_limit)
    high = min(MAX_POS, max_limit)
    if high < low:
        low, high = 0, MAX_POS
    return max(low, min(high, position + delta))


def motion_plan(position: int, amplitude: int, min_limit: int, max_limit: int) -> list[int]:
    return [
        safe_target(position, amplitude, min_limit, max_limit),
        safe_target(position, -amplitude, min_limit, max_limit),
        safe_target(position, 0, min_limit, max_limit),
    ]


def calibrated_zero_raw_targets(
    calibration: dict[str, MotorCalibration],
    include_gripper: bool = False,
) -> dict[str, int]:
    names = list(ARM_JOINTS)
    if include_gripper:
        names.append("gripper")
    return {
        name: int((calibration[name].range_min + calibration[name].range_max) / 2)
        for name in names
        if name in calibration
    }


def interpolated_joint_steps(
    current: dict[str, float],
    target: dict[str, float],
    step_deg: float,
) -> list[dict[str, float]]:
    if step_deg <= 0:
        raise ValueError("step_deg must be > 0")
    max_delta = max((abs(target[name] - current[name]) for name in target), default=0.0)
    count = max(1, int(max_delta / step_deg + 0.999))
    steps = []
    for idx in range(1, count + 1):
        ratio = idx / count
        steps.append({
            name: current[name] + (target[name] - current[name]) * ratio
            for name in target
        })
    return steps


def ids_for_roles(servos: dict[int, dict[str, int]], roles: set[str]) -> list[int]:
    return [servo_id for servo_id in sorted(servos) if role_for_id(servo_id) in roles]


def lsusb_mentions_orbbec(output: str) -> bool:
    text = output.lower()
    return any(marker in text for marker in ("orbbec", "obsensor", "gemini", "2bc5:"))


def run_lsusb() -> str:
    try:
        result = subprocess.run(
            ["lsusb"],
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=3,
        )
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return ""
    return result.stdout or ""


def import_scs():
    try:
        import scservo_sdk as scs
    except ImportError as exc:
        raise SystemExit(
            "缺少 scservo_sdk。请在 20T 的 gosim 环境运行,例如:\n"
            "  /home/HwHiAiUser/.conda/envs/gosim/bin/python test_chassis_and_arm.py\n"
        ) from exc
    return scs


class ServoBus:
    def __init__(self, port: str, baudrate: int = 1_000_000):
        self.port = port
        self.baudrate = baudrate
        self.scs = import_scs()
        self.port_handler = self.scs.PortHandler(port)
        self.packet_handler = self.scs.PacketHandler(self.scs.SCS_END)

    def __enter__(self) -> "ServoBus":
        if not self.port_handler.openPort():
            raise RuntimeError(f"打开串口失败: {self.port}")
        if not self.port_handler.setBaudRate(self.baudrate):
            raise RuntimeError(f"设置波特率失败: {self.port} @ {self.baudrate}")
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.port_handler.closePort()

    def _check(self, result: int, error: int, context: str) -> None:
        if result != self.scs.COMM_SUCCESS:
            msg = self.packet_handler.getTxRxResult(result)
            raise RuntimeError(f"{context}: 通信失败 {msg}")
        if error:
            msg = self.packet_handler.getRxPacketError(error)
            raise RuntimeError(f"{context}: 舵机错误 {msg}")

    def ping(self, servo_id: int) -> int | None:
        model, result, _error = self.packet_handler.ping(self.port_handler, servo_id)
        if result != self.scs.COMM_SUCCESS:
            return None
        return model

    def read1(self, servo_id: int, address: int) -> int:
        value, result, error = self.packet_handler.read1ByteTxRx(
            self.port_handler, servo_id, address
        )
        self._check(result, error, f"读 ID {servo_id} addr {address}")
        return value

    def read2(self, servo_id: int, address: int) -> int:
        value, result, error = self.packet_handler.read2ByteTxRx(
            self.port_handler, servo_id, address
        )
        self._check(result, error, f"读 ID {servo_id} addr {address}")
        return value

    def write1(self, servo_id: int, address: int, value: int) -> None:
        result, error = self.packet_handler.write1ByteTxRx(
            self.port_handler, servo_id, address, value
        )
        self._check(result, error, f"写 ID {servo_id} addr {address}={value}")

    def write2(self, servo_id: int, address: int, value: int) -> None:
        result, error = self.packet_handler.write2ByteTxRx(
            self.port_handler, servo_id, address, value
        )
        self._check(result, error, f"写 ID {servo_id} addr {address}={value}")

    def read_servo(self, servo_id: int) -> dict[str, int | tuple[int, int]]:
        model = self.ping(servo_id)
        if model is None:
            raise RuntimeError(f"ID {servo_id} 未响应")
        min_limit = self.read2(servo_id, ADDR_MIN_LIMIT)
        max_limit = self.read2(servo_id, ADDR_MAX_LIMIT)
        homing_raw = self.read2(servo_id, ADDR_HOMING)
        return {
            "model": model,
            "limits": (min_limit, max_limit),
            "homing": decode_sign_magnitude(homing_raw),
            "torque": self.read1(servo_id, ADDR_TORQUE),
            "position": self.read2(servo_id, ADDR_PRESENT_POS),
            "voltage_raw": self.read1(servo_id, ADDR_PRESENT_VOLTAGE),
            "temperature_c": self.read1(servo_id, ADDR_PRESENT_TEMP),
            "moving": self.read1(servo_id, ADDR_MOVING),
        }


def scan_port(port: str, baudrate: int, max_id: int) -> PortScan:
    try:
        with ServoBus(port, baudrate) as bus:
            servos = {}
            for servo_id in range(1, max_id + 1):
                if bus.ping(servo_id) is not None:
                    servos[servo_id] = bus.read_servo(servo_id)
            return PortScan(port=port, servos=servos)
    except Exception as exc:
        return PortScan(port=port, servos={}, error=str(exc))


def print_scan(scan: PortScan) -> None:
    print(f"\n===== {scan.port} =====")
    if scan.error:
        print(f"打开/扫描失败: {scan.error}")
        return
    if not scan.servos:
        print("未发现舵机")
        return
    print(f"发现 ID: {sorted(scan.servos)}")
    for servo_id, info in sorted(scan.servos.items()):
        role = ROLE_LABELS[role_for_id(servo_id)]
        limits = info["limits"]
        model = MODEL_NAMES.get(info["model"], str(info["model"]))
        voltage = info["voltage_raw"] / 10.0
        calibrated = "已标定限位" if limits != FACTORY_LIMITS else "出厂限位"
        print(
            f"  ID {servo_id:>2} [{role}] model={model} "
            f"pos={info['position']} limits={limits} {calibrated} "
            f"homing={info['homing']} torque={info['torque']} "
            f"moving={info['moving']} temp={info['temperature_c']}C voltage={voltage:.1f}V"
        )


def print_summary(scans: list[PortScan]) -> None:
    seen = {}
    for scan in scans:
        for servo_id in scan.servos:
            seen.setdefault(role_for_id(servo_id), []).append((scan.port, servo_id))
    print("\n===== 汇总 =====")
    for role in ("arm", "chassis", "gimbal", "unknown"):
        pairs = seen.get(role, [])
        label = ROLE_LABELS[role]
        if pairs:
            text = ", ".join(f"{port}:ID{servo_id}" for port, servo_id in pairs)
            print(f"{label}: {text}")
        else:
            print(f"{label}: 未发现")
    if len(seen.get("arm", [])) < 6:
        print("⚠ 机械臂 ID 1-6 未全部发现,先检查串口/供电/接线。")
    if len(seen.get("chassis", [])) < 3:
        print("⚠ 底盘舵机 ID 7-9 未全部发现,先检查底盘总线。")

    for role in ("arm", "chassis"):
        expected = set(expected_ids_for_role(role))
        found = {servo_id for _port, servo_id in seen.get(role, [])}
        missing = sorted(expected - found)
        extra = sorted(found - expected)
        if not missing and not extra:
            print(f"{ROLE_LABELS[role]} ID 映射正常: {sorted(expected)}")
        if missing:
            print(f"⚠ {ROLE_LABELS[role]} 缺少 ID: {missing}")
        if extra:
            print(f"⚠ {ROLE_LABELS[role]} 出现非预期 ID: {extra}")


def print_sensor_checks(lidar_path: str, check_camera: bool) -> None:
    print("\n===== 传感器可见性检查 =====")
    lidar = Path(lidar_path)
    if lidar.exists():
        access = []
        if lidar.is_char_device():
            access.append("字符设备")
        if lidar.stat().st_mode:
            access.append("存在")
        print(f"激光雷达: {lidar_path} 可见 ({', '.join(access) or '存在'})")
    else:
        print(f"⚠ 激光雷达: 未找到 {lidar_path}")

    if not check_camera:
        return
    lsusb_text = run_lsusb()
    if lsusb_text and lsusb_mentions_orbbec(lsusb_text):
        print("奥比中光 Gemini335: lsusb 已发现 Orbbec/OBSENSOR/Gemini 设备")
    elif lsusb_text:
        print("⚠ 奥比中光 Gemini335: lsusb 未看到 Orbbec/OBSENSOR/Gemini")
    else:
        print("⚠ 奥比中光 Gemini335: 无法运行 lsusb 或无输出")

    video_devices = sorted(glob.glob("/dev/video*"))
    if video_devices:
        print(f"视频节点: {', '.join(video_devices)}")
    else:
        print("视频节点: 未发现 /dev/video* (Gemini335 用 SDK 枚举时不一定只看 video 节点)")


def load_arm_calibration(path: str) -> dict[str, MotorCalibration]:
    with open(path, "r", encoding="utf-8") as f:
        raw = json.load(f)
    return {
        name: MotorCalibration(
            id=int(item["id"]),
            drive_mode=int(item.get("drive_mode", 0)),
            homing_offset=int(item.get("homing_offset", 0)),
            range_min=int(item["range_min"]),
            range_max=int(item["range_max"]),
        )
        for name, item in raw.items()
    }


def build_arm_bus(port: str, calibration: dict[str, MotorCalibration]) -> FeetechMotorsBus:
    return FeetechMotorsBus(port=port, motors=ARM_MOTORS, calibration=calibration)


def print_calibrated_arm_state(port: str, calibration_path: str) -> None:
    calibration = load_arm_calibration(calibration_path)
    bus = build_arm_bus(port, calibration)
    bus.connect()
    try:
        degrees = bus.sync_read("Present_Position", ARM_JOINTS)
        gripper = bus.read("Present_Position", "gripper")
        raw = bus.sync_read("Present_Position", list(ARM_MOTORS), normalize=False)
        print("\n===== 机械臂标定角度读取 =====")
        print(f"串口: {port}")
        print(f"标定文件: {calibration_path}")
        for name in ARM_JOINTS:
            print(f"  {name:<14} {degrees[name]:>8.2f} deg   raw={raw[name]}")
        print(f"  {'gripper':<14} {gripper:>8.2f} %     raw={raw['gripper']}")
        print(f"  calibrated zero raw targets: {calibrated_zero_raw_targets(calibration)}")
    finally:
        bus.disconnect(disable_torque=True)


def configure_arm_for_position_mode(bus: FeetechMotorsBus, motors: list[str]) -> None:
    bus.disable_torque(motors)
    for motor in motors:
        bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)
        bus.write("Acceleration", motor, 20)
    bus.enable_torque(motors)


def move_arm_to_calibrated_zero(
    port: str,
    calibration_path: str,
    step_deg: float,
    settle_s: float,
    include_gripper: bool,
    keep_torque: bool,
) -> None:
    calibration = load_arm_calibration(calibration_path)
    bus = build_arm_bus(port, calibration)
    motors = list(ARM_JOINTS)
    if include_gripper:
        motors.append("gripper")

    bus.connect()
    try:
        current = bus.sync_read("Present_Position", motors)
        target = {name: 0.0 for name in ARM_JOINTS if name in motors}
        if include_gripper:
            target["gripper"] = 50.0

        print("\n===== 移动机械臂到标定零点 =====")
        print(f"串口: {port}")
        print(f"标定文件: {calibration_path}")
        print("目标: 五个机械臂关节 -> 0.0 deg")
        if include_gripper:
            print("夹爪目标: 50% (显式启用 --include-gripper-zero)")
        else:
            print("夹爪: 保持不动")
        print("当前:")
        for name in motors:
            unit = "deg" if name in ARM_JOINTS else "%"
            print(f"  {name:<14} {current[name]:>8.2f} {unit}")

        configure_arm_for_position_mode(bus, motors)
        for step in interpolated_joint_steps(current, target, step_deg):
            bus.sync_write("Goal_Position", step)
            time.sleep(settle_s)

        final = bus.sync_read("Present_Position", motors)
        print("最终:")
        for name in motors:
            unit = "deg" if name in ARM_JOINTS else "%"
            print(f"  {name:<14} {final[name]:>8.2f} {unit}")
    finally:
        bus.disconnect(disable_torque=not keep_torque)


def watch_motion(port: str, baudrate: int, ids: list[int], seconds: float) -> None:
    if not ids:
        return
    print(f"\n===== 手动动一动监控 {port} ID {ids} =====")
    print("现在用手轻轻转动要测试的关节/底盘舵机,观察 Δ 是否变大。")
    with ServoBus(port, baudrate) as bus:
        first = {servo_id: bus.read2(servo_id, ADDR_PRESENT_POS) for servo_id in ids}
        low = dict(first)
        high = dict(first)
        deadline = time.time() + seconds
        while time.time() < deadline:
            parts = []
            for servo_id in ids:
                pos = bus.read2(servo_id, ADDR_PRESENT_POS)
                low[servo_id] = min(low[servo_id], pos)
                high[servo_id] = max(high[servo_id], pos)
                parts.append(f"ID{servo_id}:pos={pos} Δ={high[servo_id] - low[servo_id]}")
            print("  " + " | ".join(parts), flush=True)
            time.sleep(0.5)


def move_small_round_trip(
    port: str,
    baudrate: int,
    servos: dict[int, dict[str, int | tuple[int, int]]],
    ids: list[int],
    amplitude: int,
    settle_s: float,
    keep_torque: bool,
) -> None:
    if not ids:
        return
    print(f"\n===== 小幅运动测试 {port} ID {ids} =====")
    print(f"幅度 raw ±{amplitude}; 会回到起始位置。请确保机械臂/底盘离人和障碍物有距离。")
    with ServoBus(port, baudrate) as bus:
        try:
            for servo_id in ids:
                bus.write1(servo_id, ADDR_ACC, 20)
                bus.write1(servo_id, ADDR_TORQUE, 1)
            time.sleep(0.2)
            for servo_id in ids:
                info = servos[servo_id]
                position = int(info["position"])
                min_limit, max_limit = info["limits"]
                for target in motion_plan(position, amplitude, min_limit, max_limit):
                    print(f"  ID{servo_id}: {position} -> {target}")
                    bus.write2(servo_id, ADDR_GOAL_POS, target)
                    time.sleep(settle_s)
                final_pos = bus.read2(servo_id, ADDR_PRESENT_POS)
                print(f"  ID{servo_id}: final pos={final_pos}")
        finally:
            if not keep_torque:
                for servo_id in ids:
                    try:
                        bus.write1(servo_id, ADDR_TORQUE, 0)
                    except Exception as exc:
                        print(f"  ID{servo_id}: 断扭矩失败: {exc}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="扫描并测试 SO101 机械臂(ID 1-6)、底盘舵机(ID 7-9)、雷达和 Gemini335。默认不运动。"
    )
    parser.add_argument("ports", nargs="*", help="串口,默认扫描 /dev/ttyACM*")
    parser.add_argument("--baudrate", type=int, default=1_000_000, help="默认 1000000")
    parser.add_argument("--max-id", type=int, default=16, help="扫描最大 ID,默认 16")
    parser.add_argument(
        "--roles",
        default="arm,chassis",
        help="测试角色: arm,chassis,gimbal,unknown 的逗号列表; 默认 arm,chassis",
    )
    parser.add_argument(
        "--watch",
        action="store_true",
        help="扫描后进入手动动一动监控,不会主动运动",
    )
    parser.add_argument("--watch-seconds", type=float, default=8.0, help="手动监控秒数")
    parser.add_argument(
        "--move",
        action="store_true",
        help="主动做小幅往返运动。默认关闭; 确认 ID 映射正确后再加。",
    )
    parser.add_argument("--amplitude", type=int, default=30, help="运动幅度 raw encoder ticks")
    parser.add_argument("--settle-s", type=float, default=0.6, help="每个目标等待秒数")
    parser.add_argument("--keep-torque", action="store_true", help="运动后保持扭矩")
    parser.add_argument("--lidar", default="/dev/ttyUSB0", help="激光雷达串口,默认 /dev/ttyUSB0")
    parser.add_argument(
        "--skip-sensors",
        action="store_true",
        help="跳过 /dev/ttyUSB0 和 Gemini335 可见性检查",
    )
    parser.add_argument(
        "--arm-calibration",
        default=str(SCRIPT_DIR / ".calibration" / "SO101_1.14x.json"),
        help="机械臂标定文件,默认 .calibration/SO101_1.14x.json",
    )
    parser.add_argument(
        "--arm-port",
        default=None,
        help="机械臂串口。未指定时自动选择扫到 ID 1-6 的 /dev/ttyACM*。",
    )
    parser.add_argument(
        "--arm-calibrated-read",
        action="store_true",
        help="用标定文件读取并打印机械臂当前角度,不运动。",
    )
    parser.add_argument(
        "--arm-zero",
        action="store_true",
        help="使用标定文件把五个机械臂关节移动到 0 度。需要同时加 --i-understand-arm-zero。",
    )
    parser.add_argument(
        "--i-understand-arm-zero",
        action="store_true",
        help="确认已清空机械臂周围空间,并理解标定零点不一定是安全 home pose。",
    )
    parser.add_argument(
        "--zero-step-deg",
        type=float,
        default=3.0,
        help="标定零点移动插值步长,默认每步最多 3 度。",
    )
    parser.add_argument(
        "--include-gripper-zero",
        action="store_true",
        help="同时把夹爪移动到 50%%。默认不动夹爪。",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    roles = {item.strip() for item in args.roles.split(",") if item.strip()}
    invalid_roles = roles - {"arm", "chassis", "gimbal", "unknown"}
    if invalid_roles:
        raise SystemExit(f"未知 roles: {sorted(invalid_roles)}")

    ports = args.ports or sorted(glob.glob("/dev/ttyACM*"))
    if not ports:
        print("⚠ 未找到 /dev/ttyACM*。跳过舵机扫描,请确认舵机 USB 总线已连接。")

    scans = [scan_port(port, args.baudrate, args.max_id) for port in ports]
    for scan in scans:
        print_scan(scan)
    if scans:
        print_summary(scans)
    if not args.skip_sensors:
        print_sensor_checks(args.lidar, check_camera=True)

    arm_port = args.arm_port
    if arm_port is None:
        for scan in scans:
            if set(range(1, 7)).issubset(scan.servos):
                arm_port = scan.port
                break

    if args.arm_calibrated_read or args.arm_zero:
        if not arm_port:
            raise SystemExit("没有找到包含 ID 1-6 的机械臂串口。请用 --arm-port /dev/ttyACM? 指定。")
        if args.arm_calibrated_read:
            print_calibrated_arm_state(arm_port, args.arm_calibration)
        if args.arm_zero:
            if not args.i_understand_arm_zero:
                raise SystemExit(
                    "--arm-zero 会让真实机械臂运动。请先清空周围空间,确认标定文件正确,然后加 "
                    "--i-understand-arm-zero。"
                )
            move_arm_to_calibrated_zero(
                arm_port,
                args.arm_calibration,
                args.zero_step_deg,
                args.settle_s,
                args.include_gripper_zero,
                args.keep_torque,
            )

    for scan in scans:
        ids = ids_for_roles(scan.servos, roles)
        if args.watch:
            watch_motion(scan.port, args.baudrate, ids, args.watch_seconds)
        if args.move:
            move_small_round_trip(
                scan.port,
                args.baudrate,
                scan.servos,
                ids,
                args.amplitude,
                args.settle_s,
                args.keep_torque,
            )

    print("\n完成。默认/普通测试不代表负载能力,只证明串口通信和舵机基础响应。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
