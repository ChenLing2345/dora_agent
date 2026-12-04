"""SO-101 行程标定 GUI 启动脚本。

与 calibrate.py / main.py 使用相同的环境变量约定,可直接运行(不需要 dora):

    PORT=/dev/ttyACM0 ARM_NAME=SO101-follower python gui_calibrate.py

流程建议:
  1. 先跑键盘标定流程(dora_calibrate_*.yml)写入 homing offset 和粗略行程;
  2. 再运行本脚本,用 GUI 目视把每个关节推到机械限位、精调 range_min/max;
  3. 关闭窗口后,标定结果自动写回电机 EEPROM 并保存到 .calibration/{ARM_NAME}.json。

注意:
  - 需要图形界面(pygame 窗口),无显示器环境不可用;
  - GUI 只改行程范围,不动 homing offset(保留 EEPROM 中的现有值)。
"""

import os
from pathlib import Path

import draccus

from motors.feetech import FeetechMotorsBus
from motors import Motor, MotorCalibration, MotorNormMode
from motors.calibration_gui import RangeFinderGUI

PORT = os.getenv("PORT")
ARM_NAME = os.getenv("ARM_NAME", "SO101-Arm")
CALIBRATION_DIR = os.getenv("CALIBRATION_DIR", "./.calibration/")
USE_DEGRESS = os.getenv("USE_DEGRESS", "True")


def env_to_bool(env_value: str, default: bool = True) -> bool:
    """将环境变量字符串转换为布尔值"""
    if env_value is None:
        return default

    true_values = {'True', 'true', '1', 'yes', 'on', 't', 'y'}
    false_values = {'False', 'false', '0', 'no', 'off', 'f', 'n'}

    value_lower = env_value.strip().lower()

    if value_lower in true_values:
        return True
    elif value_lower in false_values:
        return False
    else:
        raise ValueError(f"无效的布尔值: {env_value}")


def save_calibration(calibration: dict, fpath: Path) -> None:
    """与 calibrate.py 相同的 JSON 保存格式(draccus)。"""
    with open(fpath, "w") as f, draccus.config_type("json"):
        draccus.dump(calibration, f, indent=4)


def main():
    use_degrees = env_to_bool(USE_DEGRESS)
    calibration_dir = Path(CALIBRATION_DIR)
    calibration_dir.mkdir(parents=True, exist_ok=True)
    calibration_fpath = calibration_dir / f"{ARM_NAME}.json"

    norm_mode_body = MotorNormMode.DEGREES if use_degrees else MotorNormMode.RANGE_M100_100

    arm_bus = FeetechMotorsBus(
        port=PORT,
        motors={
            "shoulder_pan": Motor(1, "sts3215", norm_mode_body),
            "shoulder_lift": Motor(2, "sts3215", norm_mode_body),
            "elbow_flex": Motor(3, "sts3215", norm_mode_body),
            "wrist_flex": Motor(4, "sts3215", norm_mode_body),
            "wrist_roll": Motor(5, "sts3215", norm_mode_body),
            "gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
        },
    )

    arm_bus.connect()
    print(f"[{ARM_NAME}] 已连接 {PORT},打开标定窗口(拖动滑条找限位,SAVE 可随时写入 EEPROM)...")

    try:
        # 按 5 个臂关节 + 夹爪分组显示;GUI 从电机 EEPROM 读取现有标定
        groups = {
            "arm": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            "gripper": ["gripper"],
        }
        gui = RangeFinderGUI(arm_bus, groups=groups)
        calibration = gui.run()  # 窗口关闭后返回最终标定

        # 写回电机 EEPROM,并保存 JSON(main.py 按此路径读取)
        arm_bus.write_calibration(calibration)
        save_calibration(calibration, calibration_fpath)
        print("Calibration saved to", calibration_fpath)
    finally:
        arm_bus.disconnect(disable_torque=True)


if __name__ == "__main__":
    main()
