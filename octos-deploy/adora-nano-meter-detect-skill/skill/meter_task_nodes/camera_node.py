"""DEPRECATED (2026-09-14): adora-nano-meter-detect 的 dataflow 已改为复用 adora-nano-valve-operate
的相机节点（`-m valve_task_nodes.camera_node`，完整容错机制）。本文件保留
仅供测试/参考，不再被 meter-detect.yaml 引用。

Gemini335 RGB capture dora node for adora-nano-meter-detect (runs in orbbec venv).

收 trigger → 采一帧 RGB（坏帧检查+重试）→ 输出 capture_result（image_path）。
采集只取彩色帧，不取深度（仪表识别纯视觉）。
"""
from __future__ import annotations

import json
import os
import sys

# octos_camera 包来自 octos-dora-bridge（PYTHONPATH_OCTOS_CAMERA 或 PYTHONPATH）
_cam_path = os.environ.get("PYTHONPATH_OCTOS_CAMERA")
if _cam_path and _cam_path not in sys.path:
    sys.path.insert(0, _cam_path)
try:  # 本机无 octos_camera（测试 mock）
    from octos_camera.orbbec_gemini335 import Gemini335Camera
except ImportError:  # pragma: no cover - local dev machine
    Gemini335Camera = None  # type: ignore[assignment]


_CAM = None  # 跨 trigger 缓存的 pipeline（预热后正式采集复用，valve 同机制）


def capture_one(out: str, warmup_frames: int = 15, timeout_ms: int = 5000,
                attempts: int = 3, warmup_only: bool = False,
                flush_frames: int = 0) -> str:
    """采一帧 RGB 写 out（固定名覆盖式），坏帧（平场/空帧）自动重试。

    warmup_only=True 时只起流（不读帧不写文件）：让相机在机械臂运动前
    起流并保持——运动后才起流会撞上不稳定窗口 → USB 起流错乱、彩色平场
    （2026-09-14 真机：valve 运动前起流 2 次成功，meter 运动后 4 次失败）。

    flush_frames：正式读帧前先丢弃 SDK 队列里的堆积帧。运动期间产生的
    平场帧会堆积在队列（warmup 后无人消费），capture 直接读会拿到旧坏帧
    （valve 的 ffplay 预览持续消费所以无此问题）。
    """
    import cv2
    import numpy as np

    try:
        with open("/tmp/capenv.log", "w", encoding="utf-8") as fh:
            for k in sorted(os.environ):
                fh.write(f"{k}={os.environ[k]}\n")
    except OSError:
        pass

    global _CAM
    if _CAM is None:
        _CAM = Gemini335Camera(warmup_frames=warmup_frames)
    cam = _CAM
    if warmup_only:
        cam.open()
        return out
    for _ in range(max(0, int(flush_frames))):
        try:
            cam.read(timeout_ms=150)
        except Exception:  # noqa: BLE001 - 队列已空
            break
    last_error = None
    for i in range(max(1, attempts)):
        frame = cam.read(timeout_ms=timeout_ms)
        color = np.asarray(frame.color_bgr)
        if color.size == 0:
            last_error = "empty color frame"
            continue
        std = float(color.std())
        diag = {
            "std": round(std, 3),
            "mean": round(float(color.mean()), 2),
            "shape": tuple(color.shape),
            "gain": os.environ.get("OCTOS_CAMERA_GAIN"),
            "fmt": os.environ.get("OCTOS_CAMERA_COLOR_FORMAT"),
            "fix": os.environ.get("OCTOS_CAMERA_OUTPUT_COLOR_FIX"),
            "warmup": os.environ.get("METER_ORBBEC_WARMUP_FRAMES"),
        }
        print("CAPDIAG", diag, flush=True)
        try:
            with open("/tmp/capdiag.log", "a", encoding="utf-8") as fh:
                fh.write(f"CAPDIAG {diag}\n")
        except OSError:
            pass
        if std >= 1.0:
            os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
            if not cv2.imwrite(out, color):
                raise RuntimeError(f"failed to write {out}")
            return out
        last_error = f"flat color frame std={std:.3f} env={diag}"
        # 坏帧自愈（valve 同款，09-08/09-11 经验）：前几帧持续坏 → 软重启
        # 相机固件状态后重新打开 pipeline 再试。重启前必须先显式关旧
        # pipeline：否则设备消失后旧 cam 被 GC，pipeline 析构里 stop()
        # 抛 ob::Error 无法被 Python 捕获 → SIGABRT（2026-09-14 真机排查）
        if i == 5 and hasattr(Gemini335Camera, "reboot_first_device"):
            try:
                cam.close()
            except Exception:  # noqa: BLE001 - 设备可能已异常，关闭失败不阻断重启
                pass
            try:
                Gemini335Camera.reboot_first_device(wait_s=8.0)
                cam = Gemini335Camera(warmup_frames=warmup_frames)
                _CAM = cam
            except Exception:  # noqa: BLE001
                pass
    raise RuntimeError(f"bad Orbbec frame: {last_error}")


def main() -> None:
    import pyarrow as pa
    from dora import Node

    global _CAM
    node = Node("camera")
    out = os.environ.get("METER_CAMERA_OUT", "/tmp/meter_shot.jpg")
    warmup_frames = int(os.environ.get("METER_ORBBEC_WARMUP_FRAMES", "15"))
    timeout_ms = int(os.environ.get("METER_ORBBEC_TIMEOUT_MS", "5000"))
    attempts = int(os.environ.get("METER_ORBBEC_CAPTURE_ATTEMPTS", "3"))
    flush_frames = int(os.environ.get("METER_ORBBEC_FLUSH_FRAMES", "10"))
    for event in node:
        if event["type"] == "STOP":
            # 进程退出前显式关流（valve 同款，2026-09-14 排查）：
            # 不关流设备会被丢弃在推流状态 → 固件自复位 → 后续会话平场
            if _CAM is not None:
                try:
                    _CAM.close()
                except Exception:  # noqa: BLE001
                    pass
                _CAM = None
            break
        if event["type"] != "INPUT" or event["id"] != "trigger":
            continue
        payload = json.loads(event["value"].to_pylist()[0])
        request_id = str(payload.get("request_id", ""))
        # 目标路径由 orchestration 指定（直存 ~/Pictures/meter_results/
        # meter_latest.jpg，无 /tmp 中转）
        target = str(payload.get("out") or out)
        if payload.get("warmup"):
            try:
                capture_one(target, warmup_frames, timeout_ms, attempts,
                            warmup_only=True)
                node.send_output("capture_result", pa.array([
                    json.dumps({"request_id": request_id, "warmed": True})]))
            except Exception as exc:  # noqa: BLE001
                node.send_output("capture_result", pa.array([
                    json.dumps({"request_id": request_id, "error": str(exc)})]))
            continue
        try:
            capture_one(target, warmup_frames, timeout_ms, attempts,
                        flush_frames=flush_frames)
            node.send_output("capture_result", pa.array([
                json.dumps({"request_id": request_id, "image_path": target})]))
        except Exception as exc:  # noqa: BLE001
            node.send_output("capture_result", pa.array([
                json.dumps({"request_id": request_id, "error": str(exc)})]))


if __name__ == "__main__":
    main()
