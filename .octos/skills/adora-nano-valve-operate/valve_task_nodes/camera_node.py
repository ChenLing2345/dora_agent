"""Gemini335 RGB-D capture dora node (spec 3; dry-run support spec 6)."""
from __future__ import annotations

import json
import os
import subprocess
import sys
import threading
import time

_CAMERA_PYTHON = os.environ.get("VALVE_TASK_CAMERA_PYTHON")
if (
    _CAMERA_PYTHON
    and not os.environ.get("_VALVE_TASK_CAMERA_REEXEC")
    and os.path.abspath(sys.prefix) != os.path.abspath(os.path.dirname(os.path.dirname(_CAMERA_PYTHON)))
):
    os.environ["_VALVE_TASK_CAMERA_REEXEC"] = "1"
    os.execv(_CAMERA_PYTHON, [_CAMERA_PYTHON, *sys.argv])

import cv2
import numpy as np

# NOTE: dora/pyarrow import 下沉到 main_loop（本机无 dora，单测只测 capture_one）

try:  # available on 20T via octos-dora-bridge path; tests mock it
    import sys
    _cam_path = os.environ.get("PYTHONPATH_OCTOS_CAMERA")
    if _cam_path and _cam_path not in sys.path:
        sys.path.insert(0, _cam_path)  # yaml 只把它当自定义变量，须手动加入导入路径
    from octos_camera.orbbec_gemini335 import Gemini335Camera
except ImportError:  # pragma: no cover - local dev machine
    Gemini335Camera = None  # type: ignore[assignment]

from valve_task_nodes.preview import PreviewServer

_ORBBEC_CAMERA = None
_HELPER_MARKER = "__VALVE_CAPTURE_JSON__"
# 采集与预览共用同一个 SDK pipeline，读帧必须互斥（SDK 非线程安全）
_CAM_READ_LOCK = threading.Lock()


def _env_flag(name: str) -> bool:
    return os.environ.get(name, "").strip().lower() in ("1", "true", "yes", "on")


def close_cached_orbbec_camera(stop_pipeline: bool = False) -> None:
    """Forget the cached SDK camera; only stop the pipeline when explicitly requested."""
    global _ORBBEC_CAMERA
    cam = _ORBBEC_CAMERA
    _ORBBEC_CAMERA = None
    if stop_pipeline and cam is not None:
        cam.close()


def _stop_camera(reader) -> None:
    """STOP 时停 reader 并显式关闭缓存的 SDK pipeline。

    进程退出前不关流，设备会被丢弃在推流状态 → 固件看门狗自复位 →
    后续会话彩色流恒定值帧。
    """
    if reader is not None:
        reader.stop()
    try:
        close_cached_orbbec_camera(stop_pipeline=True)
    except Exception:  # noqa: BLE001 - 设备可能已异常，关闭失败不阻断节点退出
        print("[valve-task][camera] pipeline close failed on STOP", flush=True)


def _orbbec_camera(warmup_frames: int):
    global _ORBBEC_CAMERA
    if Gemini335Camera is None:
        raise RuntimeError("Gemini335Camera not available on this machine")
    if _ORBBEC_CAMERA is None:
        _ORBBEC_CAMERA = Gemini335Camera(warmup_frames=warmup_frames)
    return _ORBBEC_CAMERA


def _frame_quality_error(color_bgr, depth_mm) -> str | None:
    color = np.asarray(color_bgr)
    depth = np.asarray(depth_mm)
    if color.size == 0:
        return "empty color frame"
    if color.ndim < 3:
        spatial_std = np.asarray([float(color.std())])
    else:
        spatial_std = color.reshape(-1, color.shape[-1]).std(axis=0)
    max_channel_std = float(np.max(spatial_std))
    if max_channel_std < 1.0:
        color_min = float(np.min(color))
        color_max = float(np.max(color))
        channel_mean = (
            color.reshape(-1, color.shape[-1]).mean(axis=0)
            if color.ndim >= 3 else np.asarray([float(color.mean())])
        )
        return (
            "flat color frame "
            f"shape={tuple(color.shape)} dtype={color.dtype} "
            f"min={color_min:.3f} max={color_max:.3f} "
            f"mean={np.round(channel_mean, 3).tolist()} "
            f"channel_std={np.round(spatial_std, 3).tolist()}"
        )
    if depth.size == 0:
        return "empty depth frame"
    return None


def _read_valid_frame(cam, timeout_ms: int, attempts: int):
    last_error = None
    last_frame = None
    last_depth_mm = None
    for _ in range(max(1, attempts)):
        frame = cam.read(timeout_ms=timeout_ms)
        depth_mm = np.rint(frame.depth_m.astype(np.float32) * 1000.0).astype(np.uint16)
        last_frame = frame
        last_depth_mm = depth_mm
        last_error = _frame_quality_error(frame.color_bgr, depth_mm)
        if last_error is None:
            return frame, depth_mm
    if last_frame is not None and os.environ.get("VALVE_TASK_DEBUG_BAD_FRAME"):
        debug_dir = os.environ.get("VALVE_TASK_CAPTURE_DIR", "/tmp/valve_task")
        os.makedirs(debug_dir, exist_ok=True)
        cv2.imwrite(os.path.join(debug_dir, "bad-rgb.jpg"), np.asarray(last_frame.color_bgr))
        if last_depth_mm is not None:
            np.save(os.path.join(debug_dir, "bad-depth.npy"), last_depth_mm)
    raise RuntimeError(f"bad Orbbec frame: {last_error}")


def _intrinsics_dict(intr) -> dict:
    return {
        "fx": float(intr.fx), "fy": float(intr.fy),
        "cx": float(intr.cx), "cy": float(intr.cy),
        "width": int(intr.width), "height": int(intr.height),
    }


class OrbbecFrameReader:
    """Continuously drain the SDK pipeline and keep the newest valid RGB-D frame."""

    def __init__(self, config: dict) -> None:
        self.config = config
        self.cond = threading.Condition()
        self.latest = None
        self.error = None
        self.stopped = False
        self.thread = threading.Thread(target=self._loop, name="orbbec-frame-reader", daemon=True)

    def start(self) -> None:
        self.thread.start()

    def stop(self) -> None:
        with self.cond:
            self.stopped = True
            self.cond.notify_all()

    def _loop(self) -> None:
        warmup_frames = int(self.config.get("warmup_frames", 15))
        timeout_ms = int(self.config.get("timeout_ms", 5000))
        while True:
            with self.cond:
                if self.stopped:
                    return
            try:
                cam = _orbbec_camera(warmup_frames=warmup_frames)
                frame, depth_mm = _read_valid_frame(cam, timeout_ms=timeout_ms, attempts=1)
                snapshot = {
                    "color_bgr": np.asarray(frame.color_bgr).copy(),
                    "depth_mm": np.asarray(depth_mm).copy(),
                    "intrinsics": _intrinsics_dict(frame.intrinsics),
                }
                with self.cond:
                    self.latest = snapshot
                    self.error = None
                    self.cond.notify_all()
            except Exception as exc:  # noqa: BLE001 - keep the node alive and retry
                with self.cond:
                    self.error = exc
                    self.cond.notify_all()
                time.sleep(1.0)

    def snapshot(self, timeout_s: float) -> dict:
        deadline = time.monotonic() + timeout_s
        with self.cond:
            while self.latest is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    if self.error is not None:
                        raise RuntimeError(str(self.error))
                    raise RuntimeError("Timed out waiting for Orbbec frame")
                self.cond.wait(remaining)
            return {
                "color_bgr": self.latest["color_bgr"].copy(),
                "depth_mm": self.latest["depth_mm"].copy(),
                "intrinsics": dict(self.latest["intrinsics"]),
            }


def _save_capture(request_id: str, config: dict, color_bgr, depth_mm, intrinsics: dict) -> dict:
    capture_dir = config["capture_dir"]
    os.makedirs(capture_dir, exist_ok=True)
    image_path = os.path.join(capture_dir, "rgb.jpg")
    depth_path = os.path.join(capture_dir, "depth.npy")
    if not cv2.imwrite(image_path, color_bgr):
        raise RuntimeError(f"failed to write captured image: {image_path}")
    np.save(depth_path, depth_mm)
    with open(os.path.join(capture_dir, "intrinsics.json"), "w", encoding="utf-8") as fh:
        json.dump(intrinsics, fh)
    valid = float(np.count_nonzero(depth_mm)) / float(depth_mm.size)
    return {
        "request_id": request_id,
        "image_path": image_path,
        "depth_path": depth_path,
        "intrinsics": intrinsics,
        "width": int(color_bgr.shape[1]),
        "height": int(color_bgr.shape[0]),
        "depth_valid_ratio": valid,
        "dry": False,
    }


def capture_cached(request_id: str, config: dict, reader: OrbbecFrameReader) -> dict:
    snapshot = reader.snapshot(timeout_s=float(config.get("snapshot_timeout_s", 10.0)))
    return _save_capture(
        request_id,
        config,
        snapshot["color_bgr"],
        snapshot["depth_mm"],
        snapshot["intrinsics"],
    )


def capture_one(request_id: str, config: dict) -> dict:
    """Capture one aligned RGB-D frame (real) or reuse fake files (dry)."""
    if config.get("dry_camera"):
        return {
            "request_id": request_id,
            "image_path": config["fake_image"],
            "depth_path": config["fake_depth"],
            "intrinsics": None,
            "width": 0,
            "height": 0,
            "depth_valid_ratio": 1.0,
            "dry": True,
        }
    timeout_ms = int(config.get("timeout_ms", 5000))
    attempts = int(config.get("capture_attempts", 3))
    warmup_frames = int(config.get("warmup_frames", 15))
    cam = _orbbec_camera(warmup_frames=warmup_frames)
    try:
        with _CAM_READ_LOCK:
            frame, depth_mm = _read_valid_frame(cam, timeout_ms=timeout_ms, attempts=attempts)
    except RuntimeError as exc:
        if not config.get("recover_camera", True):
            raise
        print(f"[valve-task][camera] recover Orbbec after error={exc}", flush=True)
        close_cached_orbbec_camera(stop_pipeline=True)
        if hasattr(Gemini335Camera, "reboot_first_device"):
            Gemini335Camera.reboot_first_device(wait_s=float(config.get("reboot_wait_s", 8.0)))
        if config.get("recover_with_subprocess", True):
            return _capture_with_helper_process(request_id, config)
        cam = _orbbec_camera(warmup_frames=warmup_frames)
        with _CAM_READ_LOCK:
            frame, depth_mm = _read_valid_frame(cam, timeout_ms=timeout_ms, attempts=attempts)
    return _save_capture(request_id, config, frame.color_bgr, depth_mm, _intrinsics_dict(frame.intrinsics))


def _capture_with_helper_process(request_id: str, config: dict) -> dict:
    helper_config = dict(config)
    helper_config["recover_camera"] = False
    payload = json.dumps({"request_id": request_id, "config": helper_config})
    camera_python = config.get("camera_python") or os.environ.get("VALVE_TASK_CAMERA_PYTHON") or sys.executable
    env = os.environ.copy()
    skill_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    existing_pythonpath = env.get("PYTHONPATH", "")
    if skill_root not in existing_pythonpath.split(os.pathsep):
        env["PYTHONPATH"] = (
            skill_root if not existing_pythonpath
            else skill_root + os.pathsep + existing_pythonpath
        )
    out = subprocess.check_output(
        [camera_python, "-m", "valve_task_nodes.camera_node", "__capture_once"],
        input=payload.encode(),
        stderr=subprocess.STDOUT,
        timeout=float(config.get("helper_timeout_s", 45.0)),
        env=env,
        cwd=skill_root,
    ).decode(errors="replace")
    for line in reversed(out.splitlines()):
        if line.startswith(_HELPER_MARKER):
            return json.loads(line[len(_HELPER_MARKER):])
    raise RuntimeError(f"camera helper returned no result: {out[-1000:]}")


def _preview_frame(config: dict):
    """预览取帧：与采集共用读锁；任何失败返回 None（跳过该拍）。"""
    try:
        cam = _orbbec_camera(warmup_frames=int(config.get("warmup_frames", 15)))
        with _CAM_READ_LOCK:
            frame = cam.read(timeout_ms=2000)
        return np.asarray(frame.color_bgr).copy()
    except Exception:  # noqa: BLE001 - preview is best-effort
        return None


def main_loop(node) -> None:
    import pyarrow as pa  # 下沉：本机无 dora/pyarrow，单测只测 capture_one

    dry = _env_flag("VALVE_TASK_DRY_CAMERA")
    config = {
        "dry_camera": dry,
        "fake_image": os.environ.get("VALVE_TASK_FAKE_IMAGE", ""),
        "fake_depth": os.environ.get("VALVE_TASK_FAKE_DEPTH", ""),
        "capture_dir": os.environ.get("VALVE_TASK_CAPTURE_DIR", "/tmp/valve_task"),
        "warmup_frames": int(os.environ.get("VALVE_TASK_ORBBEC_WARMUP_FRAMES", "15")),
        "timeout_ms": int(os.environ.get("VALVE_TASK_ORBBEC_TIMEOUT_MS", "5000")),
        "capture_attempts": int(os.environ.get("VALVE_TASK_ORBBEC_CAPTURE_ATTEMPTS", "3")),
        "snapshot_timeout_s": float(os.environ.get("VALVE_TASK_ORBBEC_SNAPSHOT_TIMEOUT_S", "10.0")),
        "recover_camera": not _env_flag("VALVE_TASK_DISABLE_CAMERA_RECOVERY"),
        "recover_with_subprocess": not _env_flag("VALVE_TASK_DISABLE_CAMERA_HELPER"),
        "reboot_wait_s": float(os.environ.get("VALVE_TASK_ORBBEC_REBOOT_WAIT_S", "8.0")),
        "helper_timeout_s": float(os.environ.get("VALVE_TASK_ORBBEC_HELPER_TIMEOUT_S", "45.0")),
        "camera_python": os.environ.get("VALVE_TASK_CAMERA_PYTHON", sys.executable),
    }
    # 实时预览（viewer-gated）：浏览器打开 :8082/cam.mjpg 时按需取帧，
    # 与采集共用读锁，无观众零开销
    preview_server = PreviewServer(
        frame_provider=lambda: _preview_frame(config),
        port=int(os.environ.get("VALVE_TASK_PREVIEW_PORT", "8082")),
        interval=float(os.environ.get("VALVE_TASK_PREVIEW_INTERVAL_S", "0.2")))
    preview_server.start()
    print(f"[valve-task][camera] preview ready on :{preview_server.port}/cam.mjpg",
          flush=True)
    # Keep the SDK pipeline cached, but read on demand. On 20T the background
    # reader could keep reporting flat frames while an on-demand read from the
    # same SDK profile succeeded.
    reader = None
    for event in node:
        if event["type"] == "STOP":
            _stop_camera(reader)
            break
        if event["type"] != "INPUT" or event["id"] != "trigger":
            continue
        payload = json.loads(event["value"].to_pylist()[0])
        request_id = payload.get("request_id", "")
        try:
            result = capture_one(request_id, config) if reader is None else capture_cached(request_id, config, reader)
        except Exception as exc:  # noqa: BLE001 - dora node must stay alive
            print(f"[valve-task][camera] capture failed error={exc}", flush=True)
            result = {"request_id": request_id, "error": str(exc)}
        node.send_output("capture_result", pa.array([json.dumps(result)]))


def main() -> None:
    if len(sys.argv) > 1 and sys.argv[1] == "__capture_once":
        payload = json.load(sys.stdin)
        result = capture_one(payload["request_id"], payload["config"])
        print(_HELPER_MARKER + json.dumps(result), flush=True)
        return

    from dora import Node  # 下沉：本机无 dora

    main_loop(Node("camera"))


if __name__ == "__main__":
    main()
