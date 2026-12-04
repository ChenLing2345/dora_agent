from __future__ import annotations

import os
import sys
from pathlib import Path

_CAMERA_PYTHON = os.environ.get("VALVE_CAMERA_PYTHON") or os.environ.get("VALVE_TASK_CAMERA_PYTHON")
if (
    _CAMERA_PYTHON
    and not os.environ.get("_VALVE_CAMERA_REEXEC")
    and os.path.abspath(sys.prefix) != os.path.abspath(os.path.dirname(os.path.dirname(_CAMERA_PYTHON)))
):
    os.environ["_VALVE_CAMERA_REEXEC"] = "1"
    os.execv(_CAMERA_PYTHON, [_CAMERA_PYTHON, *sys.argv])

from valve_nodes.common import (
    decode_json,
    encode_json,
    error_payload,
    now_iso,
    ok_payload,
    opencv_camera_arg,
    resolve_camera_device,
)

try:
    _cam_path = os.environ.get("PYTHONPATH_OCTOS_CAMERA")
    if _cam_path and _cam_path not in sys.path:
        sys.path.insert(0, _cam_path)
    from octos_camera.orbbec_gemini335 import Gemini335Camera
except ImportError:  # pragma: no cover - local dev machine
    Gemini335Camera = None  # type: ignore[assignment]


_ORBBEC_CAMERA = None


def close_cached_orbbec_camera(stop_pipeline: bool = False) -> None:
    """Forget the cached SDK camera; only stop the pipeline when explicitly requested."""
    global _ORBBEC_CAMERA
    cam = _ORBBEC_CAMERA
    _ORBBEC_CAMERA = None
    if stop_pipeline and cam is not None:
        cam.close()


def _orbbec_camera(warmup_frames: int):
    global _ORBBEC_CAMERA
    if Gemini335Camera is None:
        raise RuntimeError("Gemini335Camera not available on this machine")
    if _ORBBEC_CAMERA is None:
        _ORBBEC_CAMERA = Gemini335Camera(warmup_frames=warmup_frames)
    return _ORBBEC_CAMERA


def _frame_quality_error(color_bgr, depth_mm) -> str | None:
    import numpy as np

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
        return f"flat color frame channel_std_max={max_channel_std:.3f}"
    if depth.size == 0:
        return "empty depth frame"
    return None


def _read_valid_frame(cam, timeout_ms: int, attempts: int):
    import numpy as np

    last_error = None
    for _ in range(max(1, attempts)):
        frame = cam.read(timeout_ms=timeout_ms)
        depth = np.asarray(frame.depth_m, dtype=np.float32)
        depth_mm = np.rint(depth * 1000.0).astype(np.uint16)
        last_error = _frame_quality_error(frame.color_bgr, depth_mm)
        if last_error is None:
            return frame, depth_mm
    raise RuntimeError(f"bad Orbbec frame: {last_error}")


def capture_image(params: dict) -> str:
    import cv2

    camera = resolve_camera_device(params)
    cap = cv2.VideoCapture(opencv_camera_arg(camera))
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc("M", "J", "P", "G"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    if not cap.isOpened():
        raise RuntimeError(f"unable to open camera {camera}")
    ok, frame = cap.read()
    cap.release()
    if not ok:
        raise RuntimeError(f"failed to read frame from {camera}")

    out_dir = Path(os.environ.get("VALVE_CAPTURE_DIR", str(Path.home() / "Pictures" / "captured")))
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"valve_{now_iso().replace(':', '').replace('.', '_')}.jpg"
    if not cv2.imwrite(str(path), frame):
        raise RuntimeError(f"failed to write captured image: {path}")
    return str(path)


def capture_orbbec_image(params: dict) -> dict:
    if Gemini335Camera is None:
        raise RuntimeError("Gemini335Camera not available on this machine")

    import cv2
    import numpy as np

    out_dir = Path(os.environ.get("VALVE_CAPTURE_DIR", str(Path.home() / "Pictures" / "captured")))
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = f"orbbec_{now_iso().replace(':', '').replace('.', '_')}"
    image_path = out_dir / f"{stem}.jpg"
    depth_path = out_dir / f"{stem}_depth.npy"

    timeout_ms = int(params.get("timeout_ms", 5000))
    attempts = int(params.get("capture_attempts", 3))
    cam = _orbbec_camera(warmup_frames=int(params.get("warmup_frames", 15)))
    frame, depth_mm = _read_valid_frame(cam, timeout_ms=timeout_ms, attempts=attempts)
    if not cv2.imwrite(str(image_path), frame.color_bgr):
        raise RuntimeError(f"failed to write captured image: {image_path}")
    np.save(depth_path, depth_mm)
    valid = float(np.count_nonzero(depth_mm)) / float(depth_mm.size) if depth_mm.size else 0.0
    intr = frame.intrinsics
    return {
        "image": str(image_path),
        "depth_path": str(depth_path),
        "source": "camera",
        "camera": "orbbec-gemini335",
        "camera_backend": "orbbec",
        "width": int(frame.color_bgr.shape[1]),
        "height": int(frame.color_bgr.shape[0]),
        "depth_valid_ratio": valid,
        "intrinsics": {
            "fx": float(intr.fx),
            "fy": float(intr.fy),
            "cx": float(intr.cx),
            "cy": float(intr.cy),
            "width": int(intr.width),
            "height": int(intr.height),
        },
    }


def main() -> None:
    from dora import Node

    node = Node()
    for event in node:
        if event.get("type") == "STOP":
            break
        if event.get("type") != "INPUT" or event.get("id") != "trigger":
            continue
        trigger = decode_json(event["value"])
        request_id = str(trigger.get("request_id", ""))
        try:
            if trigger.get("image"):
                payload = ok_payload(
                    request_id,
                    image=str(trigger["image"]),
                    source="file",
                    camera_backend="file",
                )
            elif trigger.get("camera_backend") == "orbbec":
                payload = ok_payload(request_id, **capture_orbbec_image(trigger))
            else:
                image = capture_image(trigger)
                payload = ok_payload(
                    request_id,
                    image=str(image),
                    source="camera",
                    camera=trigger.get("camera") or resolve_camera_device(trigger),
                    camera_backend="opencv",
                )
            image = payload["image"]
            if not Path(image).exists():
                raise FileNotFoundError(image)
            node.send_output("image", encode_json(payload))
            node.send_output("image_meta", encode_json(dict(payload)))
        except Exception as exc:  # noqa: BLE001
            node.send_output("image", encode_json(error_payload(request_id, str(exc))))


if __name__ == "__main__":
    main()
