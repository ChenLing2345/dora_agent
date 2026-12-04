from __future__ import annotations

import json
import os
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import pyarrow as pa


SKILL_DIR = Path(__file__).resolve().parents[1]
DEFAULT_CAMERA = "/dev/video8"  # 20T 上 video0-7 被 Gemini335 占用（2026-09-04 实测）


def find_robot_config() -> Path | None:
    """统一配置 valve_config.yaml 查找：env > ~/（20T 家目录）> 仓库根 > skill 目录。"""
    candidates = [
        os.environ.get("VALVE_ROBOT_CONFIG"),
        str(Path.home() / "valve_config.yaml"),
        str(SKILL_DIR.parent / "valve_config.yaml"),
        str(SKILL_DIR / "valve_config.yaml"),
    ]
    for cand in candidates:
        if cand and os.path.isfile(cand):
            return Path(cand)
    return None


DEFAULT_CONFIG_FILE = find_robot_config()


def now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def new_request_id() -> str:
    return str(uuid.uuid4())


def encode_json(payload: dict[str, Any]) -> pa.Array:
    return pa.array([json.dumps(payload, ensure_ascii=False)])


def decode_json(value: Any) -> dict[str, Any]:
    decoded = value.to_pylist() if hasattr(value, "to_pylist") else list(value)
    if not decoded:
        return {}
    first = decoded[0]
    if isinstance(first, bytes):
        first = first.decode("utf-8")
    if isinstance(first, str):
        return json.loads(first)
    return dict(first)


def load_config(path: str | None = None) -> dict[str, Any]:
    import yaml

    config_path = Path(path or os.environ.get(
        "VALVE_CONFIG", str(DEFAULT_CONFIG_FILE or SKILL_DIR / "valve_config.yaml")))
    if not config_path.exists():
        return {}
    try:
        return yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    except yaml.YAMLError:
        return {}


def resolve_camera_device(params: dict[str, Any] | None = None,
                          config: dict[str, Any] | None = None) -> str:
    params = params or {}
    config = config if config is not None else load_config()
    return (
        params.get("camera")
        or os.environ.get("VALVE_CAMERA")
        or (config.get("camera") or {}).get("rgb_channel")
        or DEFAULT_CAMERA
    )


def opencv_camera_arg(camera: str | int) -> str | int:
    if isinstance(camera, int):
        return camera
    text = str(camera)
    if text.isdigit():
        return int(text)
    if text.startswith("/dev/video") and text[len("/dev/video"):].isdigit():
        return int(text[len("/dev/video"):])
    return text


def ok_payload(request_id: str, **fields: Any) -> dict[str, Any]:
    return {"request_id": request_id, "success": True, "ts": now_iso(), **fields}


def error_payload(request_id: str, error: str, **fields: Any) -> dict[str, Any]:
    return {"request_id": request_id, "success": False, "error": error, "ts": now_iso(), **fields}

