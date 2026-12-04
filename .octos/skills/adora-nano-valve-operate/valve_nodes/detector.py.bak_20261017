from __future__ import annotations

import json
import os

import requests
import yaml
from dora import Node

from valve_nodes.common import (decode_json, encode_json, error_payload,
                                find_robot_config, ok_payload)


def vlm_server() -> str:
    """VLM 服务地址：env VALVE_SERVER > valve_config.yaml vlm_server > 默认。"""
    env = os.environ.get("VALVE_SERVER")
    if env:
        return env
    path = find_robot_config()
    if path:
        try:
            with open(path, encoding="utf-8") as fh:
                configured = (yaml.safe_load(fh) or {}).get("vlm_server")
            if configured:
                return str(configured)
        except (OSError, ValueError, TypeError):
            pass
    return "http://192.168.1.153:8789"


def detect_image(image_path: str) -> dict:
    server = vlm_server()
    with open(image_path, "rb") as f:
        response = requests.post(
            f"{server}/detect",
            files={"file": ("shot.jpg", f, "image/jpeg")},
            timeout=float(os.environ.get("VALVE_DETECT_TIMEOUT_S", "300")),
        )
    response.raise_for_status()
    return response.json()


def main() -> None:
    node = Node()
    for event in node:
        if event.get("type") == "STOP":
            break
        if event.get("type") != "INPUT" or event.get("id") != "image":
            continue
        image_msg = decode_json(event["value"])
        request_id = str(image_msg.get("request_id", ""))
        if not image_msg.get("success", True):
            node.send_output("detections", encode_json(error_payload(
                request_id,
                image_msg.get("error", "image source failed"),
                image=image_msg.get("image"),
            )))
            continue
        try:
            detection = detect_image(str(image_msg["image"]))
            payload = ok_payload(
                request_id,
                image=image_msg["image"],
                detections=detection,
                summary=json.dumps(detection, ensure_ascii=False)[:500],
            )
        except Exception as exc:  # noqa: BLE001
            payload = error_payload(request_id, str(exc), image=image_msg.get("image"))
        node.send_output("detections", encode_json(payload))


if __name__ == "__main__":
    main()

