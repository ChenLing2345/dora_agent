from __future__ import annotations

import os
from pathlib import Path

from dora import Node

from valve_nodes.common import decode_json, encode_json, error_payload, ok_payload


def _bbox(obj: dict):
    bbox = obj.get("bbox")
    if not bbox or len(bbox) != 4:
        return None
    x1, y1, x2, y2 = [int(round(float(v))) for v in bbox]
    return min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)


def annotated_path(image_path: str) -> str:
    out_dir = Path(os.environ.get("VALVE_ANNOTATED_DIR", str(Path.home() / "Pictures" / "annotated")))
    out_dir.mkdir(parents=True, exist_ok=True)
    return str(out_dir / f"{Path(image_path).stem}_annotated.jpg")


def annotate(image_path: str, detection: dict) -> str:
    import cv2

    image = cv2.imread(image_path)
    if image is None:
        raise RuntimeError(f"unable to read image for annotation: {image_path}")

    valves = []
    handles = []
    for obj in detection.get("valves", []):
        bbox = _bbox(obj)
        if bbox is None:
            continue
        x1, y1, x2, y2 = bbox
        is_handle = obj.get("type") == "handle"
        color = (0, 220, 255) if is_handle else (0, 0, 255)
        label = f"handle: {obj.get('handle_orientation', '')}" if is_handle else f"valve: {obj.get('state', '')}"
        cv2.rectangle(image, (x1, y1), (x2, y2), color, 4)
        cv2.putText(image, label, (x1, max(24, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        if obj.get("centroid_px"):
            cx, cy = [int(round(float(v))) for v in obj["centroid_px"][:2]]
            cv2.circle(image, (cx, cy), 8, color, -1)
        if is_handle:
            handles.append(obj)
        else:
            valves.append(obj)

    out_path = annotated_path(image_path)
    if not cv2.imwrite(out_path, image):
        raise RuntimeError(f"failed to write annotated image: {out_path}")
    return out_path


def main() -> None:
    node = Node()
    last_images: dict[str, str] = {}
    for event in node:
        if event.get("type") == "STOP":
            break
        if event.get("type") != "INPUT":
            continue
        msg = decode_json(event["value"])
        request_id = str(msg.get("request_id", ""))
        if event.get("id") == "image":
            if msg.get("image"):
                last_images[request_id] = msg["image"]
            continue
        if event.get("id") != "detections":
            continue
        try:
            if not msg.get("success", True):
                raise RuntimeError(msg.get("error", "detection failed"))
            image = msg.get("image") or last_images.get(request_id)
            if not image:
                raise RuntimeError("missing image path for annotation")
            out_path = annotate(str(image), dict(msg.get("detections") or {}))
            payload = ok_payload(request_id, image=str(image), annotated_image=out_path)
        except Exception as exc:  # noqa: BLE001
            payload = error_payload(request_id, str(exc), image=msg.get("image") or last_images.get(request_id))
        node.send_output("annotated_image", encode_json(payload))


if __name__ == "__main__":
    main()
