"""VLM 检测结果标注图生成（供闭环 orchestration 使用）。

与 valve_nodes/annotator.py 绘制逻辑一致（阀红框 + state、手柄黄框 +
朝向 + 重心黄点），但无 dora 依赖——annotator.py 顶层 `from dora import
Node`，闭环节点复用会引入运行时依赖。
"""
from __future__ import annotations


def _bbox(obj: dict):
    bbox = obj.get("bbox")
    if not bbox or len(bbox) != 4:
        return None
    x1, y1, x2, y2 = [int(round(float(v))) for v in bbox]
    return min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)


def annotate(image_path: str, detection: dict, out_path: str) -> str:
    """在 image_path 上画检测框并写入 out_path，返回 out_path。

    detection 为 /detect 返回结构：{"valves": [{"type": "valve"|"handle",
    "bbox", "state", "handle_orientation", "centroid_px"}, ...]}。
    """
    import cv2

    image = cv2.imread(image_path)
    if image is None:
        raise RuntimeError(f"unable to read image for annotation: {image_path}")

    for obj in detection.get("valves", []):
        bbox = _bbox(obj)
        if bbox is None:
            continue
        x1, y1, x2, y2 = bbox
        is_handle = obj.get("type") == "handle"
        color = (0, 220, 255) if is_handle else (0, 0, 255)
        label = (f"handle: {obj.get('handle_orientation', '')}" if is_handle
                 else f"valve: {obj.get('state', '')}")
        cv2.rectangle(image, (x1, y1), (x2, y2), color, 4)
        cv2.putText(image, label, (x1, max(24, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        if obj.get("centroid_px"):
            cx, cy = [int(round(float(v))) for v in obj["centroid_px"][:2]]
            cv2.circle(image, (cx, cy), 8, color, -1)
        if is_handle and obj.get("press_px"):
            px, py = [int(round(float(v))) for v in obj["press_px"][:2]]
            cv2.drawMarker(image, (px, py), (255, 0, 255),
                           markerType=cv2.MARKER_CROSS,
                           markerSize=26, thickness=3)
            cv2.circle(image, (px, py), 10, (255, 0, 255), 2)

    if not cv2.imwrite(out_path, image):
        raise RuntimeError(f"failed to write annotated image: {out_path}")
    return out_path
