"""Independent image check for the contest's orange, right-facing valve handle.

This only identifies the known *closed* pose. Failure to find the orange bar is
not evidence that the valve is open; the VLM must confirm that separately.
"""
from __future__ import annotations


def closed_right_handle(image_path: str, valve_bbox: list | tuple) -> dict | None:
    import cv2

    image = cv2.imread(image_path)
    if image is None or not isinstance(valve_bbox, (list, tuple)) or len(valve_bbox) < 4:
        return None
    height, width = image.shape[:2]
    x1, y1, x2, y2 = (int(round(float(v))) for v in valve_bbox[:4])
    if x2 <= x1 or y2 <= y1:
        return None
    left, top = max(0, x1 - 12), max(0, y1 - 12)
    right, bottom = min(width, x2 + 12), min(height, y2 + 12)
    if right <= left or bottom <= top:
        return None
    hsv = cv2.cvtColor(image[top:bottom, left:right], cv2.COLOR_BGR2HSV)
    # The saturated red/orange core excludes the yellow table in this scene.
    mask = cv2.inRange(hsv, (0, 85, 80), (16, 255, 255))
    count, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
    candidates = []
    valve_center_x = (x1 + x2) / 2.0
    minimum_y = y1 + 0.35 * (y2 - y1)
    for index in range(1, count):
        x, y, w, h, area = (int(v) for v in stats[index])
        cx = left + float(centroids[index][0])
        cy = top + float(centroids[index][1])
        if (area < 300 or w < 60 or h < 8 or w / max(h, 1) < 2.5 or
                cx < valve_center_x + 10 or cy < minimum_y):
            continue
        candidates.append({
            "centroid_px": [int(round(cx)), int(round(cy))],
            "bbox": [left + x, top + y, left + x + w, top + y + h],
            "color_area_px": area,
            "aspect_ratio": round(w / h, 3),
        })
    return max(candidates, key=lambda item: item["color_area_px"], default=None)
