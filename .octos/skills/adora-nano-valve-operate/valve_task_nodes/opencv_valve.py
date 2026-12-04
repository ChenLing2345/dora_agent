"""Detect the known orange contest valve handle without a VLM request.

The result uses the same small detection contract as /detect.  An absent or
ambiguous handle is an error; absence is never interpreted as an open valve.
"""
from __future__ import annotations

import math


class OpenCvValveError(ValueError):
    pass


def detect_valve(image_path: str) -> dict:
    import cv2
    import numpy as np

    image = cv2.imread(image_path, cv2.IMREAD_COLOR)
    if image is None:
        raise OpenCvValveError(f"cannot read RGB image: {image_path}")
    height, width = image.shape[:2]
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    # The competition handle is saturated red-orange.  The yellow board has
    # low saturation / a higher hue and is excluded by this narrow interval.
    mask = cv2.inRange(hsv, (0, 85, 80), (16, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    count, labels, stats, centers = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for index in range(1, count):
        x, y, w, h, area = (int(v) for v in stats[index])
        if area < 600 or max(w, h) < 55 or min(w, h) < 8:
            continue
        pixels_y, pixels_x = np.where(labels[y:y+h, x:x+w] == index)
        if len(pixels_x) < 600:
            continue
        points = np.column_stack((pixels_x, pixels_y)).astype(np.float64)
        _, values, vectors = np.linalg.svd(points - points.mean(axis=0),
                                            full_matrices=False)
        major = vectors[0]
        angle = math.degrees(math.atan2(abs(float(major[1])),
                                        abs(float(major[0]))))
        if values[0] / max(values[1], 1e-9) < 1.8:
            continue
        candidates.append((area, index, x, y, w, h, angle))
    if not candidates:
        raise OpenCvValveError("orange handle not found")
    candidates.sort(reverse=True)
    if len(candidates) > 1 and candidates[1][0] >= 0.45 * candidates[0][0]:
        raise OpenCvValveError("multiple orange objects; valve handle ambiguous")
    area, component, x, y, w, h, angle = candidates[0]
    if x < 8 or y < 8 or x + w > width - 8 or y + h > height - 8:
        raise OpenCvValveError("handle touches image edge")
    if angle <= 20:
        state, orientation = "closed", "right"
    elif angle >= 65:
        state, orientation = "open", "down"
    else:
        state, orientation = "half_open", "down"
    center = [int(round(float(centers[component][0]))),
              int(round(float(centers[component][1])))]
    bbox = [x, y, x + w, y + h]
    valve_bbox = [max(0, x - max(140, int(1.5 * w))),
                  max(0, y - max(180, int(4 * h))),
                  min(width - 1, x + w + 20),
                  min(height - 1, y + h + 20)]
    return {"valves": [
        {"type": "valve", "bbox": valve_bbox, "state": state,
         "handle_orientation": orientation, "confidence": 1.0},
        {"type": "handle", "bbox": bbox, "centroid_px": center,
         "operation_px": center, "handle_orientation": orientation,
         "handle_px_length": max(w, h), "confidence": 1.0},
    ], "opencv": {"orange_area_px": area, "axis_angle_deg": round(angle, 2)}}
