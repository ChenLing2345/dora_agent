"""Choose a safe press pixel on the visible valve handle."""
from __future__ import annotations

TAIL_FRACTION = 0.70
ORANGE_TAIL_FRACTION = 0.68
MIN_ORANGE_PIXELS = 30


def _clamp(value: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, value))


def _bbox(obj: dict, width: int, height: int):
    raw = obj.get("bbox")
    if not raw or len(raw) != 4:
        return 0, 0, width - 1, height - 1
    x1, y1, x2, y2 = [int(round(float(v))) for v in raw]
    x1, x2 = sorted((_clamp(x1, 0, width - 1), _clamp(x2, 0, width - 1)))
    y1, y2 = sorted((_clamp(y1, 0, height - 1), _clamp(y2, 0, height - 1)))
    return x1, y1, x2, y2


def _orientation(obj: dict) -> str:
    return str(obj.get("handle_orientation") or "").strip().lower()


def _point_between(a, b, fraction: float) -> list[int]:
    return [
        int(round(float(a[0]) + (float(b[0]) - float(a[0])) * fraction)),
        int(round(float(a[1]) + (float(b[1]) - float(a[1])) * fraction)),
    ]


def _tail_order_from_endpoints(obj: dict):
    endpoints = obj.get("endpoints")
    if not endpoints or len(endpoints) != 2:
        return None
    a, b = endpoints
    orientation = _orientation(obj)
    if orientation == "right":
        return (a, b) if float(a[0]) <= float(b[0]) else (b, a)
    if orientation == "left":
        return (a, b) if float(a[0]) >= float(b[0]) else (b, a)
    if orientation == "down":
        return (a, b) if float(a[1]) <= float(b[1]) else (b, a)
    if orientation == "up":
        return (a, b) if float(a[1]) >= float(b[1]) else (b, a)
    return a, b


def _press_from_orange_mask(image_bgr, obj: dict):
    import cv2
    import numpy as np

    height, width = image_bgr.shape[:2]
    x1, y1, x2, y2 = _bbox(obj, width, height)
    roi = image_bgr[y1:y2 + 1, x1:x2 + 1]
    if roi.size == 0:
        return None

    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    lower = np.array([3, 70, 60], dtype=np.uint8)
    upper = np.array([30, 255, 255], dtype=np.uint8)
    mask = cv2.inRange(hsv, lower, upper)
    ys, xs = np.where(mask > 0)
    if len(xs) < MIN_ORANGE_PIXELS:
        return None

    orientation = _orientation(obj)
    if orientation in ("left", "right"):
        lo, hi = int(xs.min()), int(xs.max())
        fraction = ORANGE_TAIL_FRACTION if orientation == "right" else 1.0 - ORANGE_TAIL_FRACTION
        px = x1 + int(round(lo + (hi - lo) * fraction))
        nearby = abs(xs - (px - x1)) <= 3
        py = y1 + int(round(float(np.median(ys[nearby] if nearby.any() else ys))))
    else:
        lo, hi = int(ys.min()), int(ys.max())
        fraction = ORANGE_TAIL_FRACTION if orientation == "down" else 1.0 - ORANGE_TAIL_FRACTION
        py = y1 + int(round(lo + (hi - lo) * fraction))
        nearby = abs(ys - (py - y1)) <= 3
        px = x1 + int(round(float(np.median(xs[nearby] if nearby.any() else xs))))

    return {
        "press_px": [_clamp(px, 0, width - 1), _clamp(py, 0, height - 1)],
        "source": "orange_mask",
        "orange_pixels": int(len(xs)),
    }


def _press_from_endpoints(obj: dict):
    ordered = _tail_order_from_endpoints(obj)
    if ordered is None:
        centroid = obj.get("centroid_px")
        if centroid and len(centroid) >= 2:
            return {
                "press_px": [int(round(float(centroid[0]))), int(round(float(centroid[1])))],
                "source": "centroid",
            }
        return None
    root, tail = ordered
    return {"press_px": _point_between(root, tail, TAIL_FRACTION), "source": "endpoints"}


def select_press_pixel(image_bgr, handle_detection: dict) -> dict:
    """Return a press pixel biased toward the handle's mid-to-tail region.

    The orange plastic handle is preferred over the VLM's full handle bbox
    because the bbox often includes the metal linkage near the valve body.
    """
    orange = _press_from_orange_mask(image_bgr, handle_detection)
    if orange is not None:
        return orange
    fallback = _press_from_endpoints(handle_detection)
    if fallback is not None:
        return fallback
    raise ValueError("cannot choose press pixel: no orange region, endpoints, or centroid")


def select_press_pixel_from_image(image_path: str, handle_detection: dict) -> dict:
    import cv2

    image = cv2.imread(image_path)
    if image is None:
        raise RuntimeError(f"unable to read image for press point: {image_path}")
    return select_press_pixel(image, handle_detection)
