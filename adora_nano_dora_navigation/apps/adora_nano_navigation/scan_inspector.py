#!/usr/bin/env python3
from __future__ import annotations

import json
import math
from typing import Any

from dora import Node


REQUIRED_KEYS = {
    "header",
    "angle_min",
    "angle_max",
    "angle_increment",
    "scan_time",
    "time_increment",
    "range_min",
    "range_max",
    "ranges",
    "intensities",
    "point_count",
    "raw_point_count",
    "rotation_speed_hz",
}


def decode_payload(value: Any) -> dict:
    values = value.to_pylist()
    if len(values) == 1 and isinstance(values[0], str):
        text = values[0]
    elif values and all(isinstance(item, int) for item in values):
        text = bytes(values).decode("utf-8")
    elif len(values) == 1 and isinstance(values[0], (bytes, bytearray)):
        text = bytes(values[0]).decode("utf-8")
    else:
        raise ValueError(f"unsupported Dora payload representation: {type(value)!r}")
    return json.loads(text)


def validate_scan(scan: dict) -> tuple[int, int]:
    if set(scan) != REQUIRED_KEYS:
        raise ValueError(f"LaserScan key mismatch: {sorted(scan)}")
    ranges = scan["ranges"]
    intensities = scan["intensities"]
    if len(ranges) != scan["point_count"] or len(intensities) != len(ranges):
        raise ValueError("LaserScan array lengths do not match point_count")
    metadata = (
        scan["angle_min"], scan["angle_max"], scan["angle_increment"],
        scan["scan_time"], scan["time_increment"], scan["range_min"],
        scan["range_max"], scan["rotation_speed_hz"],
    )
    if not all(math.isfinite(float(value)) for value in metadata):
        raise ValueError("LaserScan contains non-finite metadata")
    valid = sum(scan["range_min"] <= value <= scan["range_max"] for value in ranges)
    return len(ranges), valid


def main() -> None:
    node = Node()
    count = 0
    for event in node:
        if event["type"] == "STOP":
            print(f"T-mini inspector final: scans={count}", flush=True)
            return
        if event["type"] != "INPUT" or event["id"] != "LaserScan":
            continue
        scan = decode_payload(event["value"])
        beams, valid = validate_scan(scan)
        count += 1
        if count == 1 or count % 10 == 0:
            print(
                f"T-mini inspector: scans={count} beams={beams} valid={valid} "
                f"raw={scan['raw_point_count']} hz={scan['rotation_speed_hz']:.2f}",
                flush=True,
            )


if __name__ == "__main__":
    main()
