#!/usr/bin/env python3
"""Archive each navigation flow and produce a read-only review of its goals."""

from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import time


APP_DIR = Path(__file__).resolve().parent
ROOT = APP_DIR.parent.parent
RUN_ROOT = APP_DIR / "out" / "navigation_runs"
MAP_PREFIX = ROOT / "mapping" / "maps" / "ms200_keyboard_map"
ARTIFACTS = {
    "map.pgm": MAP_PREFIX.with_suffix(".pgm"),
    "map.yaml": MAP_PREFIX.with_suffix(".yaml"),
    "map.metadata.json": MAP_PREFIX.with_suffix(".metadata.json"),
    "map.posegraph.dora": MAP_PREFIX.with_suffix(".posegraph.dora"),
    "waypoints.yaml": APP_DIR / "waypoints.yaml",
    "navigation.yml": APP_DIR / "adora_nano_persistent_navigation.yml",
}
TOPICS = {
    "NavigationStatus", "CorrectedPose", "LocalPlannerStatus", "SlamStatus",
    "LaserScan", "Odometry", "GoalPose", "CancelCommand",
}
TERMINAL = {"REACHED", "BLOCKED", "TIMEOUT", "LOCALIZATION_LOST", "CANCELLED"}


def decode_dora_json(value: object) -> object:
    """Decode both Arrow UTF-8 arrays and C-node uint8 payload arrays."""
    items = value.to_pylist()
    if len(items) == 1 and isinstance(items[0], (str, bytes, bytearray)):
        payload = items[0]
    elif items and all(isinstance(item, int) and 0 <= item <= 255 for item in items):
        payload = bytes(items)
    else:
        raise ValueError("unsupported Dora JSON payload shape")
    return json.loads(payload)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


class RunRecorder:
    def __init__(self, run_root: Path = RUN_ROOT) -> None:
        session_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.directory = run_root / f"{session_id}_{os.getpid()}"
        snapshots = self.directory / "snapshots"
        snapshots.mkdir(parents=True)
        manifest = {
            "schema_version": 1,
            "session_id": self.directory.name,
            "created_unix_ms": time.time_ns() // 1_000_000,
            "artifacts": {},
        }
        for name, source in ARTIFACTS.items():
            if not source.is_file():
                manifest["artifacts"][name] = {"missing": True, "source": str(source)}
                continue
            destination = snapshots / name
            shutil.copy2(source, destination)
            manifest["artifacts"][name] = {
                "source": str(source),
                "snapshot": str(destination.relative_to(self.directory)),
                "sha256": sha256(destination),
                "bytes": destination.stat().st_size,
            }
        (self.directory / "manifest.json").write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        self.stream = (self.directory / "events.jsonl").open("w", encoding="utf-8")
        self.last_flush = time.monotonic()

    def record(self, topic: str, payload: object) -> None:
        if topic not in TOPICS:
            return
        event = {
            "received_unix_ms": time.time_ns() // 1_000_000,
            "topic": topic,
            "data": payload,
        }
        self.stream.write(json.dumps(event, ensure_ascii=False, separators=(",", ":")) + "\n")
        now = time.monotonic()
        if now - self.last_flush >= 1.0:
            self.stream.flush()
            self.last_flush = now

    def close(self) -> None:
        if self.stream.closed:
            return
        self.stream.flush()
        self.stream.close()
        quality = APP_DIR / "out" / "localization_quality.jsonl"
        if quality.is_file():
            shutil.copy2(quality, self.directory / "localization_quality.jsonl")
        try:
            write_report(self.directory)
        except Exception as error:
            (self.directory / "report_error.txt").write_text(str(error) + "\n", encoding="utf-8")
            print(f"navigation report unavailable: {error}", flush=True)


def _pgm(path: Path) -> tuple[int, int, bytes]:
    with path.open("rb") as stream:
        def token() -> bytes:
            while True:
                line = stream.readline()
                if not line:
                    raise ValueError("incomplete PGM header")
                line = line.split(b"#", 1)[0].strip()
                if line:
                    return line

        if token() != b"P5":
            raise ValueError("expected P5 map")
        width, height = map(int, token().split())
        if int(token()) != 255:
            raise ValueError("expected 8-bit map")
        pixels = stream.read(width * height)
        if len(pixels) != width * height:
            raise ValueError("incomplete map pixels")
        return width, height, pixels


def waypoint_clearance_files(map_yaml: Path, map_pgm: Path,
                             waypoints_yaml: Path) -> dict:
    import yaml

    map_data = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    points = yaml.safe_load(waypoints_yaml.read_text(encoding="utf-8"))["waypoints"]
    width, height, pixels = _pgm(map_pgm)
    resolution = float(map_data["resolution"])
    origin_x, origin_y = map(float, map_data["origin"][:2])
    occupied = [(col, row) for row in range(height) for col in range(width)
                if pixels[row * width + col] < 100]
    nonfree = [(col, row) for row in range(height) for col in range(width)
               if pixels[row * width + col] <= 240]
    result = {}
    for name, point in points.items():
        x, y = float(point["x"]), float(point["y"])
        col = math.floor((x - origin_x) / resolution)
        row = height - 1 - math.floor((y - origin_y) / resolution)
        if 0 <= col < width and 0 <= row < height:
            cell = pixels[row * width + col]
            cell_state = "occupied" if cell < 100 else "free" if cell > 240 else "unknown"
        else:
            cell_state = "outside_map"
        closest = min((math.hypot(x - (origin_x + (col + 0.5) * resolution),
                                  y - (origin_y + (height - row - 0.5) * resolution))
                       for col, row in occupied), default=None)
        yaw = float(point["yaw"])
        cosine, sine = math.cos(yaw), math.sin(yaw)
        cell_radius = resolution / math.sqrt(2.0)
        half_length = 0.185 + 0.02 + cell_radius
        half_width = 0.325 + 0.02 + cell_radius
        oriented_rectangle_clear = True
        for col, row in nonfree:
            dx = origin_x + (col + 0.5) * resolution - x
            dy = origin_y + (height - row - 0.5) * resolution - y
            local_x = cosine * dx + sine * dy
            local_y = -sine * dx + cosine * dy
            if abs(local_x) <= half_length and abs(local_y) <= half_width:
                oriented_rectangle_clear = False
                break
        result[name] = {
            "goal": {"x": x, "y": y, "yaw": yaw},
            "map_cell": cell_state,
            "nearest_static_occupied_m": None if closest is None else round(closest, 4),
            "inside_0_4m_static_inflation": closest is not None and closest < 0.4,
            "oriented_rectangle_clear": oriented_rectangle_clear,
        }
    return result


def waypoint_clearance(session: Path) -> dict:
    snapshots = session / "snapshots"
    return waypoint_clearance_files(snapshots / "map.yaml", snapshots / "map.pgm",
                                    snapshots / "waypoints.yaml")


def review_session(session: Path) -> dict:
    manifest = json.loads((session / "manifest.json").read_text(encoding="utf-8"))
    goals: dict[str, dict] = {}
    topic_counts: Counter[str] = Counter()
    matches = []
    for line in _lines(session / "events.jsonl"):
        if not line.strip():
            continue
        event = json.loads(line)
        topic = event.get("topic", "")
        topic_counts[topic] += 1
        data = event.get("data", {})
        if not isinstance(data, dict):
            continue
        if topic == "CorrectedPose" and not data.get("predicted", False):
            score = data.get("match_response")
            if isinstance(score, (int, float)) and math.isfinite(score):
                matches.append(float(score))
        if topic != "NavigationStatus":
            continue
        goal_id = data.get("goal_id")
        if not goal_id:
            continue
        if not data.get("have_goal") and data.get("state") not in TERMINAL:
            continue
        row = goals.setdefault(goal_id, {
            "goal_id": goal_id,
            "target": data.get("goal"),
            "first_unix_ms": event["received_unix_ms"],
            "last_unix_ms": event["received_unix_ms"],
            "terminal_state": None,
            "min_goal_distance_m": None,
            "local_reasons": Counter(),
            "max_replan_count": 0,
        })
        if row["terminal_state"] is not None:
            continue
        row["last_unix_ms"] = event["received_unix_ms"]
        distance = data.get("goal_distance")
        if isinstance(distance, (int, float)) and distance >= 0:
            row["min_goal_distance_m"] = (
                distance if row["min_goal_distance_m"] is None
                else min(distance, row["min_goal_distance_m"])
            )
        row["max_replan_count"] = max(row["max_replan_count"], int(data.get("replan_count", 0)))
        reason = data.get("local_reason", "")
        if reason and data.get("local_mode") == "BLOCKED":
            row["local_reasons"][reason] += 1
        if data.get("state") in TERMINAL:
            row["terminal_state"] = data["state"]
            row["terminal_reason"] = data.get("reason")
            row["final_goal_distance_m"] = data.get("goal_distance")
            row["final_goal_yaw_error_rad"] = data.get("goal_yaw_error")
            row["final_pose"] = data.get("pose")
            row["nearest_live_obstacle_m"] = data.get("nearest_live_obstacle_m")
            row["nearest_collision_obstacle_m"] = data.get("nearest_collision_obstacle_m")
            row["nearest_collision_obstacle_xy"] = [
                data.get("nearest_collision_obstacle_x"),
                data.get("nearest_collision_obstacle_y"),
            ]
    for row in goals.values():
        row["duration_s"] = round((row["last_unix_ms"] - row["first_unix_ms"]) / 1000, 2)
        row["local_reasons"] = dict(row["local_reasons"])
    report = {
        "schema_version": 1,
        "session_id": manifest["session_id"],
        "artifacts": manifest["artifacts"],
        "topic_counts": dict(topic_counts),
        "localization_match_response": {
            "count": len(matches),
            "min": min(matches) if matches else None,
            "mean": sum(matches) / len(matches) if matches else None,
            "max": max(matches) if matches else None,
        },
        "goals": list(goals.values()),
        "map_point_clearance": waypoint_clearance(session),
    }
    return report


def _lines(path: Path):
    with path.open(encoding="utf-8") as stream:
        yield from stream


def write_report(session: Path) -> Path:
    report = review_session(session)
    destination = session / "report.json"
    destination.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return destination


def run_node() -> None:
    from dora import Node

    recorder = RunRecorder()
    print(f"navigation run archive: {recorder.directory}", flush=True)
    try:
        for raw in Node():
            event = raw if isinstance(raw, dict) else {
                key: raw[key] for key in ("type", "id", "value")
            }
            if event.get("type") == "STOP":
                break
            if event.get("type") != "INPUT" or event.get("id") not in TOPICS:
                continue
            try:
                recorder.record(event["id"], decode_dora_json(event["value"]))
            except (TypeError, ValueError, IndexError, AttributeError) as error:
                print(f"ignored malformed {event.get('id')}: {error}", flush=True)
    finally:
        recorder.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--report", nargs="?", const="latest", metavar="SESSION_DIR")
    action.add_argument("--current-clearance", action="store_true",
                        help="inspect saved points against the currently selected map")
    args = parser.parse_args()
    if args.current_clearance:
        current_map = MAP_PREFIX.with_suffix(".pgm")
        current_points = APP_DIR / "waypoints.yaml"
        result = {
            "map_sha256": sha256(current_map),
            "waypoints_sha256": sha256(current_points),
            "points": waypoint_clearance_files(MAP_PREFIX.with_suffix(".yaml"),
                                                current_map, current_points),
        }
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return
    if args.report is None:
        run_node()
        return
    if args.report == "latest":
        sessions = sorted(p for p in RUN_ROOT.iterdir() if p.is_dir()) if RUN_ROOT.is_dir() else []
        if not sessions:
            parser.error("no recorded navigation sessions")
        session = sessions[-1]
    else:
        session = Path(args.report)
    destination = write_report(session)
    report = json.loads(destination.read_text(encoding="utf-8"))
    print(f"session: {session}\nreport: {destination}")
    for goal in report["goals"]:
        print(f"{goal['goal_id']}: {goal['terminal_state'] or 'INCOMPLETE'} "
              f"min_distance={goal['min_goal_distance_m']} m "
              f"reason={goal.get('terminal_reason', '')}")


if __name__ == "__main__":
    main()
