#!/usr/bin/env python3
import argparse
import json
import os
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_WAYPOINTS = ROOT / "apps" / "adora_nano_navigation" / "waypoints.yaml"


def main():
    parser = argparse.ArgumentParser(description="Send a named waypoint to a running Dora route")
    parser.add_argument("waypoint")
    parser.add_argument("--waypoints", type=Path, default=DEFAULT_WAYPOINTS)
    parser.add_argument("--fifo", default="/tmp/adora_goal_command_fifo")
    args = parser.parse_args()

    data = yaml.safe_load(args.waypoints.read_text(encoding="utf-8"))
    waypoints = data.get("waypoints", {})
    if args.waypoint not in waypoints:
        parser.error(f"unknown waypoint: {args.waypoint}")
    value = waypoints[args.waypoint]
    payload = {"id": args.waypoint, "x": float(value["x"]),
               "y": float(value["y"]), "yaw": float(value["yaw"])}
    if not os.path.exists(args.fifo):
        parser.error(f"goal-command FIFO does not exist: {args.fifo}")
    with open(args.fifo, "w", encoding="utf-8") as stream:
      stream.write(json.dumps(payload, separators=(",", ":")) + "\n")
    print(f"GoalCommand queued: {json.dumps(payload, ensure_ascii=False)}")


if __name__ == "__main__":
    main()
