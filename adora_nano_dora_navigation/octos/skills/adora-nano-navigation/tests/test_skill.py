#!/usr/bin/env python3
import json
import os
import stat
import subprocess
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MAIN = ROOT / "main"


def write_fake_curl(directory: Path, statuses: list[str]) -> Path:
    fake = directory / "fake-curl"
    state_file = directory / "calls"
    fake.write_text(
        """#!/usr/bin/env python3
import json, os, sys
from pathlib import Path
args = ' '.join(sys.argv[1:])
state_file = Path(os.environ['FAKE_CALLS'])
if '/healthz' in args:
    print('{"status":"ok"}')
elif 'go_to_named' in args:
    print('{"ok":true,"code":"QUEUED","msg":"queued","data":{"waypoint":"point1"}}')
elif 'get_status' in args:
    calls = int(state_file.read_text() or '0') if state_file.exists() else 0
    states = json.loads(os.environ['FAKE_STATUSES'])
    state = states[min(calls, len(states) - 1)]
    goal_id = 'old-goal' if calls == 0 else 'point1-test'
    state_file.write_text(str(calls + 1))
    nav = {"state": state, "reason": state.lower(), "goal_id": goal_id,
           "goal_distance": 0.0, "have_pose": state != "POSE_TIMEOUT",
           "pose_age_ms": 10 if state != "POSE_TIMEOUT" else -1,
           "localization_lost_count": 0}
    if os.environ.get('FAKE_SPARSE_STATUS') == '1':
        nav.pop('have_pose')
        nav.pop('pose_age_ms')
    print(json.dumps({"ok": True, "code": "OK", "msg": "navigation status",
                      "data": {"navigation": nav}}))
elif 'navigation.cancel' in args:
    print('{"ok":true,"code":"CANCEL_REQUESTED","msg":"cancelled","data":{}}')
else:
    print('unexpected curl call', file=sys.stderr)
    sys.exit(22)
""",
        encoding="utf-8",
    )
    fake.chmod(fake.stat().st_mode | stat.S_IXUSR)
    state_file.write_text("0", encoding="utf-8")
    return fake


def run_main(statuses: list[str], payload: dict, tool: str = "navigate_to_waypoint",
             sparse_status: bool = False, raw_status: dict | None = None,
             raw_age_ms: int = 0, unsafe_waypoint: str | None = None,
             missing_waypoint: str | None = None, tight_point4: bool = False):
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        fake = write_fake_curl(directory, statuses)
        clearance = directory / "fake-clearance.py"
        clearance.write_text(
            """import json, os
points = {name: {"map_cell": "free", "nearest_static_occupied_m": 0.8,
                 "inside_0_4m_static_inflation": False}
          for name in ["start", "point1", "point2", "point3", "point4"]}
unsafe = os.environ.get("FAKE_UNSAFE_WAYPOINT")
missing = os.environ.get("FAKE_MISSING_WAYPOINT")
tight = os.environ.get("FAKE_TIGHT_POINT4") == "1"
if unsafe in points:
    points[unsafe]["nearest_static_occupied_m"] = 0.31
    points[unsafe]["inside_0_4m_static_inflation"] = True
if missing in points:
    del points[missing]
if tight:
    points["point4"].update({"nearest_static_occupied_m": 0.315,
                             "inside_0_4m_static_inflation": True,
                             "oriented_rectangle_clear": True})
print(json.dumps({"map_sha256": "test-map", "waypoints_sha256": "test-points",
                  "points": points}))
""", encoding="utf-8")
        env = os.environ.copy()
        env.update(
            {
                "CURL_BIN": str(fake),
                "PYTHON_BIN": os.environ.get("PYTHON", "python3"),
                "FAKE_CALLS": str(directory / "calls"),
                "FAKE_STATUSES": json.dumps(statuses),
                "FAKE_SPARSE_STATUS": "1" if sparse_status else "0",
                "NAVIGATION_STATUS_FILE": str(directory / "navigation_status.json"),
                "NAV_POLL_INTERVAL_S": "0",
                "NAV_TIMEOUT_S": "2",
                "NAV_CLEARANCE_SCRIPT": str(clearance),
                "FAKE_UNSAFE_WAYPOINT": unsafe_waypoint or "",
                "FAKE_MISSING_WAYPOINT": missing_waypoint or "",
                "FAKE_TIGHT_POINT4": "1" if tight_point4 else "0",
            }
        )
        if raw_status is not None:
            (directory / "navigation_status.json").write_text(json.dumps({
                "received_unix_ms": int(time.time() * 1000) - raw_age_ms,
                "navigation": raw_status,
            }), encoding="utf-8")
        completed = subprocess.run(
            [str(MAIN), tool],
            input=json.dumps(payload),
            text=True,
            errors="replace",
            capture_output=True,
            env=env,
            timeout=5,
            check=False,
        )
        assert completed.returncode == 0, completed.stderr
        return json.loads(completed.stdout)


manifest = json.loads((ROOT / "manifest.json").read_text(encoding="utf-8"))
assert manifest["name"] == "adora-nano-navigation"
assert manifest["binary"] == "main"
assert [tool["name"] for tool in manifest["tools"]] == ["navigate_to_waypoint"]
schema = manifest["tools"][0]["input_schema"]
assert schema["required"] == ["waypoint"]
assert schema["properties"]["waypoint"]["enum"] == [
    "start", "point1", "point2", "point3", "point4"
]

success = run_main(["WAIT_GOAL", "EXECUTING", "REACHED"], {"waypoint": "point1"})
assert success["success"] is True, success
assert success["detail"]["state"] == "REACHED", success

sparse_success = run_main(
    ["WAIT_GOAL", "EXECUTING", "REACHED"], {"waypoint": "point1"},
    sparse_status=True,
    raw_status={"state": "WAIT_GOAL", "goal_id": "old-goal", "have_pose": True,
                "pose_age_ms": 10, "localization_lost_count": 0},
)
assert sparse_success["success"] is True, sparse_success

stale_raw = run_main(
    ["WAIT_GOAL"], {"waypoint": "point1"}, sparse_status=True,
    raw_status={"state": "WAIT_GOAL", "goal_id": "old-goal", "have_pose": True,
                "pose_age_ms": 10, "localization_lost_count": 0},
    raw_age_ms=10000,
)
assert stale_raw["success"] is False, stale_raw

blocked = run_main(["WAIT_GOAL", "BLOCKED"], {"waypoint": "point1"})
assert blocked["success"] is False, blocked
assert blocked["detail"]["state"] == "BLOCKED", blocked

invalid = run_main(["REACHED"], {"waypoint": "unknown"})
assert invalid["success"] is False, invalid
assert invalid["detail"]["state"] == "INVALID_PARAMS", invalid

unsafe = run_main(["WAIT_GOAL"], {"waypoint": "point4"},
                  unsafe_waypoint="point4")
assert unsafe["success"] is False, unsafe
assert unsafe["detail"]["state"] == "WAYPOINT_UNSAFE", unsafe

missing = run_main(["WAIT_GOAL"], {"waypoint": "point4"},
                   missing_waypoint="point4")
assert missing["success"] is False, missing
assert missing["detail"]["state"] == "WAYPOINT_MISSING", missing

tight_allowed = run_main(["WAIT_GOAL", "EXECUTING", "REACHED"],
                         {"waypoint": "point4"}, tight_point4=True)
assert tight_allowed["success"] is True, tight_allowed

tight_for_other_point = run_main(["WAIT_GOAL"], {"waypoint": "point1"},
                                 unsafe_waypoint="point1", tight_point4=True)
assert tight_for_other_point["success"] is False, tight_for_other_point
assert tight_for_other_point["detail"]["state"] == "WAYPOINT_UNSAFE", tight_for_other_point

unknown_tool = run_main(["REACHED"], {"waypoint": "point1"}, "wrong_tool")
assert unknown_tool["success"] is False, unknown_tool
assert unknown_tool["detail"]["state"] == "INVALID_TOOL", unknown_tool

not_localized = run_main(["POSE_TIMEOUT"], {"waypoint": "point1"})
assert not_localized["success"] is False, not_localized
assert not_localized["detail"]["state"] == "POSE_TIMEOUT", not_localized

still_running = run_main(["RUNNING"], {"waypoint": "point1"})
assert still_running["success"] is False, still_running
assert still_running["detail"]["state"] == "RUNNING", still_running

print("ADORA NANO synchronous Bash navigation skill: PASS")
