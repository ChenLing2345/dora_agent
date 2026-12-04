from __future__ import annotations

import json
import os
import re
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Sequence

DORA_NAV_BIN = "/home/HwHiAiUser/.conda/envs/adora/bin/dora-nav"
ROBOT_ID = "adora-nano-001"
PREFIX = "vendor.adora.nano.navigation"
WAYPOINT_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")
Runner = Callable[[Sequence[str]], tuple[int, str, str]]


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def run_dora_nav(args: Sequence[str]) -> tuple[int, str, str]:
    binary = os.environ.get("DORA_NAV_BIN", DORA_NAV_BIN)
    completed = subprocess.run(
        [binary, *args], capture_output=True, text=True, check=False, timeout=10
    )
    return completed.returncode, completed.stdout.strip(), completed.stderr.strip()


def capabilities() -> dict[str, Any]:
    return {
        "envelope_version": "1.0",
        "spec_version": "1.0.0",
        "robot_id": ROBOT_ID,
        "vendor": "adora",
        "model": "nano",
        "sdk_version": "dora-nav",
        "node_version": "0.1.0",
        "ts": _now_iso(),
        "commands": [
            {
                "verb": f"{PREFIX}.go_to_named",
                "description": "Queue one saved absolute waypoint; poll get_status until REACHED.",
                "params_schema": {
                    "type": "object",
                    "properties": {"waypoint": {"type": "string"}},
                    "required": ["waypoint"],
                    "additionalProperties": False,
                },
            },
            {
                "verb": f"{PREFIX}.get_status",
                "description": "Read the current navigation status without changing motion.",
                "params_schema": {"type": "object", "properties": {}},
            },
            {
                "verb": f"{PREFIX}.cancel",
                "description": "Cancel the active navigation goal without stopping localization.",
                "params_schema": {"type": "object", "properties": {}},
            },
        ],
        "streams": [],
        "safety": {"heartbeat_timeout_ms": 0},
    }


class Adapter:
    def __init__(self, runner: Runner = run_dora_nav, status_file: Path | None = None) -> None:
        self._runner = runner
        self._status_file = status_file or Path(
            os.environ.get("NAVIGATION_STATUS_FILE", "/tmp/adora_navigation_status.json")
        )

    def _enrich_status(self, snapshot: dict[str, Any]) -> dict[str, Any]:
        """Restore supervisor fields omitted by the compact dora-nav CLI view."""
        try:
            raw_snapshot = json.loads(self._status_file.read_text(encoding="utf-8"))
            raw = raw_snapshot["navigation"]
            compact = snapshot["navigation"]
            age_ms = time.time() * 1000 - raw_snapshot["received_unix_ms"]
            if (0 <= age_ms < 2000 and isinstance(raw, dict)
                    and raw.get("state") == compact.get("state")
                    and raw.get("goal_id", "") == compact.get("goal_id", "")):
                snapshot["navigation"] = {**compact, **raw}
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            pass
        return snapshot

    def _response(
        self,
        request_id: str,
        ok: bool,
        code: str,
        msg: str,
        data: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        return {
            "envelope_version": "1.0",
            "spec_version": "1.0.0",
            "request_id": request_id,
            "ts": _now_iso(),
            "ok": ok,
            "code": code,
            "msg": msg,
            "data": data or {},
        }

    def handle(self, request: dict[str, Any]) -> dict[str, Any]:
        request_id = str(request.get("request_id", ""))
        verb = request.get("verb")
        params = request.get("params")
        if not request_id or not isinstance(verb, str) or not isinstance(params, dict):
            return self._response(request_id, False, "INVALID_REQUEST", "missing request_id, verb, or params")

        if verb == f"{PREFIX}.go_to_named":
            waypoint = params.get("waypoint")
            if not isinstance(waypoint, str) or not WAYPOINT_RE.fullmatch(waypoint):
                return self._response(request_id, False, "INVALID_PARAMS", "invalid waypoint name")
            return_code, stdout, stderr = self._runner([waypoint])
            if return_code == 0:
                return self._response(request_id, True, "QUEUED", stdout, {"waypoint": waypoint})
            return self._response(request_id, False, "DORA_NAV_ERROR", stderr or stdout)

        if verb == f"{PREFIX}.get_status":
            return_code, stdout, stderr = self._runner(["status", "--json"])
            if return_code != 0:
                return self._response(request_id, False, "DORA_NAV_ERROR", stderr or stdout)
            try:
                snapshot = json.loads(stdout)
            except json.JSONDecodeError as error:
                return self._response(request_id, False, "INVALID_STATUS", str(error))
            return self._response(
                request_id, True, "OK", "navigation status", self._enrich_status(snapshot)
            )

        if verb == f"{PREFIX}.cancel":
            return_code, stdout, stderr = self._runner(["cancel"])
            return self._response(
                request_id,
                return_code == 0,
                "CANCEL_REQUESTED" if return_code == 0 else "DORA_NAV_ERROR",
                stdout if return_code == 0 else (stderr or stdout),
            )

        return self._response(request_id, False, "UNSUPPORTED_VERB", f"unsupported verb: {verb}")
