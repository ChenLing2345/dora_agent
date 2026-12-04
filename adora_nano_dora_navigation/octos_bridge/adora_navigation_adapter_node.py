#!/usr/bin/env python3
from __future__ import annotations

import json
import logging
import sys
from pathlib import Path

import pyarrow as pa
from dora import Node

sys.path.insert(0, str(Path(__file__).resolve().parent))
from adora_navigation_adapter import Adapter, capabilities  # noqa: E402

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("adora-navigation-adapter")


def encode(payload: dict) -> pa.Array:
    return pa.array([json.dumps(payload, separators=(",", ":"))])


def main() -> None:
    node = Node()
    adapter = Adapter()
    advert = capabilities()
    node.send_output("capabilities", encode(advert))
    logger.info("ADORA navigation capabilities published")

    for raw_event in node:
        event = raw_event if isinstance(raw_event, dict) else {
            key: raw_event[key] for key in ("type", "id", "value")
        }
        if event.get("type") == "STOP":
            return
        if event.get("type") != "INPUT":
            continue
        if event.get("id") == "tick":
            node.send_output("capabilities", encode(capabilities()))
            continue
        if event.get("id") != "cmd_request":
            continue
        try:
            value = event["value"].to_pylist()[0]
            request = json.loads(value)
            response = adapter.handle(request)
        except Exception as error:  # keep the Dora node alive on malformed input
            logger.exception("invalid command request")
            response = {
                "envelope_version": "1.0",
                "spec_version": "1.0.0",
                "request_id": "",
                "ok": False,
                "code": "INVALID_REQUEST",
                "msg": str(error),
                "data": {},
            }
        node.send_output("cmd_response", encode(response))


if __name__ == "__main__":
    main()
