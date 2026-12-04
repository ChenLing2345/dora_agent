from __future__ import annotations

import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

from dora import Node

from valve_nodes.common import decode_json, encode_json, error_payload, new_request_id, now_iso


class ResultStore:
    def __init__(self) -> None:
        self.condition = threading.Condition()
        self.pending: dict[str, dict[str, Any]] = {}
        self.last_result: dict[str, Any] | None = None

    def create(self, payload: dict[str, Any]) -> str:
        request_id = str(payload.get("request_id") or new_request_id())
        payload["request_id"] = request_id
        with self.condition:
            self.pending[request_id] = {"request": payload, "created_at": now_iso()}
        return request_id

    def update(self, request_id: str, key: str, value: dict[str, Any]) -> None:
        with self.condition:
            item = self.pending.setdefault(request_id, {})
            item[key] = value
            item["updated_at"] = now_iso()
            det = item.get("detections")
            ann = item.get("annotated_image")
            if (
                isinstance(det, dict)
                and isinstance(ann, dict)
                and "success" in det
                and "success" in ann
            ):
                success = bool(det.get("success")) and bool(ann.get("success"))
                item["success"] = success
                if success:
                    item["image"] = det.get("image") or ann.get("image")
                    item["detections"] = det.get("detections")
                    item["annotated_image"] = ann.get("annotated_image")
                else:
                    item["error"] = det.get("error") or ann.get("error") or "valve pipeline failed"
                self.last_result = dict(item)
            elif "success" in item:
                self.last_result = dict(item)
            self.condition.notify_all()

    def wait(self, request_id: str, timeout_s: float) -> dict[str, Any]:
        deadline = time.monotonic() + timeout_s
        with self.condition:
            while True:
                item = self.pending.get(request_id, {})
                if "success" in item:
                    return dict(item)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return error_payload(request_id, "valve pipeline timed out")
                self.condition.wait(timeout=remaining)


def make_handler(store: ResultStore, dora_node: Node):
    timeout_s = float(os.environ.get("VALVE_PIPELINE_TIMEOUT_S", "70"))

    class Handler(BaseHTTPRequestHandler):
        def _send(self, status: int, payload: dict[str, Any]) -> None:
            data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self) -> None:  # noqa: N802
            if self.path == "/healthz":
                self._send(200, {"status": "ok", "service": "adora-nano-valve-operate-pipeline"})
            elif self.path == "/last_result":
                self._send(200, {"success": True, "last_result": store.last_result})
            else:
                self._send(404, {"success": False, "error": "not found"})

        def do_POST(self) -> None:  # noqa: N802
            if self.path != "/detect":
                self._send(404, {"success": False, "error": "not found"})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                payload = json.loads(self.rfile.read(size).decode("utf-8") or "{}")
                request_id = store.create(payload)
                dora_node.send_output("trigger", encode_json(payload))
                result = store.wait(request_id, timeout_s)
                self._send(200 if result.get("success") else 500, result)
            except Exception as exc:  # noqa: BLE001
                self._send(500, {"success": False, "error": str(exc)})

        def log_message(self, fmt: str, *args: Any) -> None:
            if os.environ.get("VALVE_PIPELINE_HTTP_LOG", "0") == "1":
                super().log_message(fmt, *args)

    return Handler


def main() -> None:
    dora_node = Node()
    store = ResultStore()
    host = os.environ.get("HTTP_HOST", "127.0.0.1")
    port = int(os.environ.get("HTTP_PORT", "8790"))
    server = ThreadingHTTPServer((host, port), make_handler(store, dora_node))
    thread = threading.Thread(target=server.serve_forever, name="valve-result-bridge-http", daemon=True)
    thread.start()
    print(f"[valve-result-bridge] serving http://{host}:{port}", flush=True)

    try:
        for event in dora_node:
            if event.get("type") == "STOP":
                break
            if event.get("type") != "INPUT":
                continue
            msg = decode_json(event["value"])
            request_id = str(msg.get("request_id", ""))
            if not request_id:
                continue
            if event.get("id") == "detections":
                store.update(request_id, "detections", msg)
            elif event.get("id") == "annotated_image":
                store.update(request_id, "annotated_image", msg)
            elif event.get("id") == "image_meta":
                store.update(request_id, "image_meta", msg)
    finally:
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
