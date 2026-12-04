"""MJPEG 预览服务：把逐帧 JPEG 推给浏览器（multipart/x-mixed-replace）。

viewer-gated：只有客户端连接时才按 interval 调 frame_provider 取帧，
无观众零开销。provider 返回 None（读帧失败）时跳过该拍。
Gemini335 预览（8082）与固定 USB 相机预览（8081）共用本模块。
"""
from __future__ import annotations

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

BOUNDARY = "frame"


def jpeg_bytes(color_bgr) -> bytes:
    import cv2

    ok, buf = cv2.imencode(".jpg", color_bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
    if not ok:
        raise RuntimeError("jpeg encode failed")
    return buf.tobytes()


def mjpeg_chunk(jpg: bytes) -> bytes:
    return (f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n"
            f"Content-Length: {len(jpg)}\r\n\r\n").encode() + jpg + b"\r\n"


class PreviewServer:
    """HTTP MJPEG 服务。start() 起守护线程；stop() 停止。"""

    def __init__(self, frame_provider, port: int = 8082, interval: float = 0.2):
        self._provider = frame_provider
        self._interval = interval
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:  # noqa: N802
                if self.path != "/cam.mjpg":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header(
                    "Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                try:
                    while True:
                        frame = outer._provider()
                        if frame is not None:
                            self.wfile.write(mjpeg_chunk(jpeg_bytes(frame)))
                            self.wfile.flush()
                        time.sleep(outer._interval)
                except (BrokenPipeError, ConnectionResetError):
                    pass  # 客户端断开

            def log_message(self, *args) -> None:  # 静默访问日志
                pass

        self._server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        self.port = self._server.server_port

    def start(self) -> threading.Thread:
        t = threading.Thread(target=self._server.serve_forever,
                             daemon=True, name="cam-preview")
        t.start()
        return t

    def stop(self) -> None:
        self._server.shutdown()
        self._server.server_close()
