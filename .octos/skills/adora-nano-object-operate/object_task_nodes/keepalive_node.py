"""Tiny node that keeps the object dataflow alive and closes it on task end.

orchestration 终态时广播 done 消息；本节点收到后退出，作为唯一 source
退出后 dora run 判 AllInputsClosed 自拆整个 dataflow。orchestration 异常
崩溃没发 done 时由超时兜底自行退出（与 adora-nano-valve-operate 同模式）。
"""
from __future__ import annotations

import json
import os
import threading
import time

TIMEOUT_S = float(os.environ.get("OBJECT_TASK_KEEPALIVE_TIMEOUT_S", "300.0"))


def main() -> None:
    import pyarrow as pa
    from dora import Node

    node = Node("keepalive")
    interval_s = max(1.0, float(os.environ.get("OBJECT_TASK_KEEPALIVE_S", "5.0")))
    done = threading.Event()

    def tick_loop() -> None:
        while not done.is_set():
            node.send_output("tick", pa.array([json.dumps({"ts": time.time()})]))
            time.sleep(interval_s)

    def timeout_guard() -> None:
        time.sleep(TIMEOUT_S)
        os._exit(0)  # 兜底：orchestration 崩溃没发 done 时自行退出拆 dataflow

    threading.Thread(target=tick_loop, daemon=True).start()
    threading.Thread(target=timeout_guard, daemon=True).start()

    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] != "INPUT" or event["id"] != "done":
            continue
        return


if __name__ == "__main__":
    main()
