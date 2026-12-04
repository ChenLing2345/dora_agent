"""Tiny node that keeps the valve-task dataflow alive and closes it on task end.

orchestration 终态时广播 done 消息（orchestration/done）；本节点收到后退出，
作为唯一 source 退出后 dora run 判 AllInputsClosed 自拆整个 dataflow
（2026-09-11 真机实验验证，坑 17 机制）。orchestration 异常崩溃没发 done
时，由超时兜底（GLOBAL_DEADLINE + 余量）自行退出，避免 dataflow 永久残留。
"""
from __future__ import annotations

import json
import os
import threading
import time

STATUS_TIMEOUT_S = float(os.environ.get("VALVE_TASK_KEEPALIVE_TIMEOUT_S", "840.0"))


def main() -> None:
    import pyarrow as pa
    from dora import Node

    node = Node("keepalive")
    interval_s = max(1.0, float(os.environ.get("VALVE_TASK_KEEPALIVE_S", "5.0")))
    done = threading.Event()

    def tick_loop() -> None:
        while not done.is_set():
            node.send_output("tick", pa.array([json.dumps({"ts": time.time()})]))
            time.sleep(interval_s)

    def timeout_guard() -> None:
        time.sleep(STATUS_TIMEOUT_S)
        os._exit(0)  # 兜底：orchestration 崩溃没发 done 时自行退出拆 dataflow

    threading.Thread(target=tick_loop, daemon=True).start()
    threading.Thread(target=timeout_guard, daemon=True).start()

    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] != "INPUT" or event["id"] != "done":
            continue
        # 任务终态（orchestration 广播 done）——退出，dora run 自拆 dataflow
        return


if __name__ == "__main__":
    main()
