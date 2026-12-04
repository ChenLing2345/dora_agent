"""patrol dataflow 的 keepalive 节点（单机/多机共用一个模块）。

职责（从 valve 的 keepalive 内联写法独立成模块）：
  1. 转发 dora/timer 的 tick：内建定时器事件载荷是 NullArray，直接透传给
     下游会 IndexError，必须重包装成 JSON 字符串 ``{"ts": <float>}``
     （与 valve 字节级一致）；
  2. 数据流生命周期的最后一环：executor/orchestration 退出后其 done 通道关闭
     （INPUT_CLOSED）→ 本节点退出 → 数据流级联自拆（零 pkill，valve 验证模式）。

节点 id 不硬编码：daemon spawn 节点时会注入 DORA_NODE_ID 环境变量，
``Node()`` 无参即从环境读取（dora python API 的 init_from_env 路径），
所以单机 ``keepalive``、多机 ``keepalive_a/b`` 共用本模块无需配置。
"""
from __future__ import annotations

import json
import time
from typing import Any

import dora  # noqa: F401 —— 节点文件里的唯一 dora 依赖
import pyarrow as pa
from dora import Node

#: 收到这些事件类型（除 INPUT tick 外）即退出
EXIT_KINDS = ("INPUT", "INPUT_CLOSED", "STOP")


def tick_payload(now: float | None = None) -> str:
    """tick 事件的载荷：JSON 字符串（与 valve 字节级一致的 ``{"ts": <float>}``）。"""
    return json.dumps({"ts": now if now is not None else time.time()})


def should_exit(kind: str, event_id: Any) -> bool:
    """退出判定：INPUT 且 id=tick 是转发（不退出）；其余 INPUT 与
    INPUT_CLOSED、STOP 都触发退出（exit 前记 reason）。"""
    if kind == "INPUT":
        return event_id != "tick"
    return kind in ("INPUT_CLOSED", "STOP")


def run_keepalive(node=None, now_fn=time.time) -> str:
    """keepalive 主循环（可注入 fake node/时钟做单测）。

    返回退出原因字符串，如 ``channel-closed``、``INPUT:done``、``STOP:None``。
    """
    node = node if node is not None else Node()
    reason = "channel-closed"
    for event in node:
        kind = event["type"]
        if kind == "INPUT" and event["id"] == "tick":
            node.send_output("tick", pa.array([tick_payload(now_fn())]))
        elif should_exit(kind, event.get("id")):
            reason = "{}:{}".format(kind, event.get("id"))
            break
    print("keepalive exit ({})".format(reason), flush=True)
    return reason


def main() -> None:
    run_keepalive()


if __name__ == "__main__":
    main()
