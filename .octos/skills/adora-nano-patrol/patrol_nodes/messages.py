"""patrol_nodes/messages.py —— 多机接替的消息协议（纯逻辑模块：不 import dora，也不
import 本包其他模块）。

对应多机扩展协议：A/B 两机之间
**只有 5 类消息，无心跳**——

    station_done    A → B   进度事件：A 跑完一站（每站一条；INPUT_CLOSED 接棒时
                            B 靠它知道 A 干到第几站，spec §16.3.3）
    patrol_aborted  A → B   终态：A 中止，自带 from_station（B 立即接棒）
    patrol_done     A → B   终态：A 跑完（B 无事可做）
    claim           B → A   接棒声明（basis = aborted_heard | input_closed）
    ack             A → B   让位确认（A 收到 claim 后停手）

字段（spec §16.2 的 JSON 形状）::

    {"type", "executor", "task_id"}                  # 五类共有：必有且非空字符串
    {"idx", "status", "report_snapshot"}             # station_done 额外
    {"reason", "from_station", "report_snapshot"}    # patrol_aborted 额外
    {"report_snapshot"}                              # patrol_done 额外
    {"from_station", "basis", "ts"?}                 # claim 额外（ts 可选，不校验）
                                                     # ack 无额外字段

两条错误处理原则（故意不对称）：

- ``make_*`` **构造即校验**：非法参数抛 ``ValueError``——发送端 fail-fast，绝不广播
  一条对端会静默丢弃的消息（B 收不到接棒信号的后果是巡检缺口，比抛异常严重）。
- ``decode_message`` / ``parse_message`` **一律返回 None，绝不抛异常**：消息通道上的
  坏消息（半截 JSON、异构载荷）不该杀死 dora 节点。

向前兼容：**多余字段不拒绝**（只校验必填与类型，不认识的字段原样透传），新版本发
出的额外字段不会被老节点判成非法消息。
"""
import json


# ---------------------------------------------------------------- 消息类型

TYPE_STATION_DONE = "station_done"
TYPE_PATROL_ABORTED = "patrol_aborted"
TYPE_PATROL_DONE = "patrol_done"
TYPE_CLAIM = "claim"
TYPE_ACK = "ack"

#: 全部合法消息类型（顺序即 的列举顺序）
VALID_TYPES = (TYPE_STATION_DONE, TYPE_PATROL_ABORTED, TYPE_PATROL_DONE,
               TYPE_CLAIM, TYPE_ACK)


# ---------------------------------------------------------------- claim 依据

BASIS_ABORTED_HEARD = "aborted_heard"    # 收到 A 的 patrol_aborted（立即接棒）
BASIS_INPUT_CLOSED = "input_closed"      # A 的通道 INPUT_CLOSED（A 进程死亡，秒级）

#: 全部合法接棒依据（的两个接棒触发，无第三种）
VALID_BASES = (BASIS_ABORTED_HEARD, BASIS_INPUT_CLOSED)


# ---------------------------------------------------------------- 校验原语


def _is_nonempty_str(value):
    """必有且非空的字符串（数字/None/空串都不算）。"""
    return isinstance(value, str) and value != ""


def _is_station(value):
    """非负整数（``from_station`` 与 station_done 的 ``idx`` 共用本校验）。

    bool 是 int 子类必须排除（``True`` 是消息/配置笔误）。
    """
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _validate(msg):
    """校验消息 dict，合法返回原 dict，非法返回 None（本模块所有校验的唯一出口）。

    spec §16.2 的规则：必有 type/executor/task_id（非空字符串）+ type 枚举；各类型
    的额外必填按类型分支检查；**多余字段不校验**（向前兼容）。
    """
    if not isinstance(msg, dict):
        return None

    for field in ("type", "executor", "task_id"):
        if not _is_nonempty_str(msg.get(field)):
            return None

    mtype = msg["type"]
    if mtype not in VALID_TYPES:
        return None

    if mtype == TYPE_STATION_DONE:
        # 进度事件：idx（完成的是第几站）+ status（该站终态）+ 全量进度快照
        if not _is_station(msg.get("idx")):
            return None
        if not _is_nonempty_str(msg.get("status")):
            return None
        if not isinstance(msg.get("report_snapshot"), dict):
            return None
    elif mtype == TYPE_PATROL_ABORTED:
        if not _is_nonempty_str(msg.get("reason")):
            return None
        if not _is_station(msg.get("from_station")):
            return None
        if not isinstance(msg.get("report_snapshot"), dict):
            return None
    elif mtype == TYPE_PATROL_DONE:
        if not isinstance(msg.get("report_snapshot"), dict):
            return None
    elif mtype == TYPE_CLAIM:
        if not _is_station(msg.get("from_station")):
            return None
        if msg.get("basis") not in VALID_BASES:
            return None
    # ack：无额外字段。ts 等可选字段四类都不校验（：claim 的 ts 可选）
    return msg


def _checked(msg):
    """构造端出口：合法原样返回，非法抛 ValueError（发送端 fail-fast）。"""
    if _validate(msg) is None:
        raise ValueError("非法的巡逻消息：%r" % (msg,))
    return msg


# ---------------------------------------------------------------- 构造


def make_station_done(executor: str, task_id: str, idx: int, status: str,
                      report_snapshot: dict) -> dict:
    """A 的站点完成进度事件（每站一条，**事件驱动不是心跳**，spec §16.2）。

    ``idx`` = 刚完成的站下标，``status`` = 该站终态（SUCCEEDED/SKIPPED/ABORTED/TIMEOUT），
    ``report_snapshot`` = A 到此刻的**全量**报告快照——B 用它跟上进度：INPUT_CLOSED 接棒时
    "从最后一条 station_done 的 idx+1 续跑"（spec §16.3.3）就靠这条消息。
    """
    return _checked({
        "type": TYPE_STATION_DONE,
        "executor": executor,
        "task_id": task_id,
        "idx": idx,
        "status": status,
        "report_snapshot": report_snapshot,
    })


def make_patrol_aborted(executor: str, task_id: str, reason: str,
                        from_station: int, report_snapshot: dict) -> dict:
    """A 中止消息。``from_station`` = A 没做完的那一站（B 从该站重做，spec §16.3.3），
    ``report_snapshot`` = A 的进度快照（B 拼进最终报告，两机落盘一致）。
    """
    return _checked({
        "type": TYPE_PATROL_ABORTED,
        "executor": executor,
        "task_id": task_id,
        "reason": reason,
        "from_station": from_station,
        "report_snapshot": report_snapshot,
    })


def make_patrol_done(executor: str, task_id: str, report_snapshot: dict) -> dict:
    """A 跑完消息（全量报告快照）。B 收到后无事可做，仅落痕。"""
    return _checked({
        "type": TYPE_PATROL_DONE,
        "executor": executor,
        "task_id": task_id,
        "report_snapshot": report_snapshot,
    })


def make_claim(executor: str, task_id: str, from_station: int, basis: str) -> dict:
    """B 的接棒声明（executor=B，从 A 的 ``from_station`` 起补做）。

    ``ts`` 本函数不填：spec §16.2 标注为可选且不校验，调用方需要时自行加键即可
    （多余字段不拒绝）。构造是纯函数——同一参数永远产出同一 dict，便于测试断言。
    """
    return _checked({
        "type": TYPE_CLAIM,
        "executor": executor,
        "task_id": task_id,
        "from_station": from_station,
        "basis": basis,
    })


def make_ack(executor: str, task_id: str) -> dict:
    """A 的让位确认（收到 B 的 claim 后的回执，A 随即停手）。"""
    return _checked({
        "type": TYPE_ACK,
        "executor": executor,
        "task_id": task_id,
    })


# ---------------------------------------------------------------- 编解码


def encode_message(msg: dict) -> str:
    """消息 dict → JSON 文本（``ensure_ascii=False``：中文原样，便于日志/前台看）。

    本函数只做序列化、**不校验**（校验在 ``make_*`` 构造端）；载荷不可序列化时按
    ``json.dumps`` 语义抛 ``TypeError``——发送端自己的数据问题，fail-fast 是对的。
    """
    return json.dumps(msg, ensure_ascii=False)


def decode_message(s: str) -> dict | None:
    """JSON 文本 → 消息 dict；解析失败或校验不过一律返回 None（绝不抛异常）。

    坏消息在 dora 通道上随时可能出现（半截 JSON、别的节点发的异构载荷），返回 None
    让调用方"当没收到"继续跑，绝不能因一条坏消息杀死巡逻节点。
    """
    if not isinstance(s, str):
        return None
    try:
        msg = json.loads(s)
    except Exception:  # noqa: BLE001 - JSONDecodeError/UnicodeError… 一律当坏消息
        return None
    return _validate(msg)


def parse_message(payload) -> dict | None:
    """dora 消息载荷 → 消息 dict；非法一律 None（与 decode 同款绝不抛）。

    兼容三种载荷形态：dict（已解析的 dora 消息）、str（JSON 文本）、bytes/bytearray
    （原始字节，dora 部分通道的形态，按 UTF-8 解码）。其它类型（None/数字/列表…）
    一律 None。
    """
    if isinstance(payload, dict):
        return _validate(payload)
    if isinstance(payload, (bytes, bytearray)):
        try:
            payload = bytes(payload).decode("utf-8")
        except Exception:  # noqa: BLE001 - 非法 UTF-8 当坏消息
            return None
    if isinstance(payload, str):
        return decode_message(payload)
    return None
