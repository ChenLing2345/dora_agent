"""patrol_nodes/executor.py —— 双机接替 executor 节点（spec §16，plan T10）。

一个 executor 进程 = 一台机器上的巡逻执行者；角色由 ``PATROL_EXECUTOR_ID`` 决定
（dataflow 的 ``executor_a`` / ``executor_b`` 节点各自 env 写死）：

    A（主）  启动即接管：本机生成 ``task_id``（时间戳字符串）→ run_patrol(from_station
             取参数文件，缺省 0) → 每跑完一站广播 ``station_done``（含全量进度快照）
             → 终态广播 ``patrol_done``（ALL_DONE/PARTIAL）或 ``patrol_aborted``
             （reason + from_station=失败站 + 快照）→ 退出。收到 B 的 ``claim``
             （task_id 相同）→ 置停止标志（stop_check 合并：stop 文件 or claim 标志）
             → 回 ``ack`` → 本站间隙停手 → 本地报告留痕（不广播终态，B 已接管）。

    B（备）  启动只观察、不跑巡逻（跟踪 ``last_station_idx`` 与 A 的进度快照）；
             听到 ``patrol_aborted`` → ``claim(basis=aborted_heard, from_station=A 的值)``；
             看到对端 signal 通道 ``INPUT_CLOSED``（A 进程死亡）→
             ``claim(basis=input_closed, from_station=last_station_idx+1``，没收到过
             station_done 则 0)``；**接棒前必过 preflight**（验本机导航/定位/工具）；
             接过棒后跑法与 A 相同，终态广播自己的结论；听到 ``patrol_done``
             → 合并报告落盘后退出。

线程模型（spec §16.4，本文件最容易踩的地方）：``run_patrol`` 是阻塞长跑（30-60
分钟），只能放后台线程；而 ``send_output`` **只能在主线程调用**。两者用一条线程安全
队列分开：worker 线程只 ``enqueue``（消息 / 结束哨兵 ``_FINISHED``），主线程在事件
循环里 ``deliver()`` 出队并发送——worker 永不碰 node（单测里假 Node 会对非主线程的
``send_output`` 直接抛异常，把这条约束钉死）。

防串台（spec §16.2）：每条消息都带 ``task_id``；task_id 与本机不一致的消息**一律
忽略（只记日志）**。A 的 task_id 本机生成；B 启动时先用自己的兜底 id，收到第一条
对端消息即**绑定**对方的 task_id（此后本机消息都用绑定的 id），这样 A 才认 B 的 claim。

复用而非重写：参数/计划/结果文件/停止文件/锁/preflight/归档+增量落盘全部走
``orchestration`` 的现成函数（``load_params`` / ``preflight`` / ``build_abort_report``
/ ``build_result`` / ``write_result_json`` / ``_finish_result`` /
``make_station_callback`` / ``clear_stop_file`` / ``default_stop_check`` /
``default_nav_status``）；本文件只管"接替协议"这一层，不重复巡逻决策与报告规则。

纯函数与假节点注入：本机没有 dora，单测用 ``sys.modules["dora"] = <假模块>`` 装假
dora（同 tests/test_orchestration.py），并注入 fake run_patrol / fake preflight / fake
runner 把整条接替链跑通（``main()`` 本地不跑，20T 由 dataflow 拉起）。
"""
from __future__ import annotations

import json
import os
import queue as queue_mod
import threading
import time
from datetime import datetime

import pyarrow as pa

import dora  # noqa: F401 —— 与 orchestration 一样，节点文件里的唯一 dora 依赖
from dora import Node

from patrol_nodes import messages
from patrol_nodes import orchestration as orch
from patrol_nodes import plan as plan_mod
from patrol_nodes import report as report_mod
from patrol_nodes import runner as runner_mod
from patrol_nodes import state_machine

__all__ = [
    "main", "run_executor", "Session", "merge_reports", "aborted_from_station",
    "last_done_idx", "status_needs_redo", "advance_progress", "snapshot_dry_run",
    "payload_value", "send_message",
    "resolve_role", "node_id_for", "peer_input_ids", "new_task_id",
    "ROLE_A", "ROLE_B", "VALID_ROLES", "ROLE_ENV", "PEER", "CH_TICK",
    "CH_SIGNAL", "CH_CLAIM", "CH_DONE", "LOCK_RETRIES", "LOCK_RETRY_DELAY_S",
    "OUTCOME_RAN", "OUTCOME_PEER_DONE", "OUTCOME_YIELDED", "OUTCOME_USER_STOPPED",
    "OUTCOME_PREFLIGHT_FAILED", "OUTCOME_LOCKED", "OUTCOME_INVALID_ROLE",
    "OUTCOME_PLAN_INVALID", "OUTCOME_STOPPED", "OUTCOME_ERROR",
]

# ------------------------------------------------------------------ 常量

ROLE_A = "A"          # 主：启动即接管
ROLE_B = "B"          # 备：观察 → 接棒
VALID_ROLES = (ROLE_A, ROLE_B)
#: 角色环境变量（dataflow 的 executor_a / executor_b 各自写死）
ROLE_ENV = "PATROL_EXECUTOR_ID"
#: 对端角色（A 的对端是 B，反之亦然）
PEER = {ROLE_A: ROLE_B, ROLE_B: ROLE_A}

#: 通道名（与 dataflow yaml 的 outputs/inputs 一一对应）
CH_TICK = "tick"          # 来自本机 keepalive 的时钟（1s）
CH_SIGNAL = "signal"      # station_done / patrol_aborted / patrol_done（混跑，按 type 分）
CH_CLAIM = "claim"        # claim / ack（混跑，按 type 分）
CH_DONE = "done"          # 只作退出信号：本节点退出即关通道 → keepalive 收 INPUT_CLOSED

#: 对端通道在本节点的 input id（如 A 侧 signal_b / claim_b）
INPUT_SIGNAL = "signal"
INPUT_CLAIM = "claim"

#: 接棒抢锁的重试（A 让位/终止后才释放锁，B 抢锁要容忍这几毫秒的错位；）
LOCK_RETRIES = 3
LOCK_RETRY_DELAY_S = 2.0

#: worker → 主线程的结束哨兵（worker 停止入队的唯一标记）
_FINISHED = "__patrol_executor_finished__"

#: 会话结论（进 run_executor 返回值，日志与测试断言用）
OUTCOME_RAN = "ran"                     # 本机跑完了一轮巡逻（含接棒）
OUTCOME_PEER_DONE = "peer_done"         # B：A 报完工，无事可做
OUTCOME_YIELDED = "yielded"             # A：让位给 B
OUTCOME_USER_STOPPED = "user_stopped"   # 用户停止（reason/stop 文件）→ 不接棒
OUTCOME_PREFLIGHT_FAILED = "preflight_failed"   # preflight 未过（A 不跑 / B 不接棒）
OUTCOME_LOCKED = "locked"               # 单实例锁被占
OUTCOME_INVALID_ROLE = "invalid_role"   # PATROL_EXECUTOR_ID 缺失/非法
OUTCOME_PLAN_INVALID = "plan_invalid"
OUTCOME_STOPPED = "stopped"             # 数据流被停（STOP 事件）
OUTCOME_ERROR = "error"


# ------------------------------------------------------------------ 纯函数

def resolve_role(raw=None) -> "str | None":
    """``PATROL_EXECUTOR_ID`` → ``"A"``/``"B"``（大小写不敏感）；缺失/非法返回 None。

    非法角色**不兜底成 A**（两台机器都当主 = 两个巡逻抢同一套硬件），由 run_executor
    直接写 ABORTED 结果文件并退出。
    """
    value = raw if raw is not None else os.environ.get(ROLE_ENV)
    if not isinstance(value, str):
        return None
    value = value.strip().upper()
    return value if value in VALID_ROLES else None


def node_id_for(role) -> str:
    """角色 → dora 节点名（**必须与 dataflow yaml 的节点 id 完全一致**）。

    dora 的 ``Node(name)`` 里的 name 就是 dataflow 里的节点 id：``executor_a`` /
    ``executor_b``。写错会拿到一个不存在于 dataflow 的节点名（dora 会把它当无名/错名
    节点，收发通道全对不上），所以这里只由角色推导，调用方不许手写字符串。
    """
    return "executor_{}".format(str(role or "").strip().lower())


def peer_input_ids(role) -> dict:
    """本节点要监听的对端通道 input id：A 听 ``signal_b``/``claim_b``，B 听 a 那对。

    未知角色返回 ``{}``（不抛——调用方在角色非法时本就该早退）。
    """
    peer = PEER.get(role)
    if peer is None:
        return {}
    lower = peer.lower()
    return {INPUT_SIGNAL: "signal_{}".format(lower),
            INPUT_CLAIM: "claim_{}".format(lower)}


def new_task_id(clock=None) -> str:
    """A 生成的任务号：**时间戳字符串**（spec §16.2 的反串台依据）。

    ``clock`` 可注入（单测断言固定字符串）。同一秒内启动的两台机器理论上会撞 id，
    但撞 id 正是"同一轮巡检"的定义（B 也绑定它），无害。
    """
    now = clock() if callable(clock) else datetime.now()
    return now.strftime("%Y%m%d-%H%M%S")


def send_message(node, channel: str, msg: dict) -> None:
    """把消息编码成 JSON 文本发到通道（载荷形态与 patrol_task.yaml 的 keepalive 一致）。"""
    node.send_output(channel, pa.array([messages.encode_message(msg)]))


def payload_value(value):
    """dora 事件载荷 → 单条消息载荷（pyarrow 数组 / list / 标量 三形态）。

    真实 dora 的 ``event["value"]`` 是 pyarrow 数组（``to_pylist()[0]`` 才是那条 JSON
    文本）；单测里可能直接给 list 或字符串。取不到内容返回 None（调用方当坏消息）。
    """
    if value is None or isinstance(value, (dict, str, bytes, bytearray)):
        return value
    to_pylist = getattr(value, "to_pylist", None)
    if callable(to_pylist):
        try:
            items = to_pylist()
        except Exception:  # noqa: BLE001 —— 载荷异常一律当没收到
            return None
        return items[0] if isinstance(items, (list, tuple)) and items else None
    if isinstance(value, (list, tuple)) and value:
        return value[0]
    return None


def _status_of(record) -> str:
    if isinstance(record, dict):
        return str(record.get("status") or "").upper()
    return ""


def _record_idx(record, pos: int) -> int:
    """站点记录的下标：优先记录自带的 idx（缺省用它在列表里的位置）。"""
    idx = record.get("idx") if isinstance(record, dict) else None
    if isinstance(idx, int) and not isinstance(idx, bool) and idx >= 0:
        return idx
    return pos


def _copy_report(report) -> dict:
    """报告深一层拷贝（stations/extras 都换新容器，绝不改到调用方的 dict）。"""
    report = report if isinstance(report, dict) else {}
    stations = [dict(rec) for rec in (report.get("stations") or [])
                if isinstance(rec, dict)]
    extras = report.get("extras")
    return {
        "started_at": report.get("started_at"),
        "finished_at": report.get("finished_at"),
        "overall": report.get("overall"),
        "stations": stations,
        "extras": dict(extras) if isinstance(extras, dict) else {},
    }


def _earliest(a, b):
    """两个 ISO 时间串里较早的那个（空串/None 不参与；接棒报告要留 A 的起始时间）。"""
    values = [v for v in (a, b) if isinstance(v, str) and v]
    return min(values) if values else None


def _latest(a, b):
    values = [v for v in (a, b) if isinstance(v, str) and v]
    return max(values) if values else None


def merge_reports(local, peer) -> dict:
    """本机报告 + 对端快照 → 一份全量报告（spec §16.4：最后一棒负责合并落盘）。

    站点按 ``idx`` 对齐，**本机跑过的站（非 PENDING）优先**，对端的记录填补本机视角下
    的 PENDING 前缀（B 接棒时 from_station 之前的站全是 PENDING，正是要靠 A 的快照补）。
    ``overall`` 用合并后的站点状态重算（``report.overall_from_stations``）——所以
    "B 接棒后把剩下的站全跑完"的终态是 ALL_DONE，而不是本机视角的 PARTIAL。
    时间取两边的极值（started_at 取早、finished_at 取晚），extras 以本机为准再补
    ``merged_from`` 便于现场核对哪些站是谁跑的。两个入参都不被修改。
    """
    local_ok = isinstance(local, dict) and bool(local)
    peer_ok = isinstance(peer, dict) and bool(peer)
    if not local_ok and not peer_ok:
        return _copy_report({})
    if not local_ok:
        return _copy_report(peer)
    if not peer_ok:
        return _copy_report(local)

    by_idx: dict = {}
    for report in (peer, local):        # 先对端、后本机（本机覆盖）
        for pos, rec in enumerate(report.get("stations") or []):
            if not isinstance(rec, dict):
                continue
            idx = _record_idx(rec, pos)
            if report is local and _status_of(rec) == report_mod.STATUS_PENDING \
                    and idx in by_idx:
                continue    # 本机的 PENDING 前缀不覆盖对端的真实记录
            by_idx[idx] = dict(rec)

    stations = [by_idx[i] for i in sorted(by_idx)]
    local_records = len(local.get("stations") or [])
    peer_records = len(peer.get("stations") or [])
    extras = dict(local.get("extras") or {})
    extras["merged_from"] = {"local_stations": local_records,
                             "peer_stations": peer_records,
                             "stations": len(stations)}
    return {
        "started_at": _earliest(local.get("started_at"), peer.get("started_at")),
        "finished_at": _latest(local.get("finished_at"), peer.get("finished_at")),
        "overall": (report_mod.overall_from_stations(stations) if stations
                    else (local.get("overall") or peer.get("overall"))),
        "stations": stations,
        "extras": extras,
    }


def aborted_from_station(snapshot) -> int:
    """中止消息的 ``from_station``：**没做完的那一站**（B 从该站重做，spec §16.3.3）。

    取第一个 ABORTED 站的 idx；没有 ABORTED 站就退回快照 extras 里的 from_station；
    再没有就 0。
    """
    snapshot = snapshot if isinstance(snapshot, dict) else {}
    for pos, rec in enumerate(snapshot.get("stations") or []):
        if not isinstance(rec, dict):
            continue
        if _status_of(rec) == report_mod.STATUS_ABORTED:
            return _record_idx(rec, pos)
    extras = snapshot.get("extras")
    start = extras.get("from_station") if isinstance(extras, dict) else None
    if isinstance(start, int) and not isinstance(start, bool) and start >= 0:
        return start
    return 0


def status_needs_redo(status) -> bool:
    """该站终态是否"还要（重）做"：PENDING（压根没跑）+ ABORTED（中止在这一站）。

    这一条是**接棒起点规则**的一部分（spec §16.3.3"该站 A 未完成，B 重做"）。
    station_done 照发（对端和现场要看到这一站怎么了），但这类站**不推进进度下标**——
    否则 B 在 INPUT_CLOSED 路径上按"最后一条 station_done 的 idx+1"续跑时，会把
    A 没做完的那一站整个漏掉：A 广播了失败站的终态却在 patrol_aborted 出门前进程死亡
    （秒级竞态），B 就会从下一站开始跑，被跳过的站永远不会有人补做。
    """
    return status in (report_mod.STATUS_PENDING, report_mod.STATUS_ABORTED)


def advance_progress(current: int, idx, status) -> int:
    """进度下标推进（``last_station_idx`` 的唯一写入口）：只有"跑完且不用重做"的站 +1。

    SKIPPED 算推进（A 已下结论，B 不必重做）；ABORTED/PENDING 原地不动（见
    ``status_needs_redo``）；非法 idx（负数/bool/非整数）一律忽略。
    """
    if not isinstance(idx, int) or isinstance(idx, bool) or idx < 0:
        return current
    if status_needs_redo(status):
        return current
    return max(current, idx)


def last_done_idx(snapshot) -> int:
    """快照里"已了结且不必重做"的最大站下标（全 PENDING/没有站点 → -1）。

    只作 B 的兜底：正常靠 station_done 的 idx 累加（``last_station_idx``），
    万一进度事件丢了一条，收到过快照也能把起点推对。与 ``advance_progress`` 同一口径：
    PENDING/ABORTED 站不推进（ABORTED 站正是 B 该补做的那一站）。
    """
    snapshot = snapshot if isinstance(snapshot, dict) else {}
    best = -1
    for pos, rec in enumerate(snapshot.get("stations") or []):
        if not isinstance(rec, dict) or status_needs_redo(_status_of(rec)):
            continue
        best = max(best, _record_idx(rec, pos))
    return best


def snapshot_dry_run(snapshot) -> bool:
    """从对端快照里读出"这轮是不是 dry_run"（安全兜底：dry_run 不许升级成真跑）。

    先看 ``extras.dry_run``；老快照没这个键就退回"有站以 dry_run 收尾"（state_machine
    的 dry_run 语义：SUCCEEDED + reason=dry_run）。
    """
    snapshot = snapshot if isinstance(snapshot, dict) else {}
    extras = snapshot.get("extras")
    if isinstance(extras, dict) and "dry_run" in extras:
        return orch._as_bool(extras.get("dry_run"), False)
    for rec in snapshot.get("stations") or []:
        if isinstance(rec, dict) and _status_of(rec) == report_mod.STATUS_SUCCEEDED \
                and str(rec.get("reason") or "") == "dry_run":
            return True
    return False


def abort_reason(snapshot) -> str:
    """中止消息的 reason：extras.abort_reason → 首个 ABORTED 站的原因 → "aborted"。"""
    snapshot = snapshot if isinstance(snapshot, dict) else {}
    extras = snapshot.get("extras")
    if isinstance(extras, dict):
        for key in ("abort_reason", "reason"):
            value = extras.get(key)
            if isinstance(value, str) and value.strip():
                return value.strip()
    for rec in snapshot.get("stations") or []:
        if isinstance(rec, dict) and _status_of(rec) == report_mod.STATUS_ABORTED:
            reason = rec.get("reason")
            if isinstance(reason, str) and reason.strip():
                return reason.strip()
    return "aborted"


def _jsonable(value):
    """消息载荷必须是可 JSON 序列化的纯数据（站 detail 里可能混进奇怪对象）。

    json 往返一趟：能过去的原样（深拷贝），过不去的叶子用 ``str()`` 兜底——
    宁可消息里的某个字段是字符串，也不能因为一条进度事件把巡逻线程炸掉。
    """
    try:
        return json.loads(json.dumps(value, ensure_ascii=False))
    except Exception:  # noqa: BLE001 —— 兜底再兜底
        try:
            return json.loads(json.dumps(value, ensure_ascii=False, default=str))
        except Exception:  # noqa: BLE001
            return {}


def _default_sleep(seconds: float) -> None:
    """默认等待（抢锁重试用；单测注入 no-op 免等）。"""
    time.sleep(seconds)


def _brief(msg) -> str:
    """消息摘要（日志用，不打印整个快照）。"""
    if not isinstance(msg, dict):
        return str(msg)
    keys = ("type", "executor", "idx", "status", "reason", "from_station", "basis")
    return " ".join("{}={}".format(k, msg[k]) for k in keys if k in msg)


# ------------------------------------------------------------------ 会话

class Session:
    """一次 executor 运行的会话状态（每个 dora 进程一个实例，依赖全可注入）。

    线程约定：``enqueue`` 谁都能调；``emit`` / ``deliver`` 只能在主线程调。
    """

    def __init__(self, role, *, node, plan=None, params=None, task_id=None,
                 result_path=None, runner=None, run_patrol_fn=None,
                 preflight_fn=None, acquire_lock=None, release_lock=None,
                 stop_check=None, nav_status_fn=None, clock=None,
                 lock_retries=None, lock_retry_delay_s=None, sleep=None,
                 log=None):
        self.role = role
        self.node = node
        self.plan = plan if isinstance(plan, dict) else {}
        self.params = dict(params) if isinstance(params, dict) else {}
        self.own_task_id = task_id or new_task_id(clock)
        self.bound_task_id = None            # B：绑定到对端 task_id 后不再改
        self.result_path = str(result_path or orch.result_file_path())

        self.runner = runner or runner_mod.run_skill_main
        self.run_patrol_fn = run_patrol_fn or state_machine.run_patrol
        self.preflight_fn = preflight_fn or orch.preflight
        self.acquire_lock = acquire_lock or runner_mod.acquire_pid_lock
        self.release_lock = release_lock or runner_mod.release_pid_lock
        self.base_stop_check = stop_check or orch.default_stop_check
        self.nav_status_fn = nav_status_fn or orch.default_nav_status
        self.lock_retries = LOCK_RETRIES if lock_retries is None else int(lock_retries)
        self.lock_retry_delay_s = (LOCK_RETRY_DELAY_S if lock_retry_delay_s is None
                                   else float(lock_retry_delay_s))
        self.sleep = sleep or _default_sleep
        self.log = log or orch._default_log
        self.clock = clock or datetime.now

        self.peer_inputs = peer_input_ids(role)     # {"signal": "signal_b", ...}
        self.out = queue_mod.Queue()                # worker → 主线程
        self.stop_check = self._make_stop_check()

        # 协议状态
        self.sent = []                  # [{"channel", "message"}]
        self.received = []              # 收到并对上号的对端消息
        self.notes = []                 # 留痕（进报告 extras.cluster.notes）
        self.records = {}               # idx → 本机跑过的站记录（run_patrol 的同一个 dict）
        self.peer_snapshot = None       # 对端最近一次快照
        # B 眼里的对端进度：A 已了结且不必重做（ABORTED 不算）的最大站下标，初始 -1
        self.last_station_idx = -1
        self.claimed = False            # B：已发过 claim（此后忽略对端 signal）
        self.yield_requested = False    # A：收到 claim → 停止标志
        self.yielded_to = None
        self.user_stopped = False
        self.basis = None               # 本次接棒的依据（aborted_heard / input_closed）
        self.takeover_start = None
        self.exit_requested = False     # 主循环该收尾了（没有 worker 在跑）
        self.stop_requested = False     # 收到 STOP 事件
        self.thread = None
        self.started_at = None
        self.dry_run = False
        self.ran_patrol = False
        self.report = None
        self.result = None
        self.outcome = None
        self.preflight_cache = None

    # -------------------------------------------------- 属性

    @property
    def task_id(self) -> str:
        """本机对外用的任务号：B 绑定过就用对端的，否则用自己的兜底 id。"""
        return self.bound_task_id or self.own_task_id

    @property
    def worker_running(self) -> bool:
        return self.thread is not None and self.thread.is_alive()

    # -------------------------------------------------- 主线程：发送

    def emit(self, channel: str, msg: dict) -> None:
        """主线程唯一的发送出口（spec §16.4：send_output 只能在主线程）。"""
        send_message(self.node, channel, msg)
        self.sent.append({"channel": channel, "message": msg})
        self.log("[executor {}] → {} {}".format(self.role, channel, _brief(msg)))

    def enqueue(self, channel, msg) -> None:
        """worker 线程的唯一出口：只入队（主线程 deliver 时才真正发送）。"""
        self.out.put((channel, msg))

    def deliver(self) -> bool:
        """主线程出队并发送（返回 True = 收到结束哨兵，主循环可以收尾了）。"""
        finished = False
        while True:
            try:
                channel, msg = self.out.get_nowait()
            except queue_mod.Empty:
                break
            if channel is None or msg is _FINISHED:
                finished = True
                continue
            self.emit(channel, msg)
        return finished

    # -------------------------------------------------- 巡逻 worker

    def preflight(self):
        """接棒/起跑前的检查（可重复调用，结果缓存——B 在 claim 前先验，worker 复用）。"""
        if self.preflight_cache is None:
            try:
                problems = list(self.preflight_fn(
                    self.plan, orch.nav_bridge_url(), orch.arm_bridge_url(),
                    log=self.log))
            except Exception as exc:  # noqa: BLE001 —— 检查器自己崩了按"没过"算
                problems = [orch._problem(
                    "preflight_error", "{}: {}".format(type(exc).__name__, exc))]
            self.preflight_cache = (not problems, problems)
            self.log("[executor {}] preflight {}".format(
                self.role, "通过" if not problems else
                "未通过：" + "; ".join(problems)))
        return self.preflight_cache

    def start_patrol(self, from_station, dry_run, basis=None) -> bool:
        """起一个巡逻 worker 线程（A 启动即调；B 在 claim 之后调）。"""
        if self.worker_running:
            self.log("[executor {}] 已有巡逻在跑，忽略重复启动".format(self.role))
            return False
        self.basis = basis
        self.takeover_start = max(0, int(from_station))
        self.dry_run = bool(dry_run)
        self.started_at = orch._now_iso()
        self.ran_patrol = True
        self.thread = threading.Thread(target=self._worker,
                                       args=(self.takeover_start, self.dry_run),
                                       name="patrol-worker", daemon=True)
        self.thread.start()
        self.log("[executor {}] 开始巡逻：from_station={} dry_run={} basis={}"
                 .format(self.role, self.takeover_start, self.dry_run, basis))
        return True

    def _worker(self, from_station: int, dry_run: bool) -> None:
        """后台线程：preflight → 抢锁 → run_patrol → 终态（**只入队，不发送**）。"""
        try:
            ok, problems = self.preflight()
            if not ok:
                reason = orch.preflight_reason(problems) or "preflight_failed"
                report = orch.build_abort_report(
                    self.plan, reason, params=self._params_for(from_station, dry_run),
                    from_station=from_station, problems=problems)
                self.finalize(report_mod.OVERALL_ABORTED, report,
                              reason=reason, note="preflight 未通过",
                              outcome=OUTCOME_PREFLIGHT_FAILED)
                return
            if not self._acquire():
                report = orch.build_abort_report(
                    self.plan, orch.REASON_LOCKED,
                    params=self._params_for(from_station, dry_run),
                    from_station=from_station)
                self.finalize(report_mod.OVERALL_ABORTED, report,
                              reason=orch.REASON_LOCKED, note="已有巡逻在跑",
                              outcome=OUTCOME_LOCKED)
                return
            try:
                orch.clear_stop_file()
                overall, report = self.run_patrol_fn(
                    self.plan, self.runner, from_station=from_station,
                    dry_run=dry_run, stop_check=self.stop_check,
                    on_station_done=self.make_callback(from_station, dry_run),
                    nav_status_fn=self.nav_status_fn)
                self.finalize(overall, report, note="巡逻结束")
            finally:
                self._release()
        except Exception as exc:  # noqa: BLE001 —— 任何意外都不 panic，留结果文件
            self.log("[executor {}] 巡逻异常：{}: {}".format(
                self.role, type(exc).__name__, exc))
            self.finalize(report_mod.OVERALL_ABORTED, None,
                          error="{}: {}".format(type(exc).__name__, exc),
                          note="巡逻异常")
        finally:
            self.out.put((None, _FINISHED))

    def _params_for(self, from_station, dry_run) -> dict:
        merged = dict(self.params)
        merged["from_station"] = int(from_station)
        merged["dry_run"] = bool(dry_run)
        return merged

    def _acquire(self) -> bool:
        """抢单实例锁（A 让位/终止后才释放，B 抢锁容忍几毫秒错位——有界重试）。"""
        attempts = max(1, self.lock_retries)
        for attempt in range(attempts):
            try:
                if bool(self.acquire_lock()):
                    return True
            except Exception as exc:  # noqa: BLE001 —— 抢锁异常按"被占"算
                self.log("[executor {}] 抢锁异常：{}".format(self.role, exc))
            if attempt < attempts - 1:
                self.sleep(self.lock_retry_delay_s)
        return False

    def _release(self) -> None:
        try:
            self.release_lock()
        except Exception as exc:  # noqa: BLE001 —— 释放失败不影响结果文件
            self.log("[executor {}] 释放锁失败：{}".format(self.role, exc))

    def _make_stop_check(self):
        """停止检查（合并）：**用户 stop 文件 or 让位标志 or 数据流被停**。

        让位标志走 stop_check 是 spec §16.3.5 的落地方式：A 收到 claim 后不硬杀正在
        跑的站任务，只在**站间隙**停手（state_machine 的检查点语义，spec §10）。
        """
        def check() -> bool:
            if self.yield_requested:
                self.log("[executor {}] 已让位（{}），本站间隙停手"
                         .format(self.role, self.yielded_to))
                return True
            if self.stop_requested:
                return True
            try:
                return bool(self.base_stop_check())
            except Exception as exc:  # noqa: BLE001 —— 检查器异常不阻断巡逻
                self.log("[executor {}] stop_check 异常（当未停止）：{}"
                         .format(self.role, exc))
                return False
        return check

    def make_callback(self, from_station, dry_run):
        """每站收尾回调：复用 orchestration 的归档+增量落盘，再叠一层 station_done。"""
        base = orch.make_station_callback(
            self.plan, params=self.params, from_station=from_station,
            dry_run=dry_run, log=self.log)

        def on_station_done(idx, record):
            try:
                base(idx, record)
            except Exception as exc:  # noqa: BLE001 —— 归档/落盘失败不打断巡逻
                self.log("[executor {}] 警告：站收尾回调异常：{}".format(self.role, exc))
            if isinstance(record, dict):
                self.records[idx] = record
            self.publish_progress(idx, record)

        return on_station_done

    def publish_progress(self, idx, record) -> None:
        """广播 station_done（进度事件，spec §16.2；worker 线程 → 队列）。

        注意：本机自己的进度**不动** ``last_station_idx``——那个字段只跟踪**对端**
        （B 眼里的 A 干到第几站，接棒起点用它），本机跑过的站在 ``self.records`` 里。
        """
        status = _status_of(record) or report_mod.STATUS_SUCCEEDED
        try:
            message = messages.make_station_done(
                self.role, self.task_id, int(idx), status, self.snapshot())
        except Exception as exc:  # noqa: BLE001 —— 一条进度事件不该炸掉巡逻
            self.log("[executor {}] 警告：station_done 构造失败（不广播）：{}"
                     .format(self.role, exc))
            return
        self.enqueue(CH_SIGNAL, message)

    def snapshot(self) -> dict:
        """本机到此刻的全量进度快照（对端前缀 + 本机已跑站；消息载荷与落盘共用）。"""
        return _jsonable(merge_reports(self.local_report(), self.peer_snapshot))

    def local_report(self, *, finished_at=None, overall=None) -> dict:
        """本机视角的报告骨架：自跑的站 + 其余 PENDING 占位（与 state_machine 同形）。"""
        specs = orch._station_specs(self.plan)
        stations = []
        for i, spec in enumerate(specs):
            record = self.records.get(i)
            stations.append(dict(record) if isinstance(record, dict)
                            else orch._pending_record(i, spec))
        return {
            "started_at": self.started_at or orch._now_iso(),
            "finished_at": finished_at,
            "overall": overall,
            "stations": stations,
            "extras": {
                "from_station": (self.takeover_start
                                 if self.takeover_start is not None else 0),
                "dry_run": bool(self.dry_run),
                "params": dict(self.params),
                "cluster": self.cluster_extras(),
            },
        }

    def cluster_extras(self) -> dict:
        """报告 extras.cluster：谁跑的、谁接的棒、让位给谁（现场/评委核对用）。"""
        peer = self.peer_snapshot if isinstance(self.peer_snapshot, dict) else None
        info = {
            "executor": self.role,
            "task_id": self.task_id,
            "own_task_id": self.own_task_id,
            "takeover_basis": self.basis,
            "takeover_from_station": self.takeover_start,
            "yielded_to": self.yielded_to,
            "user_stopped": bool(self.user_stopped),
            "peer": None,
            "notes": list(self.notes),
        }
        if peer is not None:
            info["peer"] = {
                "overall": peer.get("overall"),
                "finished_at": peer.get("finished_at"),
                "stations": len(peer.get("stations") or []),
                "from_station": orch._as_dict(peer.get("extras")).get("from_station"),
                "abort_reason": orch._as_dict(peer.get("extras")).get("abort_reason"),
            }
        return info

    # -------------------------------------------------- 终态

    def finalize(self, overall, report, *, error=None, reason=None, note="",
                 broadcast=True, outcome=None) -> None:
        """终态：合并报告 → 落盘 → 广播终态消息（worker 线程调，只入队）。

        ``broadcast=False`` 或已让位（yielded_to 非空）时不广播终态——B 已接管，
        终态由 B 广播（A 的本地报告照样落盘留痕）。``outcome`` 显式给了就用它，
        否则按结论推导（供单测/调用方断言会话去向）。
        """
        merged = None
        if isinstance(report, dict):
            merged = merge_reports(report, self.peer_snapshot)
            merged["finished_at"] = merged.get("finished_at") or orch._now_iso()
            extras = merged.setdefault("extras", {})
            extras["cluster"] = self.cluster_extras()
            extras["params"] = dict(self.params)
            overall = merged.get("overall") or overall
            orch._write_report_quiet(merged, self.plan, self.log)
        elif error is not None:
            overall = report_mod.OVERALL_ABORTED

        if outcome is not None:
            self.outcome = outcome
        elif self.yielded_to is not None:
            self.outcome = OUTCOME_YIELDED
        elif merged is not None:
            self.outcome = OUTCOME_RAN
        else:
            self.outcome = OUTCOME_ERROR
        if self.yielded_to is not None:
            self.notes.append("已让位给 {}（本机不再广播终态）".format(self.yielded_to))

        result = orch.build_result(overall, report=merged, error=error, reason=reason)
        self.report = merged
        # 先落盘、后广播：终态消息发出去时结果文件/报告一定已经在盘上
        # （B 收到就能读到 A 的结论；单测把这个顺序钉死）
        self.result = orch._finish_result(self.result_path, result, self.log,
                                          note or "executor {} 结束".format(self.role))

        if broadcast and self.yielded_to is None:
            # 兜底路径（连报告都没有）也要广播中止：B 唯一能接棒的信号就是这个
            self.broadcast_terminal(overall, merged if merged is not None else {
                "stations": [],
                "extras": {"abort_reason": str(error or reason or "aborted")},
            })

    def broadcast_terminal(self, overall, snapshot) -> None:
        """终态广播：ALL_DONE/PARTIAL → patrol_done；ABORTED → patrol_aborted。"""
        payload = _jsonable(snapshot)
        try:
            if overall in (report_mod.OVERALL_ALL_DONE, report_mod.OVERALL_PARTIAL):
                message = messages.make_patrol_done(self.role, self.task_id, payload)
            else:
                message = messages.make_patrol_aborted(
                    self.role, self.task_id, abort_reason(payload),
                    aborted_from_station(payload), payload)
        except Exception as exc:  # noqa: BLE001 —— 构造不出来也不能炸掉收尾
            self.log("[executor {}] 警告：终态消息构造失败：{}".format(self.role, exc))
            return
        self.enqueue(CH_SIGNAL, message)

    def finalize_without_run(self, reason, *, outcome, problems=(),
                             broadcast=False) -> None:
        """本机不跑（preflight 未过 / 用户停止）：把已知的报告落盘后退出，不广播。

        报告优先用"对端快照 + 本机空骨架"合并（现场能看到 A 干到哪），没有对端快照
        就按 preflight 中止构造一份 ABORTED 报告。
        """
        if isinstance(self.peer_snapshot, dict) and self.peer_snapshot:
            report = merge_reports(self.local_report(), self.peer_snapshot)
        else:
            report = orch.build_abort_report(
                self.plan, reason, params=self.params,
                from_station=self.resume_start(), problems=list(problems or ()))
        self.outcome = outcome
        self.notes.append(reason)
        self.exit_requested = True
        self.finalize(report.get("overall") or report_mod.OVERALL_ABORTED, report,
                      reason=reason, note="executor {} 未接管".format(self.role),
                      broadcast=broadcast, outcome=outcome)

    # -------------------------------------------------- 接棒决策（主线程）

    def resume_start(self) -> int:
        """INPUT_CLOSED 接棒的起点：**last_station_idx + 1**（没进度则 0）。"""
        base = self.last_station_idx
        if base < 0:
            base = last_done_idx(self.peer_snapshot)   # 兜底：进度事件丢了也能推对
        return max(0, base + 1)

    def takeover_from(self, candidate) -> int:
        """接棒起点：默认从 A 没做完的那一站补做（spec §16.3.3）。

        plan 的 ``cluster.takeover_from_failed_station=false`` 时退回"从头重跑"。
        """
        start = max(0, int(candidate) if isinstance(candidate, int)
                    and not isinstance(candidate, bool) else 0)
        try:
            cluster = plan_mod.cluster_config(self.plan)
        except Exception:  # noqa: BLE001 —— 配置读不出就按默认（补做）
            cluster = {}
        if cluster and cluster.get("takeover_from_failed_station") is False:
            self.notes.append("cluster.takeover_from_failed_station=false → 接棒从头重跑")
            return 0
        return start

    def user_stop_requested(self) -> bool:
        """本机是否也有停止标志（用户 stop 文件）——有的话不许接棒。"""
        try:
            return bool(self.base_stop_check())
        except Exception:  # noqa: BLE001
            return False

    def claim_and_run(self, *, basis: str, start: int) -> None:
        """B 的接棒：**先验本机**（preflight）→ claim → 起 worker。"""
        ok, problems = self.preflight()
        if not ok:
            reason = orch.preflight_reason(problems) or "preflight_failed"
            self.log("[executor B] 接棒前 preflight 未通过（{}）→ 不 claim".format(reason))
            self.finalize_without_run(
                reason, outcome=OUTCOME_PREFLIGHT_FAILED, problems=problems)
            return
        self.claimed = True
        dry_run = bool(self.dry_run) or snapshot_dry_run(self.peer_snapshot)
        try:
            self.emit(CH_CLAIM, messages.make_claim(self.role, self.task_id,
                                                    int(start), basis))
        except Exception as exc:  # noqa: BLE001 —— claim 发不出去就别跑（避免无声明接管）
            self.log("[executor B] claim 失败（不接管）：{}".format(exc))
            self.claimed = False
            self.outcome = OUTCOME_ERROR
            self.exit_requested = True
            return
        self.notes.append("接棒：basis={} from_station={} dry_run={}"
                          .format(basis, start, dry_run))
        self.start_patrol(start, dry_run, basis=basis)

    def on_claim(self, msg) -> None:
        """A 侧：收到 B 的接棒声明 → 停止标志 + ack + 本地留痕（spec §16.3.5）。"""
        if self.role != ROLE_A:
            self.log("[executor B] 忽略 claim（本机不是主）")
            return
        if self.yielded_to is not None:
            self.log("[executor A] 已让位给 {}，忽略重复 claim".format(self.yielded_to))
            return
        self.yield_requested = True          # stop_check 合并读取 → 站间隙停手
        self.yielded_to = msg.get("executor")
        self.notes.append("让位给 {}（task_id={} basis={} from_station={}）".format(
            self.yielded_to, msg.get("task_id"), msg.get("basis"),
            msg.get("from_station")))
        try:
            self.emit(CH_CLAIM, messages.make_ack(self.role, self.task_id))
        except Exception as exc:  # noqa: BLE001 —— ack 发不出去也要停手（B 已在接）
            self.log("[executor A] 警告：ack 发送失败：{}".format(exc))
        self.log("[executor A] 收到接棒声明 → 本站间隙停手（本地报告留痕）")

    def on_station_done(self, msg) -> None:
        """B 侧：观察 A 的进度（更新 last_station_idx + 存快照）。"""
        if self.role != ROLE_B:
            self.log("[executor A] 忽略对端进度事件（本机是主）")
            return
        idx = msg.get("idx")
        if isinstance(idx, int) and not isinstance(idx, bool):
            status = str(msg.get("status") or "").upper()
            self.last_station_idx = advance_progress(self.last_station_idx, idx, status)
        snapshot = msg.get("report_snapshot")
        if isinstance(snapshot, dict):
            self.peer_snapshot = snapshot
        self.log("[executor B] 观察：A 完成第 {} 站（{}）".format(idx, msg.get("status")))

    def on_peer_aborted(self, msg) -> None:
        """B 侧：听到 A 中止 → 立即接棒（basis=aborted_heard, from_station=A 的值）。"""
        if self.role != ROLE_B:
            self.log("[executor A] 忽略对端中止消息（本机是主）")
            return
        if self.claimed or self.worker_running:
            self.log("[executor B] 已在接棒/已接管，忽略对端中止消息")
            return
        if isinstance(msg.get("report_snapshot"), dict):
            self.peer_snapshot = msg["report_snapshot"]
        reason = str(msg.get("reason") or "")
        if reason == state_machine.REASON_STOPPED:
            self.user_stopped = True
            self.log("[executor B] A 因用户停止而中止 → 不接棒（尊重用户停止）")
            self.finalize_without_run("stopped_by_user", outcome=OUTCOME_USER_STOPPED)
            return
        if self.user_stop_requested():
            self.user_stopped = True
            self.log("[executor B] 本机 stop 文件在 → 不接棒")
            self.finalize_without_run("stopped_by_user", outcome=OUTCOME_USER_STOPPED)
            return
        self.claim_and_run(basis=messages.BASIS_ABORTED_HEARD,
                           start=self.takeover_from(msg.get("from_station")))

    def on_peer_done(self, msg) -> None:
        """B 侧：A 报完工 → 合并报告落盘后退出（绝不接棒）。"""
        if self.role != ROLE_B:
            self.log("[executor A] 忽略对端完工消息（本机是主）")
            return
        if self.claimed or self.worker_running:
            self.log("[executor B] 已在接棒/已接管，忽略对端完工消息")
            return
        if isinstance(msg.get("report_snapshot"), dict):
            self.peer_snapshot = msg["report_snapshot"]
        report = merge_reports(self.local_report(), self.peer_snapshot)
        self.log("[executor B] A 已跑完（overall={}）→ 合并报告后退出".format(
            report.get("overall")))
        self.finalize_without_run_merge(report, OUTCOME_PEER_DONE)

    def finalize_without_run_merge(self, report, outcome) -> None:
        """B 不跑但要落盘（A 完工）：合并报告 + 结果文件，不广播。"""
        self.outcome = outcome
        self.notes.append("A 完工，B 只合并报告")
        self.exit_requested = True
        self.finalize(report.get("overall") or report_mod.OVERALL_ALL_DONE, report,
                      note="executor B 合并 A 的报告", broadcast=False,
                      outcome=outcome)

    def on_peer_closed(self, eid: str) -> None:
        """对端通道关闭：B 侧 = A 进程死亡 → 接棒（spec §16.3.4）；A 侧忽略。"""
        if self.role != ROLE_B:
            self.log("[executor A] 忽略 {} 关闭（不影响本机巡逻）".format(eid))
            return
        if self.claimed or self.worker_running:
            self.log("[executor B] 已接管，忽略 {} 关闭".format(eid))
            return
        if self.user_stopped:
            self.exit_requested = True
            return
        if self.user_stop_requested():
            self.user_stopped = True
            self.log("[executor B] 本机 stop 文件在 → 不接棒")
            self.finalize_without_run("stopped_by_user", outcome=OUTCOME_USER_STOPPED)
            return
        start = self.takeover_from(self.resume_start())
        self.log("[executor B] {} 关闭（A 进程死亡）→ 接棒 from_station={}"
                 .format(eid, start))
        self.claim_and_run(basis=messages.BASIS_INPUT_CLOSED, start=start)

    # -------------------------------------------------- 事件入口（主线程）

    def accept_task_id(self, task_id, sender) -> bool:
        """task_id 防串台（spec §16.2）：不同轮次的消息一律忽略。

        B 在收到第一条对端消息时**绑定**对方的 task_id（此后本机消息都用它），
        否则 A 永远认不出 B 的 claim。
        """
        if self.bound_task_id is None:
            if self.role == ROLE_B and sender != self.role:
                self.bound_task_id = task_id
                self.notes.append("绑定 A 的 task_id={}".format(task_id))
                self.log("[executor B] 绑定对端 task_id={}".format(task_id))
                return True
            return bool(task_id) and task_id == self.own_task_id
        return task_id == self.bound_task_id

    def on_message(self, msg: dict) -> None:
        """一条解析通过的消息（主线程）：先防串台，再按类型分派。"""
        mtype = msg.get("type")
        sender = msg.get("executor")
        if sender == self.role:
            self.log("[executor {}] 忽略本机回环消息（{}）".format(self.role, mtype))
            return
        if not self.accept_task_id(msg.get("task_id"), sender):
            self.log("[executor {}] 忽略 task_id 不匹配的消息（{} from {}: {} != {}）"
                     .format(self.role, mtype, sender, msg.get("task_id"),
                             self.task_id))
            return
        self.received.append(msg)
        self.log("[executor {}] ← {} {}".format(self.role, msg.get("executor"),
                                                _brief(msg)))
        if mtype == messages.TYPE_CLAIM:
            self.on_claim(msg)
        elif mtype == messages.TYPE_STATION_DONE:
            self.on_station_done(msg)
        elif mtype == messages.TYPE_PATROL_ABORTED:
            self.on_peer_aborted(msg)
        elif mtype == messages.TYPE_PATROL_DONE:
            self.on_peer_done(msg)
        elif mtype == messages.TYPE_ACK:
            self.log("[executor B] 收到 A 的让位确认（basis={}）".format(msg.get("basis")))
        else:
            self.log("[executor {}] 忽略未知类型消息（{}）".format(self.role, mtype))

    def on_input(self, eid: str, value) -> None:
        """INPUT 事件（主线程）：对端通道上的消息。"""
        payload = payload_value(value)
        msg = messages.parse_message(payload)
        if msg is None:
            self.log("[executor {}] 忽略无法解析的载荷（{}）".format(self.role, eid))
            return
        self.on_message(msg)

    def on_stop(self) -> None:
        """STOP 事件：数据流被停——不再接棒/起跑，收尾退出。"""
        self.stop_requested = True
        self.outcome = self.outcome or OUTCOME_STOPPED
        self.log("[executor {}] 收到 STOP（数据流停止）".format(self.role))

    def summary(self) -> dict:
        return {
            "role": self.role,
            "task_id": self.task_id,
            "own_task_id": self.own_task_id,
            "bound_task_id": self.bound_task_id,
            "outcome": self.outcome,
            "basis": self.basis,
            "takeover_from_station": self.takeover_start,
            "yielded_to": self.yielded_to,
            "ran_patrol": self.ran_patrol,
            "sent": list(self.sent),
            "received": list(self.received),
            "notes": list(self.notes),
            "report": self.report,
            "result": self.result,
            "result_path": self.result_path,
        }


# ------------------------------------------------------------------ 入口

def run_executor(*, role=None, node=None, plan=None, params=None, task_id=None,
                 result_path=None, runner=None, run_patrol_fn=None,
                 preflight_fn=None, acquire_lock=None, release_lock=None,
                 stop_check=None, nav_status_fn=None, clock=None,
                 lock_retries=None, lock_retry_delay_s=None, sleep=None,
                 log=None) -> dict:
    """跑一个 executor 会话（纯装配 + 主线程事件循环），返回会话摘要 dict。

    依赖全可注入（与 orchestration.run_once 同款）：单测用 fake node / fake
    run_patrol / fake preflight / fake runner 就能把双机接替链整条跑通，不 import
    真 dora、不碰硬件、不碰 /tmp。
    """
    log = log or orch._default_log
    role = resolve_role(role)
    if role is None:
        raw = os.environ.get(ROLE_ENV)
        message = ("invalid_role: {}= {!r}（必须是 A 或 B；宁可不跑，也不能两机同时当主）"
                   .format(ROLE_ENV, raw))
        log("[executor] " + message)
        path = str(result_path or orch.result_file_path())
        orch._finish_result(path, orch.build_result(
            report_mod.OVERALL_ABORTED, error=message), log, "角色非法")
        return {"role": None, "outcome": OUTCOME_INVALID_ROLE, "task_id": None,
                "sent": [], "received": [], "notes": [message], "report": None,
                "result": {"overall": report_mod.OVERALL_ABORTED, "error": message},
                "result_path": path}

    node = node if node is not None else Node(node_id_for(role))

    if plan is None:
        try:
            plan = plan_mod.load_plan(orch.plan_file_path())
        except Exception as exc:  # noqa: BLE001 —— PlanError 及任何读盘异常
            message = "plan_invalid: {}".format(exc)
            log("[executor {}] 计划加载失败：{}".format(role, exc))
            path = str(result_path or orch.result_file_path())
            orch._finish_result(path, orch.build_result(
                report_mod.OVERALL_ABORTED, error=message), log, "计划加载失败")
            return {"role": role, "outcome": OUTCOME_PLAN_INVALID, "task_id": None,
                    "sent": [], "received": [], "notes": [message],
                    "report": None,
                    "result": {"overall": report_mod.OVERALL_ABORTED,
                               "error": message},
                    "result_path": path}

    params = params if isinstance(params, dict) else orch.load_params()
    session = Session(role, node=node, plan=plan, params=params, task_id=task_id,
                      result_path=result_path, runner=runner,
                      run_patrol_fn=run_patrol_fn, preflight_fn=preflight_fn,
                      acquire_lock=acquire_lock, release_lock=release_lock,
                      stop_check=stop_check, nav_status_fn=nav_status_fn,
                      clock=clock, lock_retries=lock_retries,
                      lock_retry_delay_s=lock_retry_delay_s, sleep=sleep, log=log)

    if role == ROLE_A:
        # 启动即接管（from_station / dry_run 仍由参数文件说了算；）
        session.start_patrol(max(0, orch._as_int(params.get("from_station"), 0)),
                             orch._as_bool(params.get("dry_run"), False))
    else:
        log("[executor B] 观察模式启动（只听不跑，等 A 中止或进程死亡）")

    for event in node:
        kind = event.get("type") if isinstance(event, dict) else None
        try:
            if session.deliver():        # worker 入队的消息在主线程发出去
                break
            if session.exit_requested:
                break
            if kind == "STOP":
                session.on_stop()
                break
            if kind == "INPUT":
                eid = event.get("id")
                if eid in session.peer_inputs.values():
                    session.on_input(eid, event.get("value"))
            elif kind == "INPUT_CLOSED":
                eid = event.get("id")
                if eid in session.peer_inputs.values():
                    session.on_peer_closed(eid)
        except Exception as exc:  # noqa: BLE001 —— 单条事件处理异常不结束会话
            log("[executor {}] 事件处理异常（继续）：{}: {}".format(
                role, type(exc).__name__, exc))
    session.deliver()                    # 收尾：把 worker 最后的消息发完
    return session.summary()


def main(node=None) -> None:
    """dora 节点入口（Node 名 = dataflow 节点 id：executor_a / executor_b）。

    角色从 ``PATROL_EXECUTOR_ID`` 读；本函数**不抛异常**（任何意外都写 ABORTED 结果
    文件，让 main（bash）拿到结论而不是超时）。
    """
    role = resolve_role()
    node = node if node is not None else Node(node_id_for(role or ROLE_A))
    try:
        run_executor(role=role, node=node)
    except Exception as exc:  # noqa: BLE001 —— 最后一道兜底，绝不 panic
        orch._default_log("[executor] 致命异常（已写结果文件）：{}: {}".format(
            type(exc).__name__, exc))
        try:
            orch.write_result_json(orch.build_result(
                report_mod.OVERALL_ABORTED,
                error="{}: {}".format(type(exc).__name__, exc)))
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
