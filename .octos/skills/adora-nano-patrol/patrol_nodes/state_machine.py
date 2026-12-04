"""patrol_nodes/state_machine.py —— 巡逻状态机（纯逻辑，可单测）。

设计依据：巡逻主循环 / 站间触发机制 / 失败策略矩阵。

接口约定（T2/T4/T5 按此对齐）：
    run_patrol(plan, runner, from_station=0, dry_run=False,
               stop_check=None, on_station_done=None,
               nav_status_fn=None) -> (overall, report_dict)

    overall ∈ {"ALL_DONE", "PARTIAL", "ABORTED"}
    runner(main_path, tool, params, timeout_s) -> 含 .ok/.envelope/.timed_out 的对象
        （duck-typing，本模块不 import runner 模块）
    stop_check() -> bool（无则恒 False）
    on_station_done(idx, record) -> None（每站收尾回调，成功/跳过/中止都调）
    nav_status_fn() -> dict（8769 get_status 快照，含 localization_score）
    record = {station, waypoint, tool, status, reason, duration_s, archived, detail}
        # 上面 8 个是接口约定字段；记录里另有 idx（报告 §9 要）/ started_at（该站
        # 开始时刻；未执行的站为 None）。archived 初始为 []，由 on_station_done
        # 回调（T4 归档）就地填充——回调收到的是报告里的同一个对象。
        # detail = 该站任务 envelope 的 detail 原样展开（state/error/rounds...）
        # + 保留子键 "patrol"（{"nav": {...}, "task_attempts", "task_state",
        # "timed_out"}，导航段/重试次数的取证信息）
    status ∈ PENDING/SUCCEEDED/SKIPPED/ABORTED/TIMEOUT
        # FAILED 只是站内中间态（重试耗尽那一刻），按策略转 SKIPPED 或 ABORTED
    report = {started_at, finished_at, overall, stations[], extras}
        # extras 记 from_station / dry_run / localization_score / return_to_start /
        # stopped_by_user / callback_errors

约束：不 import dora（由 orchestration 薄壳负责）、不 import 本包其他模块；
plan 以 dict 传入；**本模块不写文件、不发 HTTP**——所有副作用（子进程、
停止检查、报告落盘/归档）都通过注入的 callable 完成；无模块级可变全局状态。

站间触发机制：不是消息总线，而是"runner 返回（= 子进程退出）+
同一函数里的下一条语句"——状态机的 for 循环体天然就是触发器。
"""

from __future__ import annotations

import time
from datetime import datetime

# ---- patrol_plan_template.yaml schema 默认值（T1 的 plan.py 已合并，这里兜底） ----
NAV_TOOL = "navigate_to_waypoint"
START_WAYPOINT = "start"

DEFAULT_NAV_RETRIES = 1
DEFAULT_STATION_RETRIES = 1
DEFAULT_ON_STATION_EXHAUSTED = "skip"
DEFAULT_VERIFY_LOCALIZATION_FIRST = True
DEFAULT_NAV_TIMEOUT_S = 700.0
DEFAULT_STATION_TIMEOUT_S = 960.0
DEFAULT_STATION_MAX_S = 1800.0
DEFAULT_NAV_TRANSIENT_CHECK = True
DEFAULT_NAV_RECOVER_WAIT_S = 120.0

#: 导航失败终态集（与 nav skill main 的 TERMINAL_FAILURES 一致——
#: adora-nano-navigation main 轮询 8769 时按这个集合判失败）。
#: 可靠性调整：失败终态可能是瞬态（BLOCKED 后 supervisor 重规划回
#: RUNNING），dora-nav --wait 已加 500ms 稳定确认；bridge 轮询路径（nav skill
#: main）没有该确认，patrol 在消费其结果时自己补（_nav_failure_verdict）。
NAV_TERMINAL_STATES = ("BLOCKED", "TIMEOUT", "LOCALIZATION_LOST", "CANCELLED",
                       "WAIT_TIMEOUT", "POSE_TIMEOUT", "FAILED")
#: 终态稳定确认的两次采样间隔（≈ 500ms 策略，含轮询往返余量）
NAV_CONFIRM_INTERVAL_S = 0.6
NAV_RETRY_WAIT_S = 2.0
RETRYABLE_NAV_STATES = frozenset({"BLOCKED", "TIMEOUT"})

# _nav_failure_verdict 的裁决结果
VERDICT_GENUINE = "genuine"      # 真失败：走现有重试/ABORT 路径
VERDICT_RECOVERED = "recovered"  # 瞬态后当前 goal 自己 REACHED：算导航成功
VERDICT_STOPPED = "stopped"      # 确认/恢复等待期间收到停止请求

# 站点状态
PENDING = "PENDING"
SUCCEEDED = "SUCCEEDED"
SKIPPED = "SKIPPED"
ABORTED = "ABORTED"
TIMEOUT = "TIMEOUT"
FAILED = "FAILED"  # 中间态：重试耗尽的那一站；按策略转 SKIPPED 或 ABORTED

# 总状态
OVERALL_ALL_DONE = "ALL_DONE"
OVERALL_PARTIAL = "PARTIAL"
OVERALL_ABORTED = "ABORTED"

REASON_STOPPED = "stopped_by_user"
REASON_LOCALIZATION = "localization_not_initialized"
REASON_NAV_STATUS = "nav_status_unavailable"


# --------------------------------------------------------------------------
# 小工具（全部纯函数）
# --------------------------------------------------------------------------

def _monotonic() -> float:
    """单调时钟（单测可 monkeypatch 本函数注入假时钟）。"""
    return time.monotonic()


def _elapsed(t0: float) -> float:
    value = _monotonic() - float(t0)
    return value if value > 0 else 0.0


def _now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _as_dict(value) -> dict:
    return value if isinstance(value, dict) else {}


def _as_float(value, default=None):
    if isinstance(value, bool):  # 防配置笔误 `timeout_s: true` → 1.0
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _as_int(value, default=None):
    if isinstance(value, bool):
        return default
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def _as_bool(value, default: bool = False) -> bool:
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        text = value.strip().lower()
        if text in ("true", "yes", "on", "1"):
            return True
        if text in ("false", "no", "off", "0", ""):
            return False
    return default


def _positive(value, default: float) -> float:
    if value is None or value <= 0:
        return float(default)
    return float(value)


def _clamp_index(value, count: int) -> int:
    return max(0, min(_as_int(value, 0), int(count)))


def _stopped(stop_check) -> bool:
    """检查点统一入口：无 stop_check 视为永不停止。"""
    if stop_check is None:
        return False
    return bool(stop_check())


# --------------------------------------------------------------------------
# plan 取值（容错：plan.py 校验过的正常路径走第一分支，异常配置不抛异常）
# --------------------------------------------------------------------------

def _policy(plan: dict) -> dict:
    return _as_dict(_as_dict(plan).get("failure_policy"))


def _timeouts(plan: dict) -> dict:
    return _as_dict(_as_dict(plan).get("timeouts"))


def _tool_main(plan: dict, tool) -> "str | None":
    """工具名 → skill main 路径（tools 段支持 {main: ...} 或直接字符串）。"""
    if not tool:
        return None
    entry = _as_dict(_as_dict(plan).get("tools")).get(tool)
    if isinstance(entry, str):
        return entry or None
    if isinstance(entry, dict):
        main = entry.get("main")
        return str(main) if main else None
    return None


def _nav_timeout_s(plan: dict) -> float:
    return _positive(_as_float(_timeouts(plan).get("navigate_s"), None),
                     DEFAULT_NAV_TIMEOUT_S)


def _nav_recover_wait_s(plan: dict) -> float:
    return _positive(_as_float(_timeouts(plan).get("nav_recover_wait_s"), None),
                     DEFAULT_NAV_RECOVER_WAIT_S)


def _nav_transient_check(plan: dict) -> bool:
    return _as_bool(_policy(plan).get("nav_transient_check"),
                    DEFAULT_NAV_TRANSIENT_CHECK)


def _station_timeout_s(plan: dict, spec: dict) -> float:
    """站点任务超时：st.timeout_s > timeouts.station_default_s，再被 station_max_s 夹取。"""
    timeouts = _timeouts(plan)
    value = _as_float(spec.get("timeout_s"), None)
    if value is None or value <= 0:
        value = _positive(_as_float(timeouts.get("station_default_s"), None),
                          DEFAULT_STATION_TIMEOUT_S)
    cap = _as_float(timeouts.get("station_max_s"), None)
    if cap is not None and cap > 0:
        value = min(value, float(cap))
    return float(value)


# --------------------------------------------------------------------------
# runner 结果 duck-typing（不 import runner 模块）
# --------------------------------------------------------------------------

class _RunnerError:
    """runner 自身抛异常时的兜底结果（与 runner.Result 同构）。"""

    __slots__ = ("ok", "envelope", "timed_out")

    def __init__(self, error) -> None:
        self.ok = False
        self.timed_out = False
        self.envelope = {
            "output": "runner_error: {}".format(error),
            "success": False,
            "detail": {"state": "RUNNER_ERROR", "error": str(error)},
        }


def _call(runner, main_path, tool, params, timeout_s):
    """调用注入的 runner；runner 崩溃按"该次调用失败"记账，不让巡逻整体炸掉。"""
    try:
        return runner(main_path, tool, params, timeout_s)
    except Exception as exc:  # noqa: BLE001 —— 长跑巡逻必须容错
        return _RunnerError(exc)


def _call_with_retries(runner, main_path, tool, params, timeout_s, retries):
    """失败重试 ≤retries（总尝试次数 = 1 + retries），返回 (最后一次结果, 尝试次数)。"""
    result = None
    attempts = 0
    for _ in range(1 + max(0, int(retries))):
        attempts += 1
        result = _call(runner, main_path, tool, params, timeout_s)
        if _ok(result):
            break
    return result, attempts


def _call_nav(runner, main_path, tool, params, timeout_s, retries,
              nav_status_fn, sleep_fn, wait_s, stop_check, transient_check):
    """导航专用调用（09-18 适配）：**失败先过瞬态裁决，再决定是否消耗重试**。

    与 _call_with_retries 的差别：普通重试循环拿到失败立刻重试——瞬态失败会白白
    消耗重试配额；这里每次失败先问 _nav_failure_verdict：
      - recovered → 立即返回（不消耗剩余重试），info={"recovered": True, ...}
      - stopped   → 立即返回，info={"stopped": True}
      - genuine   → 照常进入下一轮重试（最后一次的裁决取证进 info["verdict"]）
    返回 (result, attempts, info)。超时结果与开关关闭时跳过裁决（现行为）。
    """
    result = None
    attempts = 0
    verdict_extras = None
    max_attempts = 1 + max(0, int(retries))
    for _ in range(max_attempts):
        attempts += 1
        result = _call(runner, main_path, tool, params, timeout_s)
        if _ok(result):
            break
        if not _timed_out(result) and transient_check:
            verdict, extras = _nav_failure_verdict(
                result, nav_status_fn, sleep_fn, wait_s, stop_check)
            if verdict == VERDICT_RECOVERED:
                return result, attempts, {"recovered": True, "recovery": extras}
            if verdict == VERDICT_STOPPED:
                return result, attempts, {"stopped": True}
            verdict_extras = extras
        # Only a stable obstacle or navigation timeout may be retried.  A lost
        # pose, unsafe saved goal, failed bridge, or killed runner has no safe
        # autonomous retry path.
        if _timed_out(result) or _result_state(result) not in RETRYABLE_NAV_STATES:
            break
        if attempts < max_attempts:
            if _stopped(stop_check):
                return result, attempts, {"stopped": True}
            sleep_fn(NAV_RETRY_WAIT_S)
    info = {}
    if verdict_extras is not None and not _ok(result):
        info["verdict"] = verdict_extras
    return result, attempts, info


def _ok(result) -> bool:
    return bool(getattr(result, "ok", False))


def _timed_out(result) -> bool:
    return bool(getattr(result, "timed_out", False))


def _envelope(result) -> dict:
    return _as_dict(getattr(result, "envelope", None))


def _envelope_detail(result) -> dict:
    return _as_dict(_envelope(result).get("detail"))


def _result_state(result) -> str:
    """终态名：detail.state > envelope.state > TIMEOUT / UNKNOWN。"""
    if _timed_out(result):
        return "TIMEOUT"
    env = _envelope(result)
    state = _envelope_detail(result).get("state") or env.get("state")
    return str(state) if state else "UNKNOWN"


def _failure_reason(result) -> str:
    """失败原因摘要（detail.state / detail.error 优先，回落到 output 首行）。"""
    if _timed_out(result):
        return "timeout"
    env = _envelope(result)
    detail = _envelope_detail(result)
    state = detail.get("state") or env.get("state")
    error = detail.get("error") or env.get("error")
    if state and error:
        return "{}: {}".format(state, error)
    if state:
        return str(state)
    if error:
        return str(error)
    output = env.get("output")
    if output:
        text = " ".join(str(output).split())
        return text[:200] if len(text) > 200 else text
    return "unknown_failure"


def _snapshot(nav_status_fn):
    """定位快照：返回 (snapshot, error)，error 非 None 表示快照不可用。"""
    try:
        snap = nav_status_fn()
    except Exception as exc:  # noqa: BLE001
        return None, "{}: {}".format(type(exc).__name__, exc)
    if not isinstance(snap, dict):
        return None, "unexpected nav status type: {}".format(type(snap).__name__)
    return snap, None


def _is_nav_terminal(state) -> bool:
    return bool(state) and str(state) in NAV_TERMINAL_STATES


def _nav_goal_info(result) -> "tuple":
    """nav skill 失败 envelope → (state, goal_id)。detail = 导航快照
    （data.navigation，含 state/goal_id）；取不出返回 (None, None)。"""
    detail = _envelope_detail(result)
    state = detail.get("state")
    goal_id = detail.get("goal_id")
    return ((str(state) if state else None),
            (str(goal_id) if goal_id else None))


def _nav_failure_verdict(result, nav_status_fn, sleep_fn, wait_s, stop_check):
    """导航失败瞬时性裁决（09-18 导航可靠性调整适配）。

    nav skill main 走 bridge 轮询路径，第一个失败终态快照即返回 success=false；
    但失败终态可能是瞬态（BLOCKED→重规划→RUNNING）。本函数补两层：

    1. **稳定确认**：同一终态 + 同一 goal_id 连采两次（间隔 0.6s）才算真失败；
    2. **恢复等待**：任一采样已非终态 → 瞬态 → 轮询等**当前 goal 自己**出终态
       （上限 wait_s；不重发目标、不打断运动）：
       REACHED → recovered（算导航成功）；稳定终态 → genuine；goal 被换 →
       genuine（不认领别人的终态）；超时/读不到 → genuine。

    一切兜底都收敛到 genuine = 现行为（保守：确认不了就不确认，绝不把失败说成成功）。
    返回 (verdict, extras)：verdict ∈ VERDICT_*，extras 为取证字典（进报告）。
    """
    if nav_status_fn is None:
        return VERDICT_GENUINE, {"skipped": "no_status_fn"}
    state, goal_id = _nav_goal_info(result)
    if not _is_nav_terminal(state) or not goal_id:
        return VERDICT_GENUINE, {"skipped": "no_terminal_state"}

    # 1) 稳定确认：两次采样（间隔 NAV_CONFIRM_INTERVAL_S）都是同终态同 goal 才是真失败
    for attempt in range(2):
        snap, error = _snapshot(nav_status_fn)
        if error is not None:
            return VERDICT_GENUINE, {"confirm_error": error}
        if snap.get("state") != state or snap.get("goal_id") != goal_id:
            break  # 终态没站稳（已变 RUNNING / REACHED / 换了 goal）→ 进恢复等待
        if _stopped(stop_check):
            return VERDICT_STOPPED, {}
        if attempt == 0:
            sleep_fn(NAV_CONFIRM_INTERVAL_S)
    else:
        return VERDICT_GENUINE, {"confirmed_stable": state}

    # 2) 恢复等待：当前 goal 自己出终态（期间不再调 runner、不再碰 stop 之外的东西）
    t0 = _monotonic()
    while True:
        if _stopped(stop_check):
            return VERDICT_STOPPED, {}
        snap, error = _snapshot(nav_status_fn)
        if error is not None:
            return VERDICT_GENUINE, {"recover_error": error}
        current_goal = snap.get("goal_id")
        if current_goal != goal_id:
            return VERDICT_GENUINE, {"goal_changed": current_goal}
        current_state = snap.get("state")
        if current_state == "REACHED":
            return VERDICT_RECOVERED, {"state": "REACHED"}
        if _is_nav_terminal(current_state):
            return VERDICT_GENUINE, {"recovered_terminal": current_state}
        if _elapsed(t0) >= wait_s:
            return VERDICT_GENUINE, {
                "recover_wait_exhausted": round(_elapsed(t0), 3)}
        sleep_fn(NAV_CONFIRM_INTERVAL_S)


# --------------------------------------------------------------------------
# 报告与记录
# --------------------------------------------------------------------------

def _new_record(idx: int, spec: dict) -> dict:
    """站点记录占位（初始 PENDING；started_at 在该站真正开始时写入）。"""
    return {
        "idx": idx,
        "station": spec.get("station") or "station{}".format(idx),
        "waypoint": spec.get("waypoint"),
        "tool": spec.get("tool"),
        "status": PENDING,
        "reason": None,
        "duration_s": None,
        "archived": [],
        "detail": {},
        "started_at": None,
    }


def _resolve_station(rec: dict, status: str, reason, duration_s: float, detail,
                     on_station_done, errors: list) -> None:
    """站点收尾：落记录 + 回调（无论成功/跳过/中止都回调，供上层增量落盘）。"""
    rec["status"] = status
    rec["reason"] = reason
    rec["duration_s"] = round(float(duration_s), 3)
    if detail is not None:
        rec["detail"] = detail
    if on_station_done is None:
        return
    idx = rec.get("idx")
    try:
        on_station_done(idx, rec)
    except Exception as exc:  # noqa: BLE001 —— 报告落盘失败不该中断巡逻
        errors.append({"idx": idx, "error": "{}: {}".format(type(exc).__name__, exc)})


def _compute_overall(records) -> str:
    """站点状态列表 → 总体结论（优先级 ABORTED > PARTIAL > ALL_DONE）。

    - 含 ABORTED → ABORTED（整场中止压过一切）
    - 含 SKIPPED/FAILED/TIMEOUT → PARTIAL（有站没成，但巡检走完了）
    - 全部 SUCCEEDED → ALL_DONE（空列表也是 ALL_DONE）
    - 其余（PENDING = 没跑的站：from_station 前缀 / 中止后未触及的站）→ PARTIAL：
      宁可保守，绝不把没跑完说成 ALL_DONE。

    规则与 T4 ``report.overall_from_stations`` 保持一致（同一份报告里不能出现
    "PENDING 行 + ALL_DONE 结论"的自相矛盾；本函数的结果会写进 report["overall"]，
    T4 渲染时只在 overall 缺失才补算）。
    """
    statuses = [rec.get("status") for rec in records]
    if ABORTED in statuses:
        return OVERALL_ABORTED
    if any(s in (SKIPPED, FAILED, TIMEOUT) for s in statuses):
        return OVERALL_PARTIAL
    if all(s == SUCCEEDED for s in statuses):
        return OVERALL_ALL_DONE
    return OVERALL_PARTIAL


def _finish(report: dict, overall: str, extras: dict, errors) -> "tuple[str, dict]":
    report["finished_at"] = _now_iso()
    report["overall"] = overall
    if errors:
        extras["callback_errors"] = list(errors)
    return overall, report


# --------------------------------------------------------------------------
# 主循环（逐行落地）
# --------------------------------------------------------------------------

def _between_stations(stop_check, records, idx: int, extras: dict,
                      on_station_done, errors: list) -> bool:
    """检查点 ③：站间。

    返回 True 表示巡逻必须中止。停止请求落在"最后一站之后"时同样返回 True——
    stop 之后不得再发任何运动命令，return_to_start 也必须放弃。
    """
    if not _stopped(stop_check):
        return False
    extras["stopped_by_user"] = True
    nxt = idx + 1
    if 0 <= nxt < len(records) and records[nxt]["status"] == PENDING:
        _resolve_station(records[nxt], ABORTED, REASON_STOPPED, 0.0,
                         {"patrol": {"stop_check": "between_stations"}},
                         on_station_done, errors)
    return True


def run_patrol(plan: dict, runner, from_station: int = 0, dry_run: bool = False,
               stop_check=None, on_station_done=None,
               nav_status_fn=None, sleep_fn=None) -> "tuple[str, dict]":
    """执行整轮巡逻，返回 (overall, report_dict)。

    overall ∈ {"ALL_DONE", "PARTIAL", "ABORTED"}；report 含
    started_at/finished_at/overall/stations[]/extras。
    sleep_fn 缺省 time.sleep（单测注入假时钟推进）；nav_status_fn 见接口约定。
    """
    plan = _as_dict(plan)
    raw_stations = plan.get("stations")
    if not isinstance(raw_stations, list):
        raw_stations = []
    specs = [_as_dict(s) for s in raw_stations]
    records = [_new_record(i, spec) for i, spec in enumerate(specs)]

    extras: dict = {"from_station": 0, "dry_run": bool(dry_run)}
    report = {
        "started_at": _now_iso(),
        "finished_at": None,
        "overall": None,
        "stations": records,
        "extras": extras,
    }
    errors: list = []

    start = _clamp_index(from_station, len(specs))
    extras["from_station"] = start

    # A reviewed plan can be dry-run while physical calibration is unfinished.
    # A real patrol must not leave start with unresolved arm carry/press geometry.
    if start < len(specs) and not dry_run and plan.get("mission_ready") is False:
        _resolve_station(records[start], ABORTED, "mission_calibration_unverified", 0.0,
                         {"patrol": {"mission_ready": False}},
                         on_station_done, errors)
        return _finish(report, OVERALL_ABORTED, extras, errors)

    policy = _policy(plan)
    nav_timeout_s = _nav_timeout_s(plan)
    nav_retries = max(0, _as_int(policy.get("nav_retries"), DEFAULT_NAV_RETRIES) or 0)
    default_retries = max(0, _as_int(policy.get("station_retries_default"),
                                     DEFAULT_STATION_RETRIES) or 0)
    exhausted = str(policy.get("on_station_exhausted")
                    or DEFAULT_ON_STATION_EXHAUSTED).strip().lower()
    if sleep_fn is None:
        sleep_fn = time.sleep
    transient_check = _nav_transient_check(plan)
    recover_wait_s = _nav_recover_wait_s(plan)

    # ---- 定位检查（：定位未初始化 / 快照不可用 → 直接 ABORT，不盲跑）----
    if (start < len(specs) and nav_status_fn is not None
            and _as_bool(policy.get("verify_localization_first"),
                         DEFAULT_VERIFY_LOCALIZATION_FIRST)):
        snap, error = _snapshot(nav_status_fn)
        if error is not None:
            extras["localization_score"] = None
            extras["nav_status_error"] = error
            _resolve_station(records[start], ABORTED, REASON_NAV_STATUS, 0.0,
                             {"patrol": {"nav_status_error": error}},
                             on_station_done, errors)
            return _finish(report, OVERALL_ABORTED, extras, errors)
        score = _as_float(snap.get("localization_score"), None)
        extras["localization_score"] = score
        if score is not None and score <= 0:
            _resolve_station(records[start], ABORTED, REASON_LOCALIZATION, 0.0,
                             {"patrol": {"localization_score": score}},
                             on_station_done, errors)
            return _finish(report, OVERALL_ABORTED, extras, errors)

    last_waypoint = None
    for idx in range(start, len(specs)):
        spec = specs[idx]
        rec = records[idx]

        # 检查点 ①：站前（stop 文件 → 不再发任何运动命令）
        if _stopped(stop_check):
            extras["stopped_by_user"] = True
            _resolve_station(rec, ABORTED, REASON_STOPPED, 0.0,
                             {"patrol": {"stop_check": "before_station"}},
                             on_station_done, errors)
            return _finish(report, OVERALL_ABORTED, extras, errors)

        rec["started_at"] = _now_iso()
        t0 = _monotonic()

        # A known-unready station (for example the valve press after the pipe
        # contact) is skipped before issuing either a navigation or arm goal.
        if spec.get("enabled") is False and not dry_run:
            _resolve_station(rec, SKIPPED, "disabled_in_plan", 0.0,
                             {"patrol": {"task_skipped_without_motion": True}},
                             on_station_done, errors)
            if _between_stations(stop_check, records, idx, extras,
                                 on_station_done, errors):
                return _finish(report, OVERALL_ABORTED, extras, errors)
            continue

        # Do not navigate to a dependent station after its prerequisite failed.
        required = spec.get("requires_successful_station")
        if required and not dry_run:
            prior = next((item for item in records[:idx]
                          if item.get("station") == required), None)
            if prior is None or prior.get("status") != SUCCEEDED:
                _resolve_station(rec, SKIPPED,
                                 "dependency_not_succeeded:" + str(required), 0.0,
                                 {"patrol": {"task_skipped_without_motion": True}},
                                 on_station_done, errors)
                if _between_stations(stop_check, records, idx, extras,
                                     on_station_done, errors):
                    return _finish(report, OVERALL_ABORTED, extras, errors)
                continue

        # Conditional recovery station: if the first task already succeeded,
        # count this optional station as satisfied without issuing a new goal.
        # Otherwise run it normally (for point2 this is the closer tablet view).
        conditional = spec.get("run_if_station_not_succeeded")
        if conditional and not dry_run:
            prior = next((item for item in records[:idx]
                          if item.get("station") == conditional), None)
            if prior is not None and prior.get("status") == SUCCEEDED:
                _resolve_station(
                    rec, SUCCEEDED,
                    "not_needed_prior_succeeded:" + str(conditional), 0.0,
                    {"patrol": {"conditional_station_skipped": True}},
                    on_station_done, errors)
                if _between_stations(stop_check, records, idx, extras,
                                     on_station_done, errors):
                    return _finish(report, OVERALL_ABORTED, extras, errors)
                continue

        # ---- dry_run：不调用 runner，只跑报告/归档链（闸门 1）----
        if dry_run:
            _resolve_station(rec, SUCCEEDED, "dry_run", 0.0,
                             {"patrol": {"dry_run": True}}, on_station_done, errors)
            if _between_stations(stop_check, records, idx, extras,
                                 on_station_done, errors):
                return _finish(report, OVERALL_ABORTED, extras, errors)
            continue

        # ---- 导航段：失败重试 ≤nav_retries，耗尽后按站点策略处理 ----
        waypoint = rec["waypoint"]
        nav_main = _tool_main(plan, NAV_TOOL)
        if nav_main is None or waypoint is None:
            reason = ("invalid_config:tool_not_mapped:" + NAV_TOOL
                      if nav_main is None else "invalid_config:missing_waypoint")
            _resolve_station(rec, ABORTED, reason, _elapsed(t0),
                             {"patrol": {"config_error": reason}},
                             on_station_done, errors)
            return _finish(report, OVERALL_ABORTED, extras, errors)

        nav_result, nav_attempts, nav_info = _call_nav(
            runner, nav_main, NAV_TOOL, {"waypoint": waypoint},
            nav_timeout_s, nav_retries,
            nav_status_fn, sleep_fn, recover_wait_s, stop_check, transient_check)
        nav_summary = {
            "ok": _ok(nav_result),
            "state": _result_state(nav_result),
            "timed_out": _timed_out(nav_result),
            "attempts": nav_attempts,
            "duration_s": _elapsed(t0),
        }
        if nav_info.get("recovered"):
            nav_summary["ok"] = True
            nav_summary["recovered"] = True
            nav_summary["recovery"] = nav_info["recovery"]
        elif nav_info.get("verdict"):
            nav_summary["verdict"] = nav_info["verdict"]
        if nav_info.get("stopped"):
            extras["stopped_by_user"] = True
            detail = dict(_envelope_detail(nav_result))
            detail["patrol"] = {"nav": nav_summary,
                                "stop_check": "nav_recovery"}
            _resolve_station(rec, ABORTED, REASON_STOPPED, _elapsed(t0),
                             detail, on_station_done, errors)
            return _finish(report, OVERALL_ABORTED, extras, errors)
        if not nav_summary["ok"]:
            detail = dict(_envelope_detail(nav_result))
            detail["patrol"] = {"nav": nav_summary}
            nav_reason = "nav_failed:{}".format(nav_summary["state"])
            if str(spec.get("on_nav_failure") or "abort").lower() == "skip":
                _resolve_station(rec, SKIPPED, nav_reason,
                                 _elapsed(t0), detail, on_station_done, errors)
                if _between_stations(stop_check, records, idx, extras,
                                     on_station_done, errors):
                    return _finish(report, OVERALL_ABORTED, extras, errors)
                continue
            _resolve_station(rec, ABORTED, nav_reason, _elapsed(t0), detail,
                             on_station_done, errors)
            return _finish(report, OVERALL_ABORTED, extras, errors)
        last_waypoint = waypoint

        # Navigation-only station: reach the saved pose, pause briefly, and
        # continue without starting a camera, VLM, or arm dataflow.
        if spec.get("task_enabled") is False:
            pause_s = max(0.0, _as_float(spec.get("pause_s"), 0.0) or 0.0)
            if pause_s:
                sleep_fn(pause_s)
            detail = {"patrol": {"nav": nav_summary,
                                  "task_skipped": "navigation_only",
                                  "pause_s": pause_s}}
            _resolve_station(rec, SUCCEEDED, "navigation_only", _elapsed(t0),
                             detail, on_station_done, errors)
            if _between_stations(stop_check, records, idx, extras,
                                 on_station_done, errors):
                return _finish(report, OVERALL_ABORTED, extras, errors)
            continue

        # ---- 点位任务段 ----
        tool = rec["tool"]
        task_main = _tool_main(plan, tool)
        if task_main is None:
            reason = "invalid_config:tool_not_mapped:{}".format(tool)
            _resolve_station(rec, ABORTED, reason, _elapsed(t0),
                             {"patrol": {"config_error": reason}},
                             on_station_done, errors)
            return _finish(report, OVERALL_ABORTED, extras, errors)

        params = spec.get("params")
        if params is None:
            params = {}  # 空参数 → 原样传 {}
        task_timeout_s = _station_timeout_s(plan, spec)
        retries = max(0, _as_int(spec.get("retries"), default_retries) or 0)
        abort_on_exhausted = str(spec.get("on_failure") or exhausted).lower() == "abort"

        task_result = None
        task_attempts = 0
        stopped_before_attempt = False
        for _ in range(1 + retries):
            # 检查点 ②：每次任务尝试前（含重试前）
            if _stopped(stop_check):
                stopped_before_attempt = True
                break
            task_attempts += 1
            task_result = _call(runner, task_main, tool, params, task_timeout_s)
            if _ok(task_result) or _timed_out(task_result):
                break  # 超时不重试（：记 TIMEOUT，按 exhausted 策略）

        detail = dict(_envelope_detail(task_result)) if task_result is not None else {}
        detail["patrol"] = {
            "nav": nav_summary,
            "task_attempts": task_attempts,
            "task_state": _result_state(task_result) if task_result is not None else None,
            "timed_out": _timed_out(task_result),
        }

        if stopped_before_attempt:
            extras["stopped_by_user"] = True
            detail["patrol"]["stop_check"] = "before_attempt"
            _resolve_station(rec, ABORTED, REASON_STOPPED, _elapsed(t0), detail,
                             on_station_done, errors)
            return _finish(report, OVERALL_ABORTED, extras, errors)

        if _ok(task_result):
            _resolve_station(rec, SUCCEEDED, None, _elapsed(t0), detail,
                             on_station_done, errors)
        elif _timed_out(task_result):
            # 超时：报告记录 TIMEOUT + 耗时；abort 策略只影响是否继续
            _resolve_station(rec, TIMEOUT, "timeout", _elapsed(t0), detail,
                             on_station_done, errors)
            if abort_on_exhausted:
                return _finish(report, OVERALL_ABORTED, extras, errors)
        else:
            reason = _failure_reason(task_result)
            if abort_on_exhausted:
                # FAILED → ABORTED 语义：status=ABORTED，reason 保留原始失败原因
                _resolve_station(rec, ABORTED, reason, _elapsed(t0), detail,
                                 on_station_done, errors)
                return _finish(report, OVERALL_ABORTED, extras, errors)
            _resolve_station(rec, SKIPPED, reason, _elapsed(t0), detail,
                             on_station_done, errors)

        # 检查点 ③：站间
        if _between_stations(stop_check, records, idx, extras, on_station_done, errors):
            return _finish(report, OVERALL_ABORTED, extras, errors)

    # ---- 收尾：返回起点（；失败只记 extras，不影响 overall）----
    overall = _compute_overall(records)
    if overall == OVERALL_ABORTED:
        extras["return_to_start"] = {"skipped": "aborted"}
    elif not _as_bool(plan.get("return_to_start"), True):
        extras["return_to_start"] = {"skipped": "disabled"}
    elif dry_run:
        extras["return_to_start"] = {"skipped": "dry_run"}
    elif last_waypoint is None:
        extras["return_to_start"] = {"skipped": "no_station_executed"}
    elif last_waypoint == START_WAYPOINT:
        extras["return_to_start"] = {"skipped": "already_at_start"}
    else:
        rt_main = _tool_main(plan, NAV_TOOL)
        if rt_main is None:
            extras["return_to_start"] = {
                "ok": False,
                "waypoint": START_WAYPOINT,
                "reason": "invalid_config:tool_not_mapped:" + NAV_TOOL,
            }
        else:
            rt0 = _monotonic()
            # 返航与普通站点使用同一套瞬态失败确认和
            # BLOCKED/TIMEOUT 重试，避免第一次临时障碍就放弃 start。
            result, rt_attempts, rt_info = _call_nav(
                runner, rt_main, NAV_TOOL, {"waypoint": START_WAYPOINT},
                nav_timeout_s, nav_retries, nav_status_fn, sleep_fn,
                recover_wait_s, stop_check, transient_check)
            rt_extras = {
                "waypoint": START_WAYPOINT,
                "ok": _ok(result),
                "state": _result_state(result),
                "timed_out": _timed_out(result),
                "reason": None if _ok(result) else _failure_reason(result),
                "duration_s": _elapsed(rt0),
                "attempts": rt_attempts,
            }
            if rt_info.get("recovered"):
                rt_extras["ok"] = True
                rt_extras["recovered"] = True
                rt_extras["reason"] = None
                rt_extras["recovery"] = rt_info.get("recovery")
            elif rt_info.get("stopped"):
                extras["stopped_by_user"] = True
                rt_extras["stopped"] = True
            elif rt_info.get("verdict"):
                # genuine：回起点失败只记 extras，不覆盖前面已完成站点。
                rt_extras["verdict"] = rt_info["verdict"]
            extras["return_to_start"] = rt_extras

    return _finish(report, overall, extras, errors)
