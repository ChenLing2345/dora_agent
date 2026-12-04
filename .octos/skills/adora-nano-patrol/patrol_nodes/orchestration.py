"""patrol_nodes/orchestration.py —— dora 节点薄壳（本仓库唯一 import dora 的文件）。

设计依据：spec §3（架构）/ §5（主循环）/ §6（调用协议与交接）/ §8（失败矩阵）/ §10（安全）。

职责边界：本文件**只做装配**——读参数、加载计划、preflight、单实例锁、把真实依赖
（runner / stop_check / nav_status / 每站归档回调）接到 T3 状态机上，最后把终态写进
``/tmp/patrol_result.json`` 交给 main（spec §6 交接：main 只负责拉起 dataflow + 读文件 +
输出 envelope）。巡逻决策全在 ``state_machine.py``（纯逻辑），报告/归档全在 ``report.py``，
本文件不重复它们任何一条规则——**overall 直接用 run_patrol 的返回值，不再自己算**。

结构（本机没有 dora，单测不能崩）：纯函数全部放上面，Node 事件循环放最后的 ``main()``；
单测用 ``sys.modules["dora"] = <假模块>`` 让本文件 import 通过，然后只测上面的纯函数——
``main()`` 在 20T 由 dataflow 拉起，本地不测（spec §12：dora 相关只验证 import 与文件交接）。

生命周期（spec §3）：``main`` 收到第一个事件即跑一次巡逻——巡逻本身是阻塞长跑
（30-60 分钟），期间不消费 event（tick 只保活、不打断，跑完就 return，无需 drain）；
跑完写结果文件后正常退出 → 本节点退出 → keepalive 退出 → 数据流自拆
（valve 2026-09-11 真机验证机制，零 pkill）。

事件循环不发任何消息（不需要 ``node.send_output``）：站间触发靠"子进程退出 + 同一进程的
下一条语句"（spec §7），不经过 dora 消息总线。

⚠️ 交接给 T6 的两个约束（数据流 yaml / keepalive 侧）：
①keepalive 必须能以"本节点退出（输入关闭）"为退出条件；②keepalive 的看门狗超时必须
大于最长巡逻时长（建议 ≥3600s），否则数据流会在巡逻中途自拆。
"""

from __future__ import annotations

import json
import os
from datetime import datetime

import httpx

import dora  # noqa: F401 —— 唯一 import dora 的地方（本机测试用 sys.modules 假模块）
from dora import Node

from patrol_nodes import plan as plan_mod
from patrol_nodes import report as report_mod
from patrol_nodes import runner as runner_mod
from patrol_nodes import state_machine

__all__ = [
    "main", "run_once", "preflight", "preflight_reason", "check_bridge",
    "tool_main_available", "get_nav_status", "load_params", "build_abort_report",
    "build_result", "write_result_json", "make_station_callback",
    "referenced_tools", "clear_stop_file", "default_stop_check",
    "default_nav_status", "report_dir_of", "params_file_path",
    "result_file_path", "stop_file_path", "skill_dir", "plan_file_path",
    "nav_bridge_url", "arm_bridge_url",
    "NAV_BRIDGE_URL", "ARM_BRIDGE_URL", "NAV_STATUS_VERB",
]

# ------------------------------------------------------------------ 常量

#: 常驻导航数据流的 octos-spec-bridge（：8769 全程不重启——重启会丢定位）
NAV_BRIDGE_URL = "http://127.0.0.1:8769"
#: 机械臂 bridge（臂类 skill 各自会自拉起/自愈，preflight 只警告）
ARM_BRIDGE_URL = "http://127.0.0.1:8768"
#: 导航状态动词（POST，body ``{"args": {}}``，响应 ``data.navigation``）
#: 与 nav skill main 的 status_call 完全一致（/tmp/adora-nav .../skills/adora-nano-navigation/main）
NAV_STATUS_VERB = "vendor.adora.nano.navigation.get_status"

DEFAULT_PARAMS_FILE = "/tmp/patrol_params.json"
DEFAULT_RESULT_FILE = "/tmp/patrol_result.json"
DEFAULT_STOP_FILE = "/tmp/patrol_stop"
DEFAULT_PLAN_PATH = "dataflows/patrol_plan_template.yaml"

HTTP_TIMEOUT_S = 5.0       # get_status
HEALTHZ_TIMEOUT_S = 3.0    # 与 nav main 的 `curl -m 3 /healthz` 对齐

#: 单实例锁被占用时的结果 reason（/§10）
REASON_LOCKED = "patrol_already_running"


# ------------------------------------------------------------------ 路径（env 可覆盖）

def _env(name: str, default: str) -> str:
    return os.environ.get(name) or default


def nav_bridge_url() -> str:
    return _env("PATROL_NAV_BRIDGE_URL", NAV_BRIDGE_URL)


def arm_bridge_url() -> str:
    return _env("PATROL_ARM_BRIDGE_URL", ARM_BRIDGE_URL)


def params_file_path() -> str:
    """巡逻参数文件（main 写、orchestration 读，spec §6 交接）。"""
    return _env("PATROL_PARAMS_FILE", DEFAULT_PARAMS_FILE)


def result_file_path() -> str:
    """巡逻结果文件（orchestration 写、main 读，spec §6 交接）。"""
    return _env("PATROL_RESULT_FILE", DEFAULT_RESULT_FILE)


def stop_file_path() -> str:
    """软件停止标志（patrol_stop 写、站间检查读，spec §10）。"""
    return _env("PATROL_STOP_FILE", DEFAULT_STOP_FILE)


def skill_dir() -> str:
    """skill 根目录：本文件上两级（<skill_dir>/patrol_nodes/orchestration.py）。"""
    override = os.environ.get("PATROL_SKILL_DIR")
    if override:
        return override
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def plan_file_path() -> str:
    """巡逻计划：<skill_dir>/dataflows/patrol_plan_template.yaml（PATROL_PLAN_FILE 可显式覆盖）。"""
    return _env("PATROL_PLAN_FILE",
                os.path.join(skill_dir(), DEFAULT_PLAN_PATH))


def plan_source() -> tuple:
    """计划来源解析，返回 (kind, value)，kind ∈ {"file", "text"}。

    优先级：PATROL_PLAN_FILE（显式文件覆盖，调试用）
    > PATROL_PLAN_YAML（内嵌在 dataflow yaml 的计划文本，选手修改面）
    > dataflows/patrol_plan_template.yaml（默认文件，兜底参考）。
    """
    override = os.environ.get("PATROL_PLAN_FILE")
    if override:
        return ("file", override)
    text = os.environ.get("PATROL_PLAN_YAML")
    if text and text.strip():
        return ("text", text)
    return ("file", plan_file_path())


def report_dir_of(plan) -> str:
    """报告目录（plan.report.dir；plan.py 已校验非空，这里只做容错取值）。"""
    report = plan.get("report") if isinstance(plan, dict) else None
    directory = report.get("dir") if isinstance(report, dict) else None
    return str(directory) if isinstance(directory, str) and directory.strip() else ""


# ------------------------------------------------------------------ 小工具（纯函数）

def _now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _as_dict(value) -> dict:
    return value if isinstance(value, dict) else {}


def _as_bool(value, default: bool = False) -> bool:
    """与 state_machine._as_bool 同语义（私有函数不跨模块 import，这里保持独立）。"""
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


def _as_int(value, default: int = 0) -> int:
    """整数取值（bool 是 int 子类，必须排除——`from_station: true` 是配置笔误）。"""
    if isinstance(value, bool):
        return default
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def _as_float(value, default=None):
    if isinstance(value, bool):
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _default_log(message: str) -> None:
    """节点日志：直接进 stdout（dora 会归集），flush 保证长跑时能实时看到。"""
    print(message, flush=True)


def _problem(code: str, text: str) -> str:
    """问题条目：``<code>: <中文说明>``——code 进报告的 reason（机器读），说明给人看。"""
    return "{}: {}".format(code, text)


def _station_specs(plan) -> list:
    """plan.stations 里合法的站配置（plan.py 已校验过，这里只做容错）。"""
    stations = plan.get("stations") if isinstance(plan, dict) else None
    if not isinstance(stations, list):
        return []
    return [spec for spec in stations if isinstance(spec, dict)]


# ------------------------------------------------------------------ 参数读取

def load_params(path: str | None = None) -> dict:
    """读巡逻参数：参数文件 → ``PATROL_TASK_PARAMS`` 内联 JSON → 默认值。

    返回 ``{"from_station": int, "dry_run": bool, "source": "file|env|default",
    "error": str|None}``。**任何失败都不抛**（巡逻不该因为一个参数文件坏掉就崩），
    缺失即默认 ``from_station=0, dry_run=false``；``source``/``error`` 会进报告
    extras，现场一眼看出这次参数是从哪来的、有没有被静默回退。
    """
    path = path or params_file_path()
    meta = {"from_station": 0, "dry_run": False, "source": "default",
            "error": None}
    raw = None
    source = None
    error = None

    try:
        with open(path, encoding="utf-8") as fh:
            raw = json.load(fh)
        source = "file"
    except FileNotFoundError:
        error = "参数文件不存在: {}".format(path)
    except Exception as exc:  # noqa: BLE001 —— JSON 坏/权限/IO 都按"读不到"处理
        error = "参数文件读取失败: {}: {}".format(path, exc)

    if not isinstance(raw, dict):
        inline = (os.environ.get("PATROL_TASK_PARAMS") or "").strip()
        if inline:
            try:
                raw = json.loads(inline)
                source = "env"
                error = None
            except Exception as exc:  # noqa: BLE001
                error = "PATROL_TASK_PARAMS 不是合法 JSON: {}".format(exc)

    if not isinstance(raw, dict):
        meta["error"] = error
        return meta

    meta["from_station"] = max(0, _as_int(raw.get("from_station"), 0))
    meta["dry_run"] = _as_bool(raw.get("dry_run"), False)
    meta["source"] = source or "file"
    return meta


# ------------------------------------------------------------------ 桥与状态

def check_bridge(url: str, timeout: float = HEALTHZ_TIMEOUT_S,
                 http_get=None) -> bool:
    """``GET <url>/healthz``：**有 HTTP 响应即 True**（4xx/5xx 也算，坑 18 教训）。

    就绪探测只看"端口后面有没有人在应答"，不看状态码——`/healthz` 返回 404 说明
    bridge 活着只是路由不同，返回 500 说明进程在但内部有问题，两种情况都值得往下
    试（真正的可用性由后续工具调用/状态接口自己暴露）。连接拒绝、超时、DNS 失败
    才判 False。
    """
    get = http_get or httpx.get
    try:
        get(str(url).rstrip("/") + "/healthz", timeout=timeout)
    except Exception:  # noqa: BLE001 —— ConnectError/Timeout/DNS 一律"没起来"
        return False
    return True


def get_nav_status(nav_bridge_url: str = NAV_BRIDGE_URL,
                   timeout: float = HTTP_TIMEOUT_S, http_post=None) -> dict:
    """POST 8769 ``get_status`` → ``data.navigation`` 快照（含 localization_score）。

    协议（与 nav skill main 的 status_call 完全一致）：POST
    ``{url}/tools/vendor.adora.nano.navigation.get_status``，body ``{"args": {}}``，
    响应形如 ``{"ok": true, "code": ..., "msg": ..., "data": {"navigation": {...}}}``。

    任何异常（连接失败 / 非 2xx / JSON 坏 / 缺 ``data.navigation``）一律抛
    ``RuntimeError``——调用方 state_machine 会把它转成
    ``ABORTED(nav_status_unavailable)``（spec §8：定位状态读不到就不动，不盲跑）。
    """
    post = http_post or httpx.post
    url = str(nav_bridge_url).rstrip("/") + "/tools/" + NAV_STATUS_VERB
    try:
        resp = post(url, json={"args": {}}, timeout=timeout)
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError("导航状态接口不可用: {}: {}".format(url, exc)) from exc

    status = getattr(resp, "status_code", 200)
    if isinstance(status, int) and status >= 400:
        raise RuntimeError("导航状态接口返回 HTTP {}".format(status))
    try:
        body = resp.json()
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError("导航状态不是有效 JSON: {}".format(exc)) from exc
    navigation = _as_dict(body).get("data")
    navigation = _as_dict(navigation).get("navigation")
    if not isinstance(navigation, dict):
        raise RuntimeError("导航状态响应缺少 data.navigation")
    return navigation


# ------------------------------------------------------------------ preflight

def referenced_tools(plan) -> list:
    """巡逻真正会用到的工具：导航工具（每站的导航段都要）+ 各站 tool，去重保序。"""
    tools = [state_machine.NAV_TOOL]
    for spec in _station_specs(plan):
        tool = spec.get("tool")
        if isinstance(tool, str) and tool and tool not in tools:
            tools.append(tool)
    return tools


def tool_main_available(main_path: str) -> bool:
    """工具 main 的**静态**可用性检查：文件存在 + 可执行。

    只做静态检查、**绝不 spawn 它**——2026-09-17 20T 真机事故：旧实现用非法工具名
    冒烟调用各 skill main，但 valve/object/meter 的 main **没有工具分派**（argv 不检查，
    无条件跑任务本体），冒烟调用直接把阀门闭环拉起、机械臂进入任务流程。协议兼容性
    由各 skill 自己的契约测试与部署清单保证，preflight 的职责回到"路径对、能执行"。
    """
    return bool(main_path) and os.path.isfile(str(main_path)) \
        and os.access(str(main_path), os.X_OK)


def preflight(plan, nav_url: str = NAV_BRIDGE_URL, arm_url: str = ARM_BRIDGE_URL,
              *, http_get=None, smoke=None, nav_status=None, log=None) -> list:
    """启动前检查（spec §3/§4/§8），返回问题列表（空列表 = 全过，可以动作）。

    检查顺序**固定**：bridge → 定位 → 工具冒烟（不动作——只读状态、只调冒烟）：

    1. **8769 导航 bridge** 不可用 → 问题（导航是巡逻的腿，没它一步都走不了）；
       桥没起时跳过定位检查（POST 必然失败，报出来只是噪音），工具冒烟照做。
    2. **8768 臂 bridge** 不可用 → **只警告不进问题列表**（臂类 skill 自带自愈/自拉起，
       spec §8 失败矩阵明确不阻塞）。
    3. **定位分数**（failure_policy.verify_localization_first 为真时）：状态读不到或
       ``localization_score <= 0`` → 问题（定位未初始化就发运动命令 = 盲跑，spec §10）。
    4. **工具可用性**：每个被引用的工具（导航 + 各站 tool）的 main 必须存在且可执行，
       否则 → 问题（路径错/权限错，spec §4）。⚠️ 只做静态检查，**绝不 spawn**——
       臂类 skill 的 main 无工具分派，spawn 即真跑任务（2026-09-17 真机事故）。

    问题条目形如 ``<code>: <中文说明>``，code 取 ``preflight_reason`` 进报告 reason。
    注入点（http_get / smoke / nav_status / log）只为单测——默认全是真实实现；
    smoke 注入语义 = "工具 main 可用性检查"（tool_main_available）。
    """
    log = log or _default_log
    problems: list = []
    plan = plan if isinstance(plan, dict) else {}

    nav_ok = check_bridge(nav_url, http_get=http_get)
    if not nav_ok:
        problems.append(_problem("nav_bridge_unavailable",
                                 "导航Bridge不可用：{}".format(nav_url)))
    if not check_bridge(arm_url, http_get=http_get):
        log("[preflight] 警告：臂Bridge不可用（{}）——臂类 skill 会自拉起/自愈，"
            "不阻塞巡逻".format(arm_url))

    policy = _as_dict(plan.get("failure_policy"))
    if nav_ok and _as_bool(policy.get("verify_localization_first"), True):
        status_fn = nav_status or get_nav_status
        try:
            snapshot = status_fn(nav_url)
        except Exception as exc:  # noqa: BLE001
            problems.append(_problem("nav_status_unavailable",
                                     "导航状态不可用：{}".format(exc)))
        else:
            score = _as_float(_as_dict(snapshot).get("localization_score"), None)
            if score is None:
                problems.append(_problem(
                    "nav_status_unavailable",
                    "导航状态缺少 localization_score，无法确认定位"))
            elif score <= 0:
                problems.append(_problem(
                    "localization_not_initialized",
                    "定位未初始化（localization_score={}），先设初始位姿再巡检"
                    .format(score)))

    for tool in referenced_tools(plan):
        try:
            main = plan_mod.main_path(plan, tool)
        except plan_mod.PlanError as exc:
            problems.append(_problem("tool_not_mapped:" + tool, str(exc)))
            continue
        ok = bool(smoke(main)) if smoke is not None \
            else tool_main_available(main)
        if not ok:
            problems.append(_problem(
                "tool_unavailable:" + tool,
                "{} 的 main 不可用（{} 不存在或不可执行）".format(tool, main)))
    return problems


def preflight_reason(problems) -> str | None:
    """问题列表 → 报告 reason：取**第一条**问题的 code 前缀（顺序 = 检查顺序 = 优先级）。

    空列表返回 None。``"tool_unavailable:meter_detect: ..."`` 这类多段前缀只取第一段
    （``tool_unavailable``），保证 reason 是稳定可判等的短码而非长文本。
    """
    for problem in problems or []:
        code = str(problem).split(":", 1)[0].strip()
        if code:
            return code
    return None


# ------------------------------------------------------------------ 报告与结果文件

def _pending_record(idx: int, spec) -> dict:
    """未执行站的记录占位（键集与 state_machine 的 record 完全一致）。"""
    record = report_mod.build_station_record(spec, report_mod.STATUS_PENDING)
    record["idx"] = idx
    record["started_at"] = None
    return record


def build_abort_report(plan, reason, *, params=None, from_station: int = 0,
                       problems=None) -> dict:
    """preflight 未过 / 锁被占时的报告：本次要跑的第一站 ABORTED + reason，其余 PENDING。

    结构与 state_machine 的报告一致（started_at/finished_at/overall/stations/extras），
    write_report 与 main 都不需要区分报告来源。``extras`` 记参数来源与 preflight 问题
    清单，评委/现场一眼看出"为什么一步没走"。
    """
    specs = _station_specs(plan)
    records = [_pending_record(i, spec) for i, spec in enumerate(specs)]
    now = _now_iso()
    if records:
        start = max(0, min(_as_int(from_station, 0), len(records) - 1))
        record = records[start]
        record["status"] = report_mod.STATUS_ABORTED
        record["reason"] = str(reason)
        record["started_at"] = now
        record["detail"] = {"patrol": {
            "abort_reason": str(reason),
            "preflight_problems": list(problems or []),
        }}
    else:
        start = 0
    extras = {
        "from_station": start,
        "dry_run": _as_bool(_as_dict(params).get("dry_run"), False),
        "params": dict(_as_dict(params)),
        "abort_reason": str(reason),
        "preflight_problems": list(problems or []),
    }
    return {
        "started_at": now,
        "finished_at": now,
        "overall": state_machine.OVERALL_ABORTED,
        "stations": records,
        "extras": extras,
    }


def build_result(overall: str, report=None, error=None, reason=None) -> dict:
    """结果文件 dict（spec §6 交接）：``{"overall": ..., "report": {...}}``。

    - 正常/中止：``{"overall", "report"}``（+ 可选 ``reason`` 短码）
    - 兜底异常：``{"overall": "ABORTED", "error": "..."}``（没有可用报告）
    """
    result = {"overall": overall}
    if reason is not None:
        result["reason"] = reason
    if report is not None:
        result["report"] = report
    if error is not None:
        result["error"] = error
    return result


def write_result_json(result: dict, path: str | None = None) -> str:
    """把结果 dict 写进 ``/tmp/patrol_result.json``（main 读它出 envelope），返回路径。"""
    path = str(path or result_file_path())
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    return path


def _write_report_quiet(report, plan, log) -> str | None:
    """报告落盘（失败只警告——报告是可看性需求，绝不能反过来打断巡逻流程）。"""
    directory = report_dir_of(plan)
    if not directory:
        log("[patrol] 警告：plan.report.dir 为空，跳过报告落盘")
        return None
    try:
        return report_mod.write_report(report, directory)
    except Exception as exc:  # noqa: BLE001
        log("[patrol] 警告：报告落盘失败: {}".format(exc))
        return None


# ------------------------------------------------------------------ 每站回调（归档 + 增量落盘）

def _archive_spec(spec) -> list | None:
    """yaml 站配置的 archive 列表：None = 缺省（交给 report 按 tool 内置表处理）。"""
    if not isinstance(spec, dict):
        return None
    value = spec.get("archive")
    return list(value) if isinstance(value, list) else None


def make_station_callback(plan, *, params=None, from_station: int = 0,
                          dry_run: bool = False, report_dir: str | None = None,
                          archive_fn=None, log=None, started_at: str | None = None):
    """构造 on_station_done 回调：每站收尾 → 归档 → **增量落盘**（spec §5）。

    为什么回调里要"镜像"记录列表：run_patrol 只在**返回时**交出 report 对象，回调
    执行时拿不到它；但回调收到的 record 就是 ``report["stations"][idx]`` 本体（同一个
    dict，state_machine 的接口约定），所以这里按 idx 收下这些对象、再给没跑到的站补
    PENDING 占位，拼出一份**随时可查**的快照写盘。终态那次落盘由 run_once 用真正的
    report 完成（两次内容一致：跑完的站都是同一批对象）。

    归档失败只打印警告（report.archive_station 自己也不抛），绝不影响下一站；
    ``dry_run`` 下不归档（什么都没跑，复制上一轮遗留产物会假称是这轮产的），
    但仍增量落盘（闸门 1 要看到报告）。
    """
    log = log or _default_log
    specs = _station_specs(plan)
    directory = report_dir if report_dir is not None else report_dir_of(plan)
    archive = archive_fn or report_mod.archive_station
    started = started_at or _now_iso()
    mirror: dict = {}

    def on_station_done(idx, record) -> None:
        if isinstance(record, dict):
            mirror[idx] = record
        spec = specs[idx] if isinstance(idx, int) and 0 <= idx < len(specs) else {}
        if not dry_run:
            # dry_run 什么都没跑：归档上一轮遗留的产物会假称"这轮产的"，直接跳过
            try:
                archive(idx, spec, record, directory, _archive_spec(spec))
            except Exception as exc:  # noqa: BLE001
                log("[patrol] 警告：站 {} 归档异常（只警告，不中断巡逻）：{}"
                    .format(idx, exc))

        if not directory:
            return
        stations = [mirror.get(i) or _pending_record(i, spec_i)
                    for i, spec_i in enumerate(specs)]
        snapshot = {
            "started_at": started,
            "finished_at": _now_iso(),
            "overall": None,   # 让 report.overall_from_stations 按当前进度补算
            "stations": stations,
            "extras": {"from_station": from_station, "dry_run": bool(dry_run),
                       "params": dict(_as_dict(params)), "incremental": True},
        }
        try:
            report_mod.write_report(snapshot, directory)
        except Exception as exc:  # noqa: BLE001 —— 增量落盘失败不该中断巡逻
            log("[patrol] 警告：增量报告落盘失败: {}".format(exc))

    return on_station_done


# ------------------------------------------------------------------ 停止与锁

def clear_stop_file(path: str | None = None) -> bool:
    """清掉上一轮遗留的 stop 文件（不清的话新巡逻第一站就被自己劝停）。"""
    target = str(path or stop_file_path())
    try:
        os.remove(target)
    except OSError:
        return False
    return True


def default_stop_check() -> bool:
    """默认停止检查：stop 文件存在即停止（站间生效，绝不硬杀运动中进程，spec §10）。"""
    return os.path.exists(stop_file_path())


def default_nav_status() -> dict:
    """默认定位快照（state_machine 的 nav_status_fn）。"""
    return get_nav_status(nav_bridge_url())


# ------------------------------------------------------------------ 巡逻一次（装配）

def run_once(params=None, *, plan=None, runner=None, preflight_fn=None,
             acquire_lock=None, release_lock=None, stop_check=None,
             nav_status_fn=None, result_path=None, log=None) -> dict:
    """执行一次巡逻全流程，写结果文件并返回结果 dict（main 与单测共用入口）。

    顺序（spec §6/§14 阶段 3）：读参数 → 加载计划 → preflight → 单实例锁 →
    清 stop 文件 → run_patrol（每站归档 + 增量落盘）→ 终态报告 + 结果文件 →
    释放锁。**本函数不抛异常**（异常一律转 ``ABORTED`` 结果文件，节点不 panic）。

    所有外部依赖都可注入（默认取真实实现），因此本地用 fake runner / fake preflight
    就能把整条装配链跑通——单测不 import dora 也不碰硬件。
    """
    log = log or _default_log
    result_path = str(result_path or result_file_path())
    params = params if isinstance(params, dict) else load_params()
    from_station = max(0, _as_int(params.get("from_station"), 0))
    dry_run = _as_bool(params.get("dry_run"), False)

    # ---- 1) 计划：配置不可用 → 结果文件记 ABORTED（一行代码都不跑）----
    if plan is None:
        try:
            kind, src = plan_source()
            plan = (plan_mod.load_plan(src) if kind == "file"
                    else plan_mod.load_plan_text(src))
        except Exception as exc:  # noqa: BLE001 —— PlanError 及任何读盘异常
            return _finish_result(
                result_path,
                build_result("ABORTED", error="plan_invalid: {}".format(exc)),
                log, "计划加载失败")

    # ---- 2) preflight（bridge → 定位 → 工具冒烟；全过才动作）----
    checker = preflight_fn or preflight
    try:
        problems = list(checker(plan, nav_bridge_url(), arm_bridge_url(), log=log))
    except Exception as exc:  # noqa: BLE001 —— 检查器自己崩了按"没过"处理
        problems = [_problem("preflight_error",
                             "{}: {}".format(type(exc).__name__, exc))]
    if problems:
        reason = preflight_reason(problems) or "preflight_failed"
        report = build_abort_report(plan, reason, params=params,
                                    from_station=from_station, problems=problems)
        _write_report_quiet(report, plan, log)
        return _finish_result(
            result_path, build_result("ABORTED", report=report, reason=reason),
            log, "preflight 未通过（{}）".format("; ".join(problems)))

    # ---- 3) 单实例锁：防两个巡逻抢同一套硬件----
    acquire = acquire_lock or runner_mod.acquire_pid_lock
    release = release_lock or runner_mod.release_pid_lock
    try:
        locked = bool(acquire())
    except Exception:  # noqa: BLE001 —— 抢锁失败按"已被占用"处理（宁可拒绝启动）
        locked = False
    if not locked:
        report = build_abort_report(plan, REASON_LOCKED, params=params,
                                    from_station=from_station)
        _write_report_quiet(report, plan, log)
        return _finish_result(
            result_path, build_result("ABORTED", report=report, reason=REASON_LOCKED),
            log, "已有巡逻在跑，拒绝启动")

    # ---- 4) 巡逻本体（T3 状态机；站间触发靠子进程退出）----
    try:
        clear_stop_file()
        callback = make_station_callback(plan, params=params,
                                         from_station=from_station,
                                         dry_run=dry_run, log=log)
        overall, report = state_machine.run_patrol(
            plan,
            runner or runner_mod.run_skill_main,
            from_station=from_station,
            dry_run=dry_run,
            stop_check=stop_check or default_stop_check,
            on_station_done=callback,
            nav_status_fn=nav_status_fn or default_nav_status,
        )
        if not report.get("finished_at"):
            report["finished_at"] = _now_iso()
        extras = report.get("extras")
        if isinstance(extras, dict):
            extras["params"] = dict(params)   # 参数来源/回退情况进报告（可追溯）
        _write_report_quiet(report, plan, log)
        result = build_result(overall, report=report)
    except Exception as exc:  # noqa: BLE001 —— 巡逻任何意外都不 panic，留结果文件
        result = build_result("ABORTED",
                              error="{}: {}".format(type(exc).__name__, exc))
    finally:
        try:
            release()
        except Exception:  # noqa: BLE001 —— 释放锁失败不影响结果文件
            pass

    return _finish_result(result_path, result, log, "巡逻结束")


def _finish_result(path: str, result: dict, log, note: str) -> dict:
    """落结果文件 + 记一行日志，返回结果（结果文件写不进去也要有返回值）。"""
    try:
        write_result_json(result, path)
    except Exception as exc:  # noqa: BLE001 —— main 读不到会报超时，这里只留痕
        log("[patrol] 警告：结果文件写入失败（{}）: {}".format(path, exc))
    log("[patrol] {}: overall={}".format(note, result.get("overall")))
    return result


# ------------------------------------------------------------------ dora 节点入口（20T）

def main(node=None) -> None:
    """dora 节点入口：收到第一个事件即跑一次巡逻，跑完写结果文件并退出。

    事件循环只用于"起跑"与保活：巡逻本身是阻塞长跑（30-60 分钟），期间不消费
    event（tick 只保活不打断）；``STOP``（数据流被停）则直接退出、不启动巡逻。
    跑完正常 return → 本节点退出 → keepalive 退出 → 数据流自拆（零 pkill）。
    不发任何消息（``send_output`` 用不到，spec §7）。
    """
    node = node if node is not None else Node("patrol_orchestration")
    for event in node:
        if event["type"] == "STOP":
            return
        if event["type"] != "INPUT":
            continue
        try:
            run_once()   # 参数从 PATROL_PARAMS_FILE 读（dora run 不传父 env）
        except Exception as exc:  # noqa: BLE001 —— 最后一道兜底，绝不 panic
            try:
                write_result_json(build_result(
                    "ABORTED", error="{}: {}".format(type(exc).__name__, exc)))
            except Exception:  # noqa: BLE001
                pass
        return


if __name__ == "__main__":
    main()
