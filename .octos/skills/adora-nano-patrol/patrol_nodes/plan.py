"""巡逻计划加载与校验（纯逻辑，不 import dora）：yaml → 默认值合并 → 校验 → 补全的 plan dict。

配置/代码边界：站序、点位、工具、参数、重试、超时、工具→main 路径映射全部在
patrol_plan_template.yaml（模板带默认值）；本模块只有"加载 + 兜底 + 拒绝非法配置"三件事，不含执行逻辑。
点位坐标不在计划里——那在导航栈 waypoints.yaml（`dora-point save <点位名>` 生成）。

校验失败一律抛 PlanError，message 用中文并指明**第几站（1 起）/哪个字段**，改配置时
直接读 message 就知道改哪一行。load_plan 返回的 plan 已把缺省值补全到每站（timeout_s /
retries / params / archive 键必存在），下游直接读键，不必再兜底。

多机扩展（spec §16.5）：plan 顶层有 ``mode``（``single``=现行为/``cluster``=双机接替，
缺省 ``single``——**旧 yaml 没有 mode 段照常加载**）与 ``cluster`` 段（executors /
takeover_from_failed_station / machines）。mode=single 时 cluster 段内容整体忽略（不校验、
plan["cluster"] 为 {}）；mode=cluster 时才校验。``cluster_config(plan)`` 是给 executor 节点
的取配置入口（single → {}）。
"""
from __future__ import annotations

import yaml

__all__ = ["PlanError", "load_plan", "main_path", "cluster_config",
           "WAYPOINTS", "STATION_EXHAUSTED_POLICIES", "MODES",
           "DEFAULT_TOOLS", "DEFAULT_TIMEOUTS", "DEFAULT_FAILURE_POLICY",
           "DEFAULT_REPORT", "DEFAULT_MODE", "DEFAULT_CLUSTER"]

# nav skill 允许的点位枚举（adora-nano-navigation main: start/point1..point4）
WAYPOINTS = ("start", "point1", "point2", "point2_close", "point3", "point4")

# 站任务重试耗尽后的分流策略
STATION_EXHAUSTED_POLICIES = ("skip", "abort")

# 工具→skill main 默认映射（20T 部署路径；yaml 里同名工具覆盖该条，新工具名追加）
DEFAULT_TOOLS = {
    "navigate_to_waypoint": {
        "skill": "adora-nano-navigation",
        "main": "/home/HwHiAiUser/.octos/skills/adora-nano-navigation/main"},
    "valve_operate_loop": {
        "skill": "adora-nano-valve-operate",
        "main": "/home/HwHiAiUser/.octos/skills/adora-nano-valve-operate/main"},
    "object_operate_loop": {
        "skill": "adora-nano-object-operate",
        "main": "/home/HwHiAiUser/.octos/skills/adora-nano-object-operate/main"},
    "meter_detect": {
        "skill": "adora-nano-meter-detect",
        "main": "/home/HwHiAiUser/.octos/skills/adora-nano-meter-detect/main"},
}

DEFAULT_TIMEOUTS = {
    "navigate_s": 700,          # > nav skill 内部 660s 超时
    "station_default_s": 960,   # > valve 闭环 900s
    "station_max_s": 1800,      # 任何站任务的硬上限
    "nav_recover_wait_s": 120,  # 导航瞬态失败后等当前 goal 出终态的上限（适配）
}

DEFAULT_FAILURE_POLICY = {
    "nav_retries": 1,
    "station_retries_default": 0,
    "on_station_exhausted": "skip",
    "verify_localization_first": True,
    "nav_transient_check": True,  # 导航失败先做瞬态确认（终态稳定 0.6s 才算真失败）
}

DEFAULT_REPORT = {
    "dir": "/home/HwHiAiUser/Pictures/patrol_results",
    "archive_photos": True,
}

# 运行模式：single=单机现行为（dora run）；cluster=双机接替（dora start）
MODES = ("single", "cluster")
DEFAULT_MODE = "single"

#: cluster 段默认值（模板）：executors 顺序 = 优先级（A 主 B 备）
DEFAULT_CLUSTER = {
    "executors": ["A", "B"],
    "takeover_from_failed_station": True,
    "machines": {"A": "robot-a", "B": "robot-b"},
}


class PlanError(Exception):
    """巡逻计划不可用（文件缺失/YAML 损坏/字段非法）——preflight 阶段拒绝启动。"""


def load_plan(path: str) -> dict:
    """读 patrol_plan_template.yaml 文件，合并默认值并校验，返回补全后的 plan dict。"""
    raw = _read_yaml(path)
    return _load_raw(raw)


def load_plan_text(text: str) -> dict:
    """读内嵌在 dataflow yaml（PATROL_PLAN_YAML）里的计划文本，规则同文件版。

    plan 结构：{mode, cluster, tools, timeouts, failure_policy, report, stations,
    return_to_start}；stations[] 每项：{station, waypoint, tool, params, timeout_s,
    retries, archive}（archive 为 None 表示"用 tool 内置归档表"）。
    mode 缺省 "single"（老计划无该段照常加载）；mode=cluster 时 cluster 段校验后
    规范化，mode=single 时 cluster 段被忽略（plan["cluster"] = {}）。
    """
    try:
        raw = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        raise PlanError(f"内嵌计划 YAML 解析失败: {exc}")
    if raw is None:            # 空文本
        raw = {}
    if not isinstance(raw, dict):
        raise PlanError(f"内嵌计划必须是 YAML 映射（顶层为键值段），实际: "
                        f"{type(raw).__name__}")
    return _load_raw(raw)


def _load_raw(raw: dict) -> dict:
    """共享校验核心：raw dict → 默认值合并 + 校验 → 补全的 plan dict。"""
    mode = _validate_mode(raw.get("mode"))
    # 向后兼容硬要求：旧 yaml 没有 mode/cluster 段 → single + cluster 空（不校验段内容）
    cluster = _validate_cluster(raw.get("cluster")) if mode == "cluster" else {}
    tools = _validate_tools(_merge_tools(raw.get("tools")))
    timeouts = _validate_timeouts(
        _merge_section(raw.get("timeouts"), DEFAULT_TIMEOUTS, "timeouts"))
    policy = _validate_failure_policy(
        _merge_section(raw.get("failure_policy"), DEFAULT_FAILURE_POLICY,
                       "failure_policy"))
    report = _validate_report(
        _merge_section(raw.get("report"), DEFAULT_REPORT, "report"))
    stations = _validate_stations(raw.get("stations"), tools, timeouts, policy)
    return_to_start = _require_bool(
        raw.get("return_to_start", True), "return_to_start")
    mission_ready = _require_bool(
        raw.get("mission_ready", True), "mission_ready")

    return {
        "mode": mode,
        "cluster": cluster,
        "tools": tools,
        "timeouts": timeouts,
        "failure_policy": policy,
        "report": report,
        "stations": stations,
        "return_to_start": return_to_start,
        "mission_ready": mission_ready,
    }


def cluster_config(plan: dict) -> dict:
    """取多机配置（executor 节点用）：mode=cluster → 规范化 cluster 段；否则 {}。

    单机（mode 缺省/single）返回 {}——调用方据此"不参与接替"，与旧行为一致。
    plan["cluster"] 已由 load_plan 校验过，这里再走一次同样的校验做兜底（手工构造的
    plan、或只写了半个 cluster 段的 plan 也能拿到补全默认值的结果，非法则 PlanError）。
    """
    if not isinstance(plan, dict):
        return {}
    mode = plan.get("mode")
    mode = mode.strip().lower() if isinstance(mode, str) else DEFAULT_MODE
    if mode != "cluster":
        return {}
    return _validate_cluster(plan.get("cluster"))


def main_path(plan: dict, tool: str) -> str:
    """查 tools 段拿工具对应的 skill main 路径（orchestration 起子进程用）。"""
    entry = (plan.get("tools") or {}).get(tool)
    if not isinstance(entry, dict) or not entry.get("main"):
        raise PlanError(f"工具 {tool!r} 未在 plan 的 tools 段登记（无法定位 skill main）")
    return entry["main"]


# ---------------------------------------------------------------- 加载与默认值

def _read_yaml(path: str) -> dict:
    try:
        with open(path, encoding="utf-8") as fh:
            raw = yaml.safe_load(fh)
    except FileNotFoundError:
        raise PlanError(f"计划文件不存在: {path}")
    except OSError as exc:
        raise PlanError(f"计划文件读取失败: {path}: {exc}")
    except yaml.YAMLError as exc:
        raise PlanError(f"计划文件 YAML 解析失败: {path}: {exc}")
    if raw is None:            # 空文件
        raw = {}
    if not isinstance(raw, dict):
        raise PlanError(f"计划文件顶层必须是映射（字段段 key: value）: {path}")
    return raw


def _merge_section(value, defaults: dict, name: str) -> dict:
    """段级兜底：段缺失/缺键逐键补默认值（不做深合并——params/archive 这类内容由站自己管）。"""
    if value is None:
        return dict(defaults)
    if not isinstance(value, dict):
        raise PlanError(f"{name} 段必须是映射（key: value）")
    merged = dict(defaults)
    merged.update(value)
    return merged


def _merge_tools(value) -> dict:
    """tools 段兜底：同名工具以默认条目为底逐条覆盖（yaml 只写 main 也能保住 skill）。"""
    if value is None:
        return {k: dict(v) for k, v in DEFAULT_TOOLS.items()}
    if not isinstance(value, dict):
        raise PlanError("tools 段必须是映射（工具名: {skill, main}）")
    merged = {k: dict(v) for k, v in DEFAULT_TOOLS.items()}
    for name, entry in value.items():
        if isinstance(entry, dict):
            base = merged[name] if isinstance(merged.get(name), dict) else {}
            merged[name] = {**base, **entry}
        else:
            merged[name] = entry    # 非法条目原样留给 _validate_tools 报明确错误
    return merged


# ---------------------------------------------------------------- 各段校验

def _validate_mode(value) -> str:
    """mode 段（缺省 single，老计划文件无该段）；非法值直接拒绝，不静默按 single 跑。"""
    if value is None:
        return DEFAULT_MODE
    if isinstance(value, str) and value.strip().lower() in MODES:
        return value.strip().lower()
    raise PlanError(
        f"mode={value!r} 非法：只能是 'single'（单机，现行为）或 "
        f"'cluster'（双机接替，需先 dora cluster up 组网）；不写该段即 single")


def _validate_cluster(value) -> dict:
    """cluster 段校验（仅 mode=cluster 时调用）：executors 非空去重保序 + machines 覆盖。

    executors 顺序即优先级（spec §16.3：A > B，列表靠前者先领权）；重复项去重但保持
    首次出现的位置。machines 每个 executor 都要有 deploy.machine 值——漏一个就没人给
    那台机器落节点，故直接拒绝而不是留到运行时炸。
    """
    merged = _merge_section(value, DEFAULT_CLUSTER, "cluster")

    raw_executors = merged["executors"]
    if not isinstance(raw_executors, list) or not raw_executors:
        raise PlanError(
            "cluster.executors 必须是非空列表（执行机 id，顺序=优先级，如 [A, B]）")
    executors: list[str] = []
    for idx, item in enumerate(raw_executors, start=1):
        if not isinstance(item, str) or not item.strip():
            raise PlanError(
                f"cluster.executors[{idx}]={item!r} 必须是非空字符串（执行机 id）")
        name = item.strip()
        if name not in executors:   # 去重保序：优先级不受重复项影响
            executors.append(name)

    raw_machines = merged["machines"]
    if not isinstance(raw_machines, dict):
        raise PlanError(
            "cluster.machines 必须是映射（执行机 id → deploy.machine 值，"
            "如 {A: robot-a, B: robot-b}）")
    machines: dict[str, str] = {}
    for name, machine in raw_machines.items():
        if not isinstance(name, str) or not name.strip():
            raise PlanError(
                f"cluster.machines 的键 {name!r} 必须是执行机 id（非空字符串，"
                f"与 cluster.executors 里的写法一致）")
        if not isinstance(machine, str) or not machine.strip():
            raise PlanError(
                f"cluster.machines.{name}={machine!r} 必须是非空字符串"
                f"（deploy.machine 值，与 cluster.yml 里的机器名一致）")
        machines[name.strip()] = machine.strip()
    missing = [e for e in executors if e not in machines]
    if missing:
        raise PlanError(
            f"cluster.machines 未覆盖 executor {'、'.join(missing)}："
            f"每个 executor 都要给 deploy.machine 值（已给 "
            f"{'、'.join(sorted(machines)) or '空'}）")

    return {
        "executors": executors,     # 新列表/新字典（不共享 DEFAULT_CLUSTER 里的对象）
        "takeover_from_failed_station": _require_bool(
            merged["takeover_from_failed_station"],
            "cluster.takeover_from_failed_station"),
        "machines": machines,
    }


def _validate_tools(tools: dict) -> dict:
    out = {}
    for name, entry in tools.items():
        if not isinstance(entry, dict):
            raise PlanError(f"tools.{name} 必须是映射（含 skill/main）")
        skill = entry.get("skill")
        if not isinstance(skill, str) or not skill.strip():
            raise PlanError(f"tools.{name}.skill 必须是非空字符串（skill 名，进报告）")
        main = entry.get("main")
        if not isinstance(main, str) or not main.strip():
            raise PlanError(
                f"tools.{name}.main 必须是非空字符串（skill main 的绝对路径）")
        out[name] = {"skill": skill.strip(), "main": main.strip()}
    return out


def _validate_timeouts(timeouts: dict) -> dict:
    out = {key: _require_int(timeouts[key], f"timeouts.{key}", minimum=1)
           for key in ("navigate_s", "station_default_s", "station_max_s",
                       "nav_recover_wait_s")}
    if out["station_default_s"] > out["station_max_s"]:
        raise PlanError(
            f"timeouts.station_default_s={out['station_default_s']} 超过 "
            f"timeouts.station_max_s={out['station_max_s']}（硬上限），站任务会被误判超时")
    return out


def _validate_failure_policy(policy: dict) -> dict:
    exhausted = policy.get("on_station_exhausted")
    if exhausted not in STATION_EXHAUSTED_POLICIES:
        raise PlanError(
            f"failure_policy.on_station_exhausted={exhausted!r} 非法：只能是 "
            f"'skip'（记录原因后去下一站）或 'abort'（整场停止）")
    return {
        "nav_retries": _require_int(policy["nav_retries"],
                                    "failure_policy.nav_retries", minimum=0),
        "station_retries_default": _require_int(
            policy["station_retries_default"],
            "failure_policy.station_retries_default", minimum=0),
        "on_station_exhausted": exhausted,
        "verify_localization_first": _require_bool(
            policy["verify_localization_first"],
            "failure_policy.verify_localization_first"),
        "nav_transient_check": _require_bool(
            policy["nav_transient_check"],
            "failure_policy.nav_transient_check"),
    }


def _validate_report(report: dict) -> dict:
    directory = report.get("dir")
    if not isinstance(directory, str) or not directory.strip():
        raise PlanError("report.dir 必须是非空字符串（报告目录绝对路径）")
    return {"dir": directory.strip(),
            "archive_photos": _require_bool(report["archive_photos"],
                                            "report.archive_photos")}


def _validate_stations(raw_stations, tools: dict, timeouts: dict,
                       policy: dict) -> list[dict]:
    if raw_stations is None:
        raise PlanError("stations 段缺失：patrol 至少要有一个巡检站")
    if not isinstance(raw_stations, list) or not raw_stations:
        raise PlanError("stations 段必须是非空列表（每项一个巡检站）")

    stations = []
    for idx, raw in enumerate(raw_stations, start=1):
        if not isinstance(raw, dict):
            raise PlanError(f"stations[{idx}] 必须是映射（含 station/waypoint/tool）")
        name = raw.get("station")
        if not isinstance(name, str) or not name.strip():
            raise PlanError(f"stations[{idx}].station 必须是非空字符串（站名，进报告）")
        name = name.strip()

        waypoint = raw.get("waypoint")
        if waypoint not in WAYPOINTS:
            raise PlanError(
                f"stations[{idx}]（{name}）waypoint={waypoint!r} 非法：必须是 "
                f"{'、'.join(WAYPOINTS)} 之一（导航栈存在的点位名）")

        tool = raw.get("tool")
        if tool not in tools:
            raise PlanError(
                f"stations[{idx}]（{name}）tool={tool!r} 未在 tools 段登记："
                f"已登记 {'、'.join(sorted(tools))}")

        params = raw.get("params")
        if params is None:
            params = {}
        if not isinstance(params, dict):
            raise PlanError(
                f"stations[{idx}]（{name}）.params 必须是映射"
                f"（原样序列化为工具 stdin JSON，空参数写 {{}}）")

        timeout_s = _require_int(raw.get("timeout_s", timeouts["station_default_s"]),
                                 f"stations[{idx}]（{name}）.timeout_s", minimum=1)
        if timeout_s > timeouts["station_max_s"]:
            raise PlanError(
                f"stations[{idx}]（{name}）.timeout_s={timeout_s} 超过 "
                f"timeouts.station_max_s={timeouts['station_max_s']}（硬上限）")

        retries = _require_int(
            raw.get("retries", policy["station_retries_default"]),
            f"stations[{idx}]（{name}）.retries", minimum=0)
        enabled = _require_bool(raw.get("enabled", True),
                                f"stations[{idx}]（{name}）.enabled")
        task_enabled = _require_bool(
            raw.get("task_enabled", True),
            f"stations[{idx}]（{name}）.task_enabled")
        pause_s = raw.get("pause_s", 0)
        if isinstance(pause_s, bool) or not isinstance(pause_s, (int, float)) \
                or pause_s < 0:
            raise PlanError(
                f"stations[{idx}]（{name}）.pause_s 必须是非负数")
        on_failure = raw.get("on_failure", policy["on_station_exhausted"])
        if on_failure not in STATION_EXHAUSTED_POLICIES:
            raise PlanError(
                f"stations[{idx}]（{name}）.on_failure={on_failure!r} "
                "只能是 skip 或 abort")
        on_nav_failure = raw.get("on_nav_failure", "abort")
        if on_nav_failure not in STATION_EXHAUSTED_POLICIES:
            raise PlanError(
                f"stations[{idx}]（{name}）.on_nav_failure={on_nav_failure!r} "
                "只能是 skip 或 abort")

        requires = raw.get("requires_successful_station")
        if requires is not None:
            previous = {item["station"] for item in stations}
            if not isinstance(requires, str) or requires not in previous:
                raise PlanError(
                    f"stations[{idx}]（{name}）.requires_successful_station "
                    "必须引用前面已经定义的站名")

        run_if_not_succeeded = raw.get("run_if_station_not_succeeded")
        if run_if_not_succeeded is not None:
            previous = {item["station"] for item in stations}
            if not isinstance(run_if_not_succeeded, str) or \
                    run_if_not_succeeded not in previous:
                raise PlanError(
                    f"stations[{idx}]（{name}）.run_if_station_not_succeeded "
                    "必须引用前面已经定义的站名")

        archive = raw.get("archive")
        if archive:
            if not isinstance(archive, list) or not all(
                    isinstance(p, str) and p.strip() for p in archive):
                raise PlanError(
                    f"stations[{idx}]（{name}）.archive 必须是文件路径字符串列表"
                    f"（可省略/留空 = 用该 tool 的内置归档表）")
            archive = [p.strip() for p in archive]
        else:
            archive = None      # 省略或空列表 → 用 tool 内置归档表

        stations.append({
            "station": name,
            "waypoint": waypoint,
            "tool": tool,
            "params": params,
            "timeout_s": timeout_s,
            "retries": retries,
            "enabled": enabled,
            "task_enabled": task_enabled,
            "pause_s": float(pause_s),
            "on_failure": on_failure,
            "on_nav_failure": on_nav_failure,
            "requires_successful_station": requires,
            "run_if_station_not_succeeded": run_if_not_succeeded,
            "archive": archive,
        })
    return stations


# ---------------------------------------------------------------- 基本类型

def _require_int(value, field: str, minimum: int | None = None) -> int:
    """整数校验：bool 是 int 子类，必须显式排除（`retries: true` 是配置笔误）。"""
    if isinstance(value, bool) or not isinstance(value, int):
        raise PlanError(f"{field}={value!r} 必须是整数")
    if minimum is not None and value < minimum:
        raise PlanError(f"{field}={value} 不得小于 {minimum}")
    return value


_TRUE_WORDS = ("1", "true", "yes", "on")
_FALSE_WORDS = ("0", "false", "no", "off")


def _require_bool(value, field: str) -> bool:
    """布尔校验：接受 YAML 原生 true/false 与常见字符串写法（手写 yaml 容错）。"""
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        word = value.strip().lower()
        if word in _TRUE_WORDS:
            return True
        if word in _FALSE_WORDS:
            return False
    raise PlanError(f"{field}={value!r} 必须是布尔值（true/false）")
