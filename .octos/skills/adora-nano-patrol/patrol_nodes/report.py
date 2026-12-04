"""巡检报告与归档（纯逻辑模块：不 import dora，也不 import 本包其他模块）。

巡检报告模块。职责四件事：

- ``write_report``：报告 dict → ``patrol_latest.txt``（JSON）+ ``patrol_latest.md``
  （人读版，评委直读），**同名覆盖式**（与 meter/object 结果目录惯例一致）。
- ``overall_from_stations``：站点状态列表 → 总体结论（ABORTED > PARTIAL > ALL_DONE）。
- ``archive_station``：每站结束把该站结果文件复制为
  ``patrol_<idx>_<station>_<原文件名>`` 进报告目录，失败只跳过不抛
  （归档失败只警告不中断）。
- ``build_station_record``：构造站点记录 dict（与 state_machine 的接口约定）。

站记录结构（与 T3 定稿）::

    {"station", "waypoint", "tool", "status", "reason", "duration_s",
     "archived", "detail"}       # status ∈ PENDING/SUCCEEDED/SKIPPED/ABORTED/TIMEOUT

本模块只做「文件复制 + 文本渲染」：不认识 dora、不碰串口/bridge/相机，任何异常
都不得冒泡到巡检主循环（归档是评委可看性需求，绝不能打断机器人流程）。
"""
import glob
import json
import os
import shutil

# ---------------------------------------------------------------- 状态常量

STATUS_PENDING = "PENDING"        # 尚未执行（报告初值 / 断点续跑时未跑的站）
STATUS_SUCCEEDED = "SUCCEEDED"
STATUS_SKIPPED = "SKIPPED"        # 站任务重试耗尽，记录原因后去下一站
STATUS_ABORTED = "ABORTED"        # 整场中止（导航失败 / 用户停止 / 定位未初始化）
STATUS_TIMEOUT = "TIMEOUT"        # 站任务子进程超时被 killpg
STATUS_FAILED = "FAILED"          # 原始失败态（按策略可转 SKIPPED / ABORTED）

ALL_STATUSES = (
    STATUS_PENDING,
    STATUS_SUCCEEDED,
    STATUS_SKIPPED,
    STATUS_ABORTED,
    STATUS_TIMEOUT,
    STATUS_FAILED,
)

OVERALL_ALL_DONE = "ALL_DONE"
OVERALL_PARTIAL = "PARTIAL"
OVERALL_ABORTED = "ABORTED"

#: 这些状态让总体结论降级为 PARTIAL（优先级 ABORTED > PARTIAL > ALL_DONE）
_PARTIAL_STATUSES = frozenset({STATUS_SKIPPED, STATUS_TIMEOUT, STATUS_FAILED})

# ---------------------------------------------------------------- 报告文件名

REPORT_TXT_NAME = "patrol_latest.txt"
REPORT_MD_NAME = "patrol_latest.md"

# ---------------------------------------------------------------- 缺省归档表
#
# tool → 源文件列表（绝对路径，支持 glob）。站配置里的 ``archive:`` 非空时覆盖本表
# （「可空，缺省用 tool 内置归档表」）。缺省路径按 20T 实际产物写死：
# valve : main 写 /tmp/valve_task_result.json；照片平铺在 ~/Pictures/valve-task/
# （current_rgb.jpg / current_annotated.jpg，覆盖式=最后一轮）
# meter : ~/Pictures/meter_results/meter_latest.{txt,jpg}
# object : ~/Pictures/object_results/object_latest{,_annotated}.jpg
# nav : 导航无结果文件，不归档
DEFAULT_ARCHIVE = {
    "valve_operate_loop": [
        "/tmp/valve_task_result.json",
        "/home/HwHiAiUser/Pictures/valve-task/current_*.jpg",
    ],
    "meter_detect": [
        "/home/HwHiAiUser/Pictures/meter_results/meter_latest.txt",
        "/home/HwHiAiUser/Pictures/meter_results/meter_latest.jpg",
    ],
    "object_operate_loop": [
        "/home/HwHiAiUser/Pictures/object_results/object_latest.jpg",
        "/home/HwHiAiUser/Pictures/object_results/object_latest_annotated.jpg",
    ],
    "navigate_to_waypoint": [],
}


# ---------------------------------------------------------------- 记录构造


def build_station_record(station, status, reason="", duration_s=0.0, detail=None):
    """构造一个站点记录 dict（archived 初始为空列表）。

    ``station`` 是 patrol_plan_template.yaml 里的站配置 dict（含 station/waypoint/tool），
    为容错也接受站名字符串（此时 waypoint/tool 留空）。
    """
    if isinstance(station, dict):
        name = station.get("station") or station.get("name") or ""
        waypoint = station.get("waypoint") or ""
        tool = station.get("tool") or ""
    else:
        name, waypoint, tool = ("" if station is None else str(station)), "", ""
    return {
        "station": str(name),
        "waypoint": str(waypoint),
        "tool": str(tool),
        "status": str(status),
        "reason": "" if reason is None else str(reason),
        "duration_s": 0.0 if duration_s is None else duration_s,
        "archived": [],
        "detail": {} if detail is None else detail,
    }


def _status_of(station):
    """取站点条目的状态字符串（记录是 dict；容错支持带 .status 的对象）。"""
    if isinstance(station, dict):
        return str(station.get("status", "")).upper()
    return str(getattr(station, "status", "")).upper()


def overall_from_stations(stations):
    """站点状态列表 → 总体结论（优先级 ABORTED > PARTIAL > ALL_DONE）。

    - 含 ABORTED → ABORTED（整场中止压过一切）
    - 含 SKIPPED/TIMEOUT/FAILED → PARTIAL（有站没成，但巡检走完了）
    - 全部 SUCCEEDED → ALL_DONE（空列表也返回 ALL_DONE）
    - 其余（PENDING=还没跑 / 未知状态）→ PARTIAL：宁可保守，绝不把没跑完说成 ALL_DONE

    ⚠️ 语义已与 T3 ``state_machine._compute_overall`` 对齐（2026-09-16 定稿）：
    两者对 PENDING（中断续跑的 from_station 前缀站 / 中止后未触及的站）都判 PARTIAL，
    宁可保守，绝不把没跑完说成 ALL_DONE（评委看着自相矛盾）。
    """
    statuses = [_status_of(st) for st in (stations or [])]
    if STATUS_ABORTED in statuses:
        return OVERALL_ABORTED
    if any(s in _PARTIAL_STATUSES for s in statuses):
        return OVERALL_PARTIAL
    if all(s == STATUS_SUCCEEDED for s in statuses):
        return OVERALL_ALL_DONE
    return OVERALL_PARTIAL


# ---------------------------------------------------------------- 归档


def archive_station(idx, station, record, plan_report_dir, archive_spec=None):
    """把该站结果文件复制进报告目录，返回复制成功的目标路径列表。

    命名 ``patrol_<idx>_<station名>_<原文件名>``（spec §9）。源文件不存在、复制
    失败、目录建不出来……一律只跳过（整个函数不抛异常）：归档是可看性需求，
    不能打断巡检。返回值同时写入 ``record["archived"]``（调用方直接用返回值也行）。

    ``archive_spec``：yaml 站配置的 ``archive:`` 列表。给定（含空列表）就用它，
    ``None`` 才回落到 ``DEFAULT_ARCHIVE``（按 record/station 的 tool 匹配）。
    """
    copied = []
    try:
        station_name = _station_name(station)
        spec = _resolve_archive_spec(station, record, archive_spec) \
            if plan_report_dir else []
        if spec:
            os.makedirs(str(plan_report_dir), exist_ok=True)
        for entry in spec:
            for src in _expand_sources(entry):
                dst = os.path.join(str(plan_report_dir),
                                   _archive_name(idx, station_name, src))
                try:
                    shutil.copyfile(src, dst)
                except Exception:  # noqa: BLE001 - 单个文件失败不影响其它文件
                    continue
                copied.append(dst)
    except Exception:  # noqa: BLE001 - 归档只警告不中断
        pass
    if isinstance(record, dict):
        record["archived"] = list(copied)
    return copied


def _station_name(station):
    if isinstance(station, dict):
        return str(station.get("station") or station.get("name") or "")
    return "" if station is None else str(station)


def _resolve_archive_spec(station, record, archive_spec):
    """归档表裁决：显式 archive_spec（含空列表）优先，否则按 tool 查缺省表。"""
    if archive_spec is not None:
        return list(archive_spec)
    tool = ""
    if isinstance(record, dict):
        tool = record.get("tool") or ""
    if not tool and isinstance(station, dict):
        tool = station.get("tool") or ""
    return list(DEFAULT_ARCHIVE.get(str(tool), []))


def _expand_sources(pattern):
    """把归档表条目展开为真实存在的源文件列表。

    含 glob 通配符（``*?[``）→ glob 展开并**按名字排序取全部**（如 ``*_latest.jpg``）；
    否则只在文件确实存在时返回，不存在返回空（= 跳过该项，spec §9）。
    """
    if not pattern:
        return []
    text = str(pattern)
    if any(ch in text for ch in "*?["):
        return sorted(p for p in glob.glob(text) if os.path.isfile(p))
    return [text] if os.path.isfile(text) else []


def _archive_name(idx, station_name, src):
    """归档目标文件名：patrol_<idx>_<station名>_<原文件名>。"""
    return "patrol_%s_%s_%s" % (_slug(idx), _slug(station_name),
                                os.path.basename(str(src)))


def _slug(text):
    """文件名安全化：去空白、路径分隔符换 '-'，空值用 unknown 占位。"""
    cleaned = str(text).strip().replace(os.sep, "-")
    return cleaned or "unknown"


# ---------------------------------------------------------------- 报告落盘


def write_report(report, dir_path):
    """把报告写两份（同名覆盖式），返回 ``patrol_latest.txt`` 的路径。

    - ``patrol_latest.txt``：``json.dumps(ensure_ascii=False, indent=2)``（机器读）
    - ``patrol_latest.md``：人读版（评委直读）——标题 + started_at/finished_at/
      overall + 每站一行的中文表头表格
    ``dir_path`` 不存在则 mkdir -p（含中间层级）。
    """
    data = _normalize_report(report)
    dir_path = str(dir_path or ".")
    os.makedirs(dir_path, exist_ok=True)

    txt_path = os.path.join(dir_path, REPORT_TXT_NAME)
    with open(txt_path, "w", encoding="utf-8") as fh:
        fh.write(json.dumps(data, ensure_ascii=False, indent=2) + "\n")

    md_path = os.path.join(dir_path, REPORT_MD_NAME)
    with open(md_path, "w", encoding="utf-8") as fh:
        fh.write(render_markdown(data))
    return txt_path


def _normalize_report(report):
    """报告副本：站点条目补齐 ``idx``（spec §9 的 JSON 带 idx），overall 缺失时补算。

    只改副本（站点条目逐个浅拷贝），不动调用方的 dict。
    """
    data = dict(report) if isinstance(report, dict) else {}
    stations = []
    for i, st in enumerate(data.get("stations") or []):
        if isinstance(st, dict):
            entry = dict(st)
            entry.setdefault("idx", i)
            stations.append(entry)
        else:
            stations.append(st)
    data["stations"] = stations
    if not data.get("overall"):
        data["overall"] = overall_from_stations(stations)
    return data


def render_markdown(report):
    """渲染人读版报告（中文表头，评委直读）：标题 + 三个汇总字段 + 每站一行。"""
    report = report if isinstance(report, dict) else {}
    lines = [
        "# 巡检报告",
        "",
        "- 开始时间：%s" % (report.get("started_at") or "-"),
        "- 结束时间：%s" % (report.get("finished_at") or "-"),
        "- 总体结论：%s" % (report.get("overall") or "-"),
        "",
    ]
    stations = [st for st in (report.get("stations") or []) if isinstance(st, dict)]
    if not stations:
        lines.append("（本次巡检没有站点记录）")
        return "\n".join(lines) + "\n"

    lines.append("| 序号 | 站点 | 点位 | 状态 | 原因 | 耗时(s) | 归档 |")
    lines.append("| --- | --- | --- | --- | --- | --- | --- |")
    for i, st in enumerate(stations):
        lines.append("| %s |" % " | ".join([
            str(st.get("idx", i)),
            _cell(st.get("station")),
            _cell(st.get("waypoint")),
            _cell(st.get("status")),
            _cell(st.get("reason")),
            _fmt_duration(st.get("duration_s")),
            _cell(_archived_brief(st.get("archived"))),
        ]))
    return "\n".join(lines) + "\n"


def _cell(value):
    """表格单元：空值写 '-'，换行/竖线转义（否则会把 markdown 表格冲散）。"""
    if value is None:
        return "-"
    text = str(value).replace("|", "/").replace("\r", " ").replace("\n", " ").strip()
    return text or "-"


def _archived_brief(archived):
    """归档列只显示文件名（绝对路径太长，评委看名字就够）。"""
    if not archived:
        return ""
    if isinstance(archived, (str, bytes)):
        archived = [archived]
    return ", ".join(os.path.basename(str(p)) for p in archived)


def _fmt_duration(value):
    """耗时显示：整数值不带小数点（372 而非 372.0），否则保留一位。"""
    try:
        seconds = float(value)
    except (TypeError, ValueError):
        return _cell(value)
    return str(int(seconds)) if seconds.is_integer() else "%.1f" % seconds
