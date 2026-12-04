"""patrol main（bash）的 python 助手：把 main 里各工具的 envelope 组装逻辑收拢成可单测的子命令。

main 是门卫（写参数文件 → 拉起 dora → 读结果文件 → 打印 envelope），
但 JSON 组装 bash 不可靠，原本内联了三段 python heredoc；
按"内联代码独立成文件"原则拆到这里。子命令协议：

    main_helper.py <subcommand> [args...]   # stdout 打印一条 octos envelope JSON，exit 0

与 main 的调用关系：main 里 ``"$PY" "$HELPER" <subcommand> ...`` 直接子进程执行，
输出即 main 的 stdout（纯 envelope，无诊断噪音）。
"""
from __future__ import annotations

import json
import os
import sys
import time

#: run_patrol 结果摘要里 overall → 人类可读标签
OVERALL_LABELS = {
    "ALL_DONE": "巡检全部完成",
    "PARTIAL": "巡检部分完成（有站未成功，可看报告决定是否重跑）",
    "ABORTED": "巡检中止（未跑完全部站点，需人工处理）",
    "DONE": "巡检完成",
    "FAILED": "巡检失败",
}

#: 摘要里计入"未成功"的状态
BAD_STATUSES = ("FAILED", "SKIPPED", "ABORTED", "TIMEOUT")


def _emit(obj: dict) -> None:
    print(json.dumps(obj, ensure_ascii=False))
    sys.exit(0)


# ---------------------------------------------------------------- 子命令实现


def cmd_plan_mode(plan_file: str, skill_dir: str) -> None:
    """读巡逻计划的 mode（main 的 run_patrol 分派用）。失败退回 single（不越权拦截）。"""
    sys.path.insert(0, skill_dir)
    try:
        from patrol_nodes.plan import load_plan
        mode = load_plan(plan_file).get("mode") or "single"
    except Exception as exc:  # noqa: BLE001 - 计划问题交给 dataflow 的 preflight 报
        sys.stderr.write("patrol main: 读取计划 mode 失败（%s），按 single 分派\n" % exc)
        mode = "single"
    print(mode)


def cmd_summarize_result(result_file: str, report_file: str) -> None:
    """把 /tmp/patrol_result.json 拼成 run_patrol 的 envelope（含人类可读摘要）。"""
    d = json.load(open(result_file, encoding="utf-8"))
    overall = str(d.get("overall") or d.get("state") or "")
    stations = d.get("stations") or []

    def status_of(entry):
        return str(entry.get("status") or "") if isinstance(entry, dict) else ""

    n_ok = sum(1 for s in stations if status_of(s) == "SUCCEEDED")
    n_bad = sum(1 for s in stations if status_of(s) in ("SKIPPED", "FAILED", "TIMEOUT"))
    n_abort = sum(1 for s in stations if status_of(s) == "ABORTED")
    label = OVERALL_LABELS.get(overall, "巡检结束")
    summary = "%s：共 %d 站（成功 %d、跳过/失败 %d、中止 %d）；报告=%s" % (
        label, len(stations), n_ok, n_bad, n_abort, report_file)
    for entry in stations:                      # 补一句首个未成功站的原因
        if status_of(entry) in BAD_STATUSES:
            reason = str(entry.get("reason") or "")
            summary += "；首处未成功：%s(%s)%s" % (
                entry.get("station") or "?", status_of(entry),
                ("：" + reason) if reason else "")
            break
    if d.get("error"):
        summary += "；错误：" + str(d["error"])
    _emit({"output": summary,
           "success": overall in ("ALL_DONE", "DONE"),
           "detail": d})


def cmd_no_result(run_desc: str, exit_code: str, mode: str) -> None:
    """dora run/start 返回但没有结果文件时的兜底 envelope（带诊断信息）。"""
    _emit({
        "output": ("巡检失败：无结果文件（%s exit=%s）。可能原因：dora 不在 PATH、"
                   "dataflow 启动失败（cluster 模式还需本机 dora cluster up 已组网）、"
                   "orchestration 崩溃未写结果文件；"
                   "现场排查：%s" % (run_desc, exit_code, run_desc)),
        "success": False,
        "detail": {"state": "NO_RESULT_FILE", "dora_exit": exit_code,
                   "command": run_desc, "mode": mode},
    })


def cmd_report_status(report_file: str, stop_file: str) -> None:
    """patrol_status：读巡检报告出摘要；无报告/报告损坏给友好提示。"""
    if not os.path.isfile(report_file):
        _emit({
            "output": ("尚无巡检报告（%s 不存在）：还没有执行过巡检，或报告目录被清理。"
                       "可调用 run_patrol 开始一次巡检。" % report_file),
            "success": False,
            "detail": {"state": "NO_REPORT", "report_file": report_file},
        })
    try:
        d = json.load(open(report_file, encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001 - 报告损坏时给友好提示，不抛栈
        _emit({
            "output": "巡检报告读取失败：%s（文件=%s）" % (exc, report_file),
            "success": False,
            "detail": {"state": "REPORT_UNREADABLE", "report_file": report_file},
        })
    overall = str(d.get("overall") or "?")
    parts = []
    for i, entry in enumerate(d.get("stations") or []):
        if not isinstance(entry, dict):
            continue
        parts.append("#%s %s[%s] %ss" % (entry.get("idx", i), entry.get("station") or "?",
                                         entry.get("status") or "?",
                                         entry.get("duration_s")))
    summary = "最近一次巡检：%s（%s 起，%s 止）" % (
        overall, d.get("started_at") or "-", d.get("finished_at") or "-")
    if parts:
        summary += "；站点：" + "；".join(parts)
    if os.path.isfile(stop_file):
        summary += "；⚠️ 存在停止请求文件 %s（若有巡检在跑，将在下一站间隙停止）" % stop_file
    _emit({"output": summary, "success": True, "detail": d})


def _pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except OSError:
        return False
    return True


def cmd_request_stop(stop_file: str, lock_file: str) -> None:
    """patrol_stop：写停止请求文件 + 报告是否有巡逻在运行。"""
    try:
        with open(stop_file, "w", encoding="utf-8") as fh:
            fh.write("stop requested at %s (main pid %s)\n"
                     % (time.strftime("%Y-%m-%dT%H:%M:%S%z"), os.getppid()))
    except OSError as exc:
        _emit({
            "output": "停止请求写入失败：%s（%s）" % (exc, stop_file),
            "success": False,
            "detail": {"state": "STOP_WRITE_FAILED", "stop_file": stop_file},
        })
    running_pid = None
    try:
        with open(lock_file, "r", encoding="utf-8") as fh:
            candidate = int(fh.read().strip())
        if candidate > 0 and _pid_alive(candidate):
            running_pid = candidate
    except (OSError, ValueError):
        running_pid = None
    if running_pid is not None:
        where = "当前有巡逻在运行（pid %s）：停止将在下一站间隙生效" % running_pid
    else:
        where = ("当前没有检测到运行中的巡逻（%s 缺失或进程已退出）："
                 "该文件会在下次 run_patrol 启动时被清理" % lock_file)
    _emit({
        "output": ("已请求停止巡检：%s。正在执行的站任务会自然跑完或按其超时结束"
                   "（不会硬杀机械臂运动中的进程）；实体急停仍是最高优先。" % where),
        "success": True,
        "detail": {"state": "STOP_REQUESTED", "stop_file": stop_file,
                   "running_pid": running_pid},
    })


def cmd_invalid_tool(tool: str) -> None:
    _emit({"output": "未知工具：%s" % (tool or "(空)"),
           "success": False,
           "detail": {"state": "INVALID_TOOL"}})


# ---------------------------------------------------------------- 分派


_SUBCOMMANDS = {
    "plan-mode": cmd_plan_mode,
    "summarize-result": cmd_summarize_result,
    "no-result": cmd_no_result,
    "report-status": cmd_report_status,
    "request-stop": cmd_request_stop,
    "invalid-tool": cmd_invalid_tool,
}


def main(argv: list[str] | None = None) -> None:
    argv = list(argv if argv is not None else sys.argv[1:])
    if not argv or argv[0] not in _SUBCOMMANDS:
        _emit({"output": "main_helper 子命令错误：%s" % (argv or "(空)"),
               "success": False,
               "detail": {"state": "INVALID_SUBCOMMAND"}})
    _SUBCOMMANDS[argv[0]](*argv[1:])


if __name__ == "__main__":
    main()
