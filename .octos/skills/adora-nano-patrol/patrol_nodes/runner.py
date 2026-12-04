"""patrol 子进程调用器：把四个 skill 的 main 当命令行工具调用（纯逻辑，不 import dora）。

协议（octos 工具协议同款）：
    argv[1]   = 工具名（navigate_to_waypoint / valve_operate_loop / ...）
    stdin     = 参数 JSON（空字典写 "{}"）
    stdout    = 若干行日志，**末行**是 envelope JSON
                {"output": "<人类可读摘要>", "success": true|false, "detail": {...}}

触发机制：子进程退出就是唯一触发事件——communicate 返回即"这一站结束了"，
不做消息总线、不做回调；成功/失败/超时三种形态都是同一个"退出"事件，只是返回的
Result 不同（T3 的状态机因此只需处理一种事件形态）。

接口约定（T3 依赖，勿改）::

    Result = NamedTuple("Result", [("ok", bool), ("envelope", dict), ("timed_out", bool)])
    run_skill_main(main_path, tool, params, timeout_s) -> Result

- ``ok``       —— envelope 的 success 为真；解析失败 / 超时 / 启动失败一律 False
- ``envelope`` —— 归一化 envelope，只有 output/success/detail 三个键；解析不出时是
                  ``{"state": "INVALID_OUTPUT", "raw": "<stdout 前 200 字符>"}``
- ``timed_out``—— 是否因超时被 killpg（用它区分"跑失败"和"没跑完"，
                  两种情况的 detail 都不含 skill 自己的 state）

注意 ``envelope["detail"]`` 的内容与类型由被调 main 决定（真实 main 是 dict；无 detail
的兜底 envelope 归一化为 ``{}``），取值请用 ``.get()``。
"""

import json
import os
import signal
import subprocess
import time
from typing import NamedTuple, Optional

#: INVALID_OUTPUT 时保留的 stdout 片段长度
RAW_SNIPPET_LEN = 200
#: SIGTERM 之后等待子进程组自行退出的宽限期（秒），仍活则补 SIGKILL
KILL_GRACE_S = 3.0
#: 并发防护的 pid 锁默认路径（/§10）
DEFAULT_LOCK_PATH = "/tmp/patrol.pid"


class Result(NamedTuple):
    """一次 skill main 调用的结果（字段顺序 = 接口约定，勿改）。"""

    ok: bool
    envelope: dict
    timed_out: bool


# ------------------------------------------------------------------ envelope 解析

def _as_bool(value) -> bool:
    """把 envelope 的 success 归一化成 bool（真实 main 打的是 JSON true/false）。"""
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ("true", "1", "yes")
    if isinstance(value, (int, float)):
        return value != 0
    return bool(value)


def parse_envelope(stdout: Optional[str]) -> Optional[dict]:
    """从 stdout 提取 envelope；提不出返回 None。

    规则：逐行 json.loads，取**最后一个**既是 dict 又含 "success" 键的行；
    中间那些日志行、无 success 的 JSON 行（如 dora 自己的输出）、非 dict 的 JSON 行
    全部跳过。envelope 归一化成 output/success/detail 三个键（其他键丢弃）。
    """
    found = None
    for line in (stdout or "").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            obj = json.loads(line)
        except ValueError:  # 日志行不是 JSON——正常情况，直接跳过
            continue
        if isinstance(obj, dict) and "success" in obj:
            found = obj
    if found is None:
        return None
    return {
        "output": found.get("output", ""),
        "success": _as_bool(found.get("success")),
        "detail": found.get("detail", {}),
    }


# ------------------------------------------------------------------ 子进程启停

def _close_streams(proc: subprocess.Popen) -> None:
    """关掉子进程管道。超时路径必须显式关：communicate 超时不会关（只在读到 EOF 时关），
    不关就漏 fd，且读端一直开着会让被杀的子树阻塞在写 stdout 上。"""
    for stream in (proc.stdin, proc.stdout, proc.stderr):
        if stream is None:
            continue
        try:
            stream.close()
        except OSError:  # 已关/已坏都无所谓
            pass


def _group_alive(pgid: int) -> bool:
    """进程组里是否还有成员：``os.killpg(pgid, 0)`` 探测（僵尸成员也算）。"""
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def _kill_process_group(proc: subprocess.Popen, grace_s: float = KILL_GRACE_S) -> None:
    """SIGTERM 整个进程组 → 宽限 grace_s → 组里还有活口就补 SIGKILL → 回收子进程。

    必须杀整组：skill main 会带起 dora run 子树，普通 kill 杀不干净。
    start_new_session=True 保证这一组只有我们起的这棵子树（父进程/其他会话不受影响）。

    宽限期等的是**直接子进程**（bash main，正常会等它的 dora run 收尾），但补刀看的是
    **整组**——main 先退、忽略信号的孙进程还在的情况也要收干净（组空时 killpg 是空操作，
    所以正常路径不多花一分钱）。
    """
    try:
        pgid: Optional[int] = os.getpgid(proc.pid)
    except (ProcessLookupError, PermissionError):
        pgid = None

    if pgid is None:  # 正常起不来的情况极少，回收即可
        try:
            proc.wait(timeout=grace_s)
        except subprocess.TimeoutExpired:
            pass
        return

    try:
        os.killpg(pgid, signal.SIGTERM)
    except (ProcessLookupError, PermissionError):
        pass

    try:
        proc.wait(timeout=grace_s)  # SIGTERM 起效 → 直接回收，不拖满宽限期
    except subprocess.TimeoutExpired:
        pass

    if _group_alive(pgid):
        try:
            os.killpg(pgid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass

    try:
        proc.wait(timeout=grace_s)
    except subprocess.TimeoutExpired:  # 极端情况（无法回收），不再阻塞调用方
        pass


def run_skill_main(main_path: str, tool: str, params: dict, timeout_s: float) -> Result:
    """把 skill main 当子进程跑一次，阻塞到它退出（或超时被 killpg）。

    用 communicate(input, timeout) 而不是裸 wait(timeout)：真实 main 前台跑
    `dora run`，stdout 动辄几十 KB，只 wait 不读会写满管道缓冲区把子进程卡死
    （假超时）。communicate 边读边等。
    """
    if params is None:  # 兜底：None 会序列化成 "null"，被 main 当成非法参数
        params = {}
    payload = json.dumps(params)

    try:
        proc = subprocess.Popen(
            [main_path, tool],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            start_new_session=True,  # 新会话/新进程组：超时 killpg 只波及这棵子树
            text=True,
            encoding="utf-8",   # 真实 main 的中文摘要用 ensure_ascii=False 输出
            errors="replace",   # 坏字节不炸解析（降级成替换字符，仍能取末行 JSON）
        )
    except OSError as exc:  # 路径不存在/不可执行/不是文件——协议层外的问题
        return Result(False, {"state": "SPAWN_FAILED", "error": str(exc)}, False)

    started = time.monotonic()
    try:
        stdout, _ = proc.communicate(payload, timeout=timeout_s)
    except subprocess.TimeoutExpired:
        _kill_process_group(proc)
        _close_streams(proc)
        elapsed = time.monotonic() - started  # 含 killpg 宽限期：调用方真实等待时长
        return Result(False, {"state": "TIMEOUT", "elapsed_s": round(elapsed, 3)}, True)
    _close_streams(proc)

    envelope = parse_envelope(stdout)
    if envelope is None:
        return Result(
            False,
            {"state": "INVALID_OUTPUT", "raw": (stdout or "")[:RAW_SNIPPET_LEN]},
            False,
        )
    # 退出码不参与判断：协议约定 envelope 是唯一权威（真实 main 一律 exit 0）
    return Result(envelope["success"], envelope, False)


# ------------------------------------------------------------------ pid 锁（单实例）

def pid_alive(pid: int) -> bool:
    """pid 是否存活：``os.kill(pid, 0)`` 探测。

    僵尸也算存活（没被回收就还占着 pid，启动中的巡逻锁必须继续有效）。
    """
    if pid <= 0:
        return False
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True  # 存在，只是不属于本用户
    return True


def _read_lock_pid(lock_path: str) -> Optional[int]:
    """读锁文件里的 pid；文件不存在/读不动/内容不是正整数 → None（视为无锁）。"""
    try:
        with open(lock_path, "r", encoding="utf-8") as fh:
            text = fh.read().strip()
    except OSError:
        return None
    try:
        pid = int(text)
    except ValueError:
        return None
    return pid if pid > 0 else None


def acquire_pid_lock(lock_path: str = DEFAULT_LOCK_PATH) -> bool:
    """抢巡逻单实例锁：拿到 True，已有活跃巡逻 False。

    语义：锁文件里的 pid 用 ``pid_alive`` 判活；文件不存在 / 内容不是 pid / pid 已消失
    → 陈旧锁，直接接管并写入当前 pid。写不进去（权限、只读 fs）也返回 False——
    宁可拒绝启动，也不裸跑（防两个巡逻抢同一套硬件）。
    """
    pid = _read_lock_pid(lock_path)
    if pid is not None and pid_alive(pid):
        return False
    try:
        with open(lock_path, "w", encoding="utf-8") as fh:
            fh.write(str(os.getpid()))
    except OSError:
        return False
    return True


def release_pid_lock(lock_path: str = DEFAULT_LOCK_PATH) -> None:
    """释放锁：幂等删除（文件不存在、已删过、路径是别的东西都不抛）。"""
    try:
        os.remove(lock_path)
    except OSError:
        pass
