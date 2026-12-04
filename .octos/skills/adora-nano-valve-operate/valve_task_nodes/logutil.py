"""Run-scoped logging and asset archive (spec section 13)."""
from __future__ import annotations

import json
import os
import shutil
import uuid
from pathlib import Path


def new_run_id() -> str:
    return uuid.uuid4().hex


def make_run_dir(run_id: str, base: str | None = None) -> Path:
    root = Path(base) if base else Path.home() / "valve-task-logs"
    run_dir = root / f"run-{run_id}"
    run_dir.mkdir(parents=True, exist_ok=True)
    return run_dir


def default_pictures_dir() -> str:
    """闭环图片平铺查看目录，默认 ~/Pictures/valve-task。"""
    return os.environ.get(
        "VALVE_TASK_PICTURES_DIR",
        str(Path.home() / "Pictures" / "valve-task"))


class RunLogger:
    """Logs to stdout + run.log, archives round assets, snapshots status."""

    def __init__(self, run_id: str, base: str | None = None):
        self.run_id = run_id
        self.run_dir = make_run_dir(run_id, base)
        self._log_file = (self.run_dir / "run.log").open("a", encoding="utf-8")

    def log(self, state: str, msg: str, **kv) -> None:
        # str 混入 Enum（如 TaskState.MOVING_TO_DETECT）在 Python 3.11 下
        # __str__ 带类名前缀；spec 13.1 要求裸状态名，这里归一化为 .value。
        # kv 里的枚举值（from_state/to_state/outcome）同样要归一化，
        # 否则日志出现 TaskState.MOVING_TO_DETECT，破坏 spec 13.1 grep 格式。
        state = getattr(state, "value", state)
        parts = [f"{k}={getattr(v, 'value', v)}" for k, v in kv.items()]
        line = f"[valve-task][{self.run_id[:8]}][{state}] {msg}" + (
            " " + " ".join(parts) if parts else "")
        print(line, flush=True)
        self._log_file.write(line + "\n")
        self._log_file.flush()

    def save_asset(self, round_no: int, kind: str, src_path: str) -> str:
        """Copy src into round-<n>/<kind>. kind is the exact target filename."""
        if not os.path.isfile(src_path):
            raise FileNotFoundError(src_path)
        round_dir = self.run_dir / f"round-{round_no}"
        round_dir.mkdir(parents=True, exist_ok=True)
        dst = round_dir / kind
        shutil.copyfile(src_path, dst)
        return str(dst)

    def save_pictures_asset(self, kind: str, src_path: str,
                            pictures_dir: str | None = None) -> str:
        """覆盖式复制到 ~/Pictures/valve-task：固定名 current_<kind>。

        kind 是目标文件名（如 rgb.jpg / annotated.jpg）。目录里永远只有
        一张"最新"图，打开即看；完整历史以 valve-task-logs 归档为准。
        """
        if not os.path.isfile(src_path):
            raise FileNotFoundError(src_path)
        out_dir = Path(pictures_dir) if pictures_dir else Path(default_pictures_dir())
        out_dir.mkdir(parents=True, exist_ok=True)
        dst = out_dir / f"current_{kind}"
        shutil.copyfile(src_path, dst)
        return str(dst)

    def write_status(self, status: dict) -> None:
        (self.run_dir / "status.json").write_text(
            json.dumps(status, ensure_ascii=False, indent=2), encoding="utf-8")

    def close(self) -> None:
        self._log_file.close()
