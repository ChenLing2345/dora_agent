"""Meter-detect orchestration node: start-on-boot single-pass task.

启动即跑：dataflow 起来即执行一轮仪表检测（与 adora-nano-valve-operate 同架构）。
终态后写结果文件 + 广播 done + os._exit（dora 原生级联自拆，相机释放）。

无运行时参数（octos 调 meter_detect 不传参），配置来自 meter_config.yaml。
"""
from __future__ import annotations

import json
import math
import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
import urllib.request

# NOTE: dora/pyarrow import 下沉到 main_loop（本机无 dora，单测走 FakeTransport）

ARM_JOINT_ORDER = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
RESULT_FILE = os.environ.get("METER_TASK_RESULT_FILE", "/tmp/meter_result.json")
CAMERA_TIMEOUT_S = 120.0
DETECT_TIMEOUT_S = float(os.environ.get("METER_DETECT_TIMEOUT_S", "30"))
BRIDGE_TIMEOUT_S = 60.0


class TaskError(Exception):
    pass


def skill_dir() -> str:
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def find_config() -> str | None:
    candidates = [
        os.environ.get("METER_ROBOT_CONFIG"),
        os.path.expanduser("~/meter_config.yaml"),
        os.path.join(skill_dir(), "meter_config.yaml"),
        os.path.join(os.path.dirname(skill_dir()), "meter_config.yaml"),
    ]
    for cand in candidates:
        if cand and os.path.isfile(cand):
            return cand
    return None


def load_config() -> dict:
    import yaml

    path = find_config()
    if not path:
        return {}
    try:
        with open(path, encoding="utf-8") as fh:
            return yaml.safe_load(fh) or {}
    except (OSError, ValueError, TypeError):
        return {}


def _env_or_config(config: dict, env_name: str, config_key: str, default: str) -> str:
    env = os.environ.get(env_name)
    if env:
        return env
    configured = config.get(config_key)
    if configured:
        return str(configured)
    return default


def vlm_server(config: dict) -> str:
    return _env_or_config(config, "METER_SERVER", "vlm_server",
                          "http://10.0.0.113:8789")


def results_dir(config: dict) -> str:
    return os.path.expanduser(_env_or_config(
        config, "METER_RESULTS_DIR", "results_dir",
        os.path.join("~", "Pictures", "meter_results")))


def bridge_url(config: dict) -> str:
    return os.environ.get("ARM_BRIDGE_URL", "http://127.0.0.1:8768")


def detect_pose_deg(config: dict) -> dict:
    fallback = {"shoulder_pan": 0.0, "shoulder_lift": -85.0, "elbow_flex": 0.0,
                "wrist_flex": 85.0, "wrist_roll": 0.0, "gripper": 0.0}
    pose = dict(fallback)
    configured = (config.get("arm") or {}).get("detect_pose_deg")
    if isinstance(configured, dict):
        pose.update(configured)
    return pose


def initial_joints_rad(config: dict) -> list[float]:
    pose = detect_pose_deg(config)
    return [math.radians(float(pose[name])) for name in ARM_JOINT_ORDER]


def six_digit_reading(detection: dict) -> str | None:
    """Accept one complete, unambiguous six-digit VLM reading in display order."""
    numbers = detection.get("numbers") if isinstance(detection, dict) else None
    if not isinstance(numbers, list):
        return None
    parts = [str(value).strip() for value in numbers]
    if len(parts) == 1:
        compact = re.sub(r"[\s,，-]", "", parts[0])
        return compact if re.fullmatch(r"[0-9]{6}", compact) else None
    if len(parts) == 6 and all(re.fullmatch(r"[0-9]", p) for p in parts):
        return "".join(parts)
    return None


def scan_pan_offsets_deg(config: dict) -> list[float]:
    raw = (config.get("meter_task") or {}).get(
        "scan_pan_offsets_deg", [-10, 10])
    if not isinstance(raw, list) or len(raw) > 2:
        raise TaskError(
            "meter_task.scan_pan_offsets_deg must contain at most two retry angles")
    offsets = []
    for item in raw:
        angle = float(item)
        if not math.isfinite(angle) or abs(angle) > 25:
            raise TaskError("meter scan pan offsets must be within ±25 degrees")
        offsets.append(angle)
    return offsets


class Transport:
    """Real transport: HTTP to bridge/VLM, dora messages to camera.

    单测用 FakeTransport 注入（本机无 dora）。
    """

    def __init__(self, bridge_url: str, vlm_url: str, node):
        self.bridge_url = bridge_url.rstrip("/")
        self.vlm_url = vlm_url.rstrip("/")
        self.node = node
        self._waiter = MessageWaiter()

    def bridge_tool(self, verb: str, args: dict, timeout_s: float = BRIDGE_TIMEOUT_S) -> dict:
        payload = json.dumps({"args": args}).encode()
        req = urllib.request.Request(
            f"{self.bridge_url}/tools/{verb}", data=payload,
            headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                body = json.loads(resp.read().decode())
        except Exception as exc:  # noqa: BLE001
            raise TaskError(f"bridge {verb} failed: {exc}") from exc
        if not body.get("ok", False):
            raise TaskError(f"bridge {verb} not ok: {body.get('code')} {body.get('msg')}")
        return body

    def detect(self, image_path: str, timeout_s: float = DETECT_TIMEOUT_S) -> dict:
        import requests

        with open(image_path, "rb") as f:
            r = requests.post(f"{self.vlm_url}/detect-meter",
                              files={"file": ("shot.jpg", f, "image/jpeg")},
                              timeout=timeout_s)
        r.raise_for_status()
        return r.json()

    def send_message(self, node, output_id: str, payload: dict) -> None:
        import pyarrow as pa  # 下沉：本机无 dora/pyarrow

        self.node.send_output(output_id, pa.array([json.dumps(payload)]))

    def wait_message(self, channel: str, timeout_s: float,
                     expected_request_id=None) -> dict:
        return self._waiter.wait(timeout_s, expected_request_id)

    def deliver(self, event_id: str, payload: dict) -> None:
        if event_id == "capture_result":
            self._waiter.put(payload)


class MessageWaiter:
    """Channel waiter (camera capture_result)，按 request_id 匹配。

    不匹配的消息（如迟到的 warmup 响应）直接丢弃，防止串扰
    （2026-09-14 真机：单槽实现忽略 expected_request_id，warmup 响应
    迟到被正式 wait 误收 → KeyError: 'image_path'）。
    """

    def __init__(self):
        self._q = queue.Queue()

    def put(self, payload: dict) -> None:
        self._q.put(payload)

    def wait(self, timeout_s: float, expected_request_id=None) -> dict:
        deadline = time.monotonic() + float(timeout_s)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TaskError(f"timeout waiting for message after {timeout_s}s")
            try:
                payload = self._q.get(timeout=remaining)
            except queue.Empty:
                raise TaskError(f"timeout waiting for message after {timeout_s}s")
            if expected_request_id is None or \
                    str(payload.get("request_id", "")) == str(expected_request_id):
                return payload
            # 不匹配（迟到的其它请求响应）→ 丢弃，继续等


def write_result_txt(detection: dict, image_path: str, out_dir: str) -> str:
    """检测结果写文本文档：meter_latest.txt（与照片同名覆盖式）。"""
    import datetime

    numbers = detection.get("numbers", [])
    texts = detection.get("texts", [])
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, "meter_latest.txt")
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lines = [
        "仪表检测结果",
        f"时间：{now}",
        f"图片：{image_path}",
        "",
        f"数字读数（{len(numbers)} 个）：",
    ]
    lines += [f"  {i}. {n}" for i, n in enumerate(numbers, 1)]
    lines += ["", f"文本（{len(texts)} 条）："]
    lines += [f"  {i}. {t}" for i, t in enumerate(texts, 1)]
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    return path


def write_result_file(runner: "TaskRunner", path: str) -> str:
    status = runner.status()
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(status, fh, ensure_ascii=False, indent=2)
    return path


class TaskRunner:
    """Executes one meter detection pass. All IO goes through the transport."""

    def __init__(self, run_id: str, config: dict, transport, logger):
        self.run_id = run_id
        self.config = config
        self.transport = transport
        self.logger = logger
        self._status = {"run_id": run_id, "state": "RUNNING",
                        "numbers": [], "texts": [],
                        "results_file": None, "image": None, "error": None}

    def status(self) -> dict:
        return dict(self._status)

    def _set_status(self, **fields) -> None:
        self._status.update(fields)

    # ---- bridge 自愈（与 valve orchestration 同模式） ----

    def _bridge_healthz(self, timeout=2) -> bool:
        try:
            with urllib.request.urlopen(
                    f"{bridge_url(self.config)}/healthz", timeout=timeout) as resp:
                return json.loads(resp.read().decode()).get("status") == "ok"
        except Exception:  # noqa: BLE001
            return False

    def _bridge_state_fresh(self, timeout=5, max_age_s=5.0) -> bool:
        # bridge_tool 返回整个 body {"ok":..., "data":{...}}，stale 在 data 层
        try:
            body = self.transport.bridge_tool("get_state", {}, timeout_s=timeout)
            data = body.get("data", {}) if isinstance(body, dict) else {}
        except Exception:  # noqa: BLE001
            return False
        if data.get("stale", True):
            return False
        return float(data.get("last_age_s", 999)) < max_age_s

    def _restart_bridge(self) -> None:
        bridge_root = os.environ.get(
            "OCTOS_DORA_BRIDGE", "/home/HwHiAiUser/octos-deploy/octos-dora-bridge")
        stop_script = os.path.join(bridge_root, "scripts", "stop_bridge.sh")
        start_script = os.path.join(bridge_root, "scripts", "start_bridge.sh")
        if not os.path.isfile(start_script):
            raise TaskError(f"bridge start script not found: {start_script}")
        env = os.environ.copy()
        gosim_bin = os.environ.get(
            "GOSIM_BIN", "/home/HwHiAiUser/.conda/envs/gosim/bin")
        env["PATH"] = f"{gosim_bin}:{env.get('PATH', '')}"
        env["OCTOS_ROBOT"] = os.environ.get("OCTOS_ROBOT", "SO101_1.14x")
        env["SO101_BRIDGE_MODE"] = os.environ.get(
            "SO101_BRIDGE_MODE", "SO101_1.14x-hw")
        env["SO101_DORA_NAME"] = os.environ.get(
            "SO101_DORA_NAME", "SO101_1.14x")
        if os.path.isfile(stop_script):
            subprocess.run(["bash", stop_script], cwd=bridge_root, env=env,
                           capture_output=True, timeout=60)
        time.sleep(2)
        subprocess.Popen(["bash", start_script], cwd=bridge_root, env=env,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True)
        deadline = time.monotonic() + 180
        while time.monotonic() < deadline:
            if self._bridge_healthz() and self._bridge_state_fresh():
                self.logger.log("bridge restarted healthy")
                return
            time.sleep(3)
        raise TaskError("bridge 重启后未在 180s 内恢复健康")

    def _ensure_bridge_ready(self) -> None:
        if os.environ.get("VALVE_TASK_SKIP_BRIDGE_CHECK") == "1" \
                or os.environ.get("METER_SKIP_BRIDGE_CHECK") == "1":
            self.logger.log("bridge check skipped")
            return
        if self._bridge_healthz() and self._bridge_state_fresh():
            return
        self.logger.log("bridge unhealthy, restarting")
        self._restart_bridge()

    # ---- 运动 ----

    def _move_joints(self, joints: list[float]) -> None:
        self.transport.bridge_tool(
            "vendor.moveit.arm.move_to_joint_state",
            {"joints": joints, "control_source": "octos"})

    def _open_gripper(self) -> None:
        self.transport.bridge_tool("vendor.moveit.arm.gripper.open", {})

    def _start_cam_windows(self) -> None:
        """run 开始时在 20T 本地屏幕弹相机窗口（adora-nano-valve-operate 同机制）。

        ffplay 观众连 camera 节点的 PreviewServer(:8082/cam.mjpg) →
        camera 节点开始持续取帧：相机在机械扰动前起流、运动期坏帧被
        持续消费（2026-09-14 真机对照：valve 有观众 2 次成功，meter
        无观众 6 次平场）。窗口只是调试辅助，失败不阻断任务。
        """
        display = os.environ.get("VALVE_TASK_DISPLAY", ":0")
        env = dict(os.environ, DISPLAY=display)
        self._cam_procs = []
        try:
            subprocess.run(["pkill", "-f", "ffplay.*cam.mjpg"], check=False,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self._cam_procs.append(subprocess.Popen(
                ["ffplay", "-loglevel", "error", "-window_title", "WristCam",
                 "-fflags", "nobuffer", "-x", "640",
                 "http://127.0.0.1:8082/cam.mjpg"],
                env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                start_new_session=True))
        except Exception as exc:  # noqa: BLE001
            self.logger.log("cam window open failed", error=str(exc))

    def _stop_cam_windows(self) -> None:
        """run 结束（成功/失败/异常）关闭相机窗口（回收句柄防僵尸进程）。"""
        for proc in getattr(self, "_cam_procs", []):
            try:
                proc.terminate()
            except Exception:  # noqa: BLE001
                pass
        for proc in getattr(self, "_cam_procs", []):
            try:
                proc.wait(timeout=3)
            except Exception:  # noqa: BLE001
                pass
        try:
            subprocess.run(["pkill", "-f", "ffplay.*cam.mjpg"], check=False,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as exc:  # noqa: BLE001
            self.logger.log("cam window close failed", error=str(exc))

    def _wait_settle(self) -> None:
        """运动后固定驻留再起流，与 adora-nano-valve-operate 的 capture_settle_s 同机制。

        move_to_joint_state 返回后立即起流会撞上运动刚结束的线材应力/供电
        波动 → USB 起流数据错乱、彩色流平场（2026-09-14 真机排查：检测式
        settle ≈0s 连续失败，valve 固定 5s settle 两次成功）。
        """
        settle_s = float((self.config.get("arm") or {}).get("capture_settle_s", 5.0))
        if settle_s > 0:
            self.logger.log("settling before capture", seconds=settle_s)
            time.sleep(settle_s)

    # ---- 采集 ----

    def _capture(self) -> dict:
        # 照片直存结果目录（meter_latest.jpg 覆盖式，无 /tmp 中转）
        out = os.path.join(results_dir(self.config), "meter_latest.jpg")
        self.transport.send_message(None, "trigger",
                                    {"request_id": self.run_id, "out": out})
        result = self.transport.wait_message(
            "capture_result", CAMERA_TIMEOUT_S, self.run_id)
        if "error" in result:
            raise TaskError(f"camera error: {result['error']}")
        return result

    # ---- 终态自拆（dora 原生，与 valve 同模式） ----

    def _release_dataflow(self) -> None:
        if os.environ.get("METER_TASK_RELEASE") == "0":
            self.logger.log("release skipped (METER_TASK_RELEASE=0)")
            return
        delay_s = float(os.environ.get("METER_TASK_RELEASE_DELAY_S", "5.0"))
        self.logger.log("releasing dataflow", delay_s=delay_s)
        time.sleep(delay_s)
        # runner 线程里 sys.exit 只退线程，必须 os._exit 杀整个进程
        os._exit(0)

    # ---- 主流程 ----

    def _run(self) -> None:
        try:
            self._ensure_bridge_ready()
            # ffplay 观众先连上 camera 节点的 PreviewServer：相机在机械扰动
            # 前起流并被持续消费（adora-nano-valve-operate 同机制）
            self._start_cam_windows()
            # 与 adora-nano-valve-operate 的 MOVING_TO_DETECT 顺序一致：先开爪再运动。
            # 开爪在起流前，起流后不再有机械扰动（扰动窗口内起流会平场）
            if os.environ.get("METER_CAPTURE_ONLY") == "1":
                # For a manually positioned target, read the current wrist
                # view without moving an arm that may still be near hardware.
                self.logger.log("capture only; arm motion skipped")
            else:
                self.logger.log("opening gripper")
                self._open_gripper()
                target = initial_joints_rad(self.config)
                state = self.transport.bridge_tool("get_state", {})
                current = ((state.get("data") or {}).get("stream") or {}).get(
                    "joint_positions")
                if isinstance(current, list) and len(current) >= 5 and max(
                    abs(float(a) - float(b)) for a, b in zip(current[:5], target)
                ) <= 0.12:
                    self.logger.log("already at detect pose; skip redundant move")
                else:
                    self.logger.log("moving to detect pose")
                    self._move_joints(target)
            self._wait_settle()
            out_dir = results_dir(self.config)
            archived = os.path.join(out_dir, "meter_latest.jpg")
            os.makedirs(os.path.dirname(archived), exist_ok=True)
            offsets = ([] if os.environ.get("METER_CAPTURE_ONLY") == "1"
                       else scan_pan_offsets_deg(self.config))
            base_pan = math.radians(float(detect_pose_deg(self.config)["shoulder_pan"]))
            attempts = []
            for offset in [None, *offsets]:
                if offset is not None:
                    # Only rotate the shoulder pan. Keep the other live joints
                    # as measured, so a scan never replays a large arm pose.
                    state = self.transport.bridge_tool("get_state", {})
                    current = ((state.get("data") or {}).get("stream") or {}).get(
                        "joint_positions")
                    if not isinstance(current, list) or len(current) < 5:
                        raise TaskError("cannot read arm joints for meter scan")
                    target = [float(v) for v in current[:5]]
                    target[0] = base_pan + math.radians(offset)
                    self.logger.log("scanning meter", pan_offset_deg=offset)
                    self._move_joints(target)
                    self._wait_settle()
                self.logger.log("capturing")
                cap = self._capture()
                image_path = cap["image_path"]
                # The camera normally writes straight to meter_latest.jpg.
                # Copying that path onto itself raises SameFileError and used
                # to fail every read before the VLM call.
                if os.path.abspath(image_path) != os.path.abspath(archived):
                    shutil.copyfile(image_path, archived)
                self.logger.log("captured", image=image_path,
                                pan_offset_deg=offset)
                if os.environ.get("METER_CAPTURE_ONLY") == "1":
                    self._set_status(state="DONE", image=archived, error=None)
                    self.logger.log("capture only complete", image=archived)
                    return
                try:
                    detection = self.transport.detect(archived)
                    reading = six_digit_reading(detection)
                    attempts.append({"pan_offset_deg": offset,
                                     "reading": reading,
                                     "numbers": detection.get("numbers", [])})
                except Exception as exc:  # noqa: BLE001 - try another view
                    self.logger.log("meter VLM attempt failed", error=str(exc))
                    attempts.append({"pan_offset_deg": offset,
                                     "error": str(exc)})
                    continue
                if reading is None:
                    self.logger.log("incomplete meter digits; trying next view",
                                    numbers=detection.get("numbers", []))
                    continue
                # Normalize the successful reading to exactly one six-digit
                # string, whether VLM returned one string or six singletons.
                detection = {**detection, "numbers": [reading]}
                txt_path = write_result_txt(detection, archived, out_dir)
                self._set_status(state="DONE", numbers=[reading],
                                 texts=detection.get("texts", []),
                                 results_file=txt_path, image=archived,
                                 attempts=attempts, error=None)
                self.logger.log("task done", results_file=txt_path,
                                reading=reading, attempts=len(attempts))
                return
            self._set_status(image=archived, attempts=attempts)
            raise TaskError("VLM did not find one complete six-digit reading")
        except Exception as exc:  # noqa: BLE001
            self._set_status(state="FAILED", error=f"{type(exc).__name__}: {exc}")
            self.logger.log("task failed", error=str(exc))
        finally:
            self._stop_cam_windows()
            write_result_file(self, RESULT_FILE)
            try:
                self.transport.send_message(None, "done", {
                    "run_id": self.run_id, "state": self._status["state"]})
            except Exception:  # noqa: BLE001
                pass
            self._release_dataflow()


class RunLogger:
    """Minimal line logger (valve logutil 的轻量替代，写 stdout + 文件)。"""

    def __init__(self, run_id: str, base: str | None = None):
        self.run_id = run_id
        self.path = None
        if base:
            os.makedirs(base, exist_ok=True)
            self.path = os.path.join(base, "run.log")

    def log(self, event: str, **fields) -> None:
        line = f"[meter-task][{self.run_id}][{event}] " + \
            " ".join(f"{k}={v}" for k, v in fields.items()) if fields else \
            f"[meter-task][{self.run_id}][{event}]"
        print(line, flush=True)
        if self.path:
            with open(self.path, "a", encoding="utf-8") as fh:
                fh.write(line + "\n")


def new_run_id() -> str:
    import uuid

    return uuid.uuid4().hex[:24]


def main_loop(node) -> None:
    config = load_config()
    run_id = new_run_id()
    logger = RunLogger(run_id)
    logger.log("run accepted (start-on-boot)")
    transport = Transport(bridge_url(config), vlm_server(config), node)
    runner = TaskRunner(run_id, config, transport, logger)
    threading.Thread(target=runner._run, daemon=True).start()
    for event in node:
        if event["type"] != "INPUT":
            continue
        payload = json.loads(event["value"].to_pylist()[0])
        runner.transport.deliver(event["id"], payload)
    # 正常流程走不到这里（runner 终态后 os._exit）；输入源关闭等异常兜底
    os._exit(1)


def main() -> None:
    from dora import Node  # 下沉：本机无 dora

    main_loop(Node("orchestration"))


if __name__ == "__main__":
    main()
