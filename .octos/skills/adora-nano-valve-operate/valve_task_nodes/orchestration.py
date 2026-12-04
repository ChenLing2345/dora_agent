"""Closed-loop orchestrator: state machine + dora messaging + HTTP 8791."""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import threading
import time
import urllib.request

# NOTE: dora/pyarrow import 下沉（本机无 dora，单测走 FakeTransport 不触达 dora 层）

from valve_task_nodes.annotate import annotate
from valve_task_nodes.decision import decide
from valve_task_nodes.geometry import solve_press_joints
from valve_task_nodes.handle_visual_check import closed_right_handle
from valve_task_nodes.logutil import RunLogger, default_pictures_dir, new_run_id
from valve_task_nodes.opencv_valve import detect_valve as opencv_detect_valve
from valve_task_nodes.press_point import select_press_pixel_from_image
from valve_task_nodes.task_state import StateMachine, StepOutcome, TaskState

GLOBAL_DEADLINE_S = 600.0
BRIDGE_TIMEOUT_S = 60.0
DETECT_TIMEOUT_S = 70.0
CAMERA_TIMEOUT_S = float(os.environ.get("VALVE_TASK_CAMERA_TIMEOUT_S", "90.0"))
GEOMETRY_TIMEOUT_S = float(os.environ.get("VALVE_TASK_GEOMETRY_TIMEOUT_S", "40.0"))


class TaskError(Exception):
    """Any step failure inside the loop (bridge/detect/message timeout)."""


class MessageWaiter:
    """Blocks a run thread until the dora event loop delivers a message."""

    def __init__(self):
        self.cond = threading.Condition()
        self.value = None

    def deliver(self, value) -> None:
        with self.cond:
            self.value = value
            self.cond.notify_all()

    def wait(self, timeout_s: float, expected_request_id=None):
        deadline = time.monotonic() + timeout_s
        with self.cond:
            while True:
                if self.value is None:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TaskError("message timeout")
                    self.cond.wait(remaining)
                    if self.value is None:
                        continue
                value, self.value = self.value, None
                rid = value.get("request_id") if isinstance(value, dict) else None
                if expected_request_id is not None and rid != expected_request_id:
                    continue  # stale message from another run; keep waiting
                return value


class DoraHttpTransport:
    """Real transport: HTTP to 8768/8789, dora messages to camera/geometry."""

    def __init__(self, bridge_url: str, vlm_url: str, node):
        self.bridge_url = bridge_url.rstrip("/")
        self.vlm_url = vlm_url.rstrip("/")
        self.node = node
        self._waiters = {"capture": MessageWaiter(), "geometry": MessageWaiter()}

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
        boundary = "----valvetask"
        with open(image_path, "rb") as fh:
            data = fh.read()
        body = (f"--{boundary}\r\nContent-Disposition: form-data; name=\"file\"; "
                f"filename=\"rgb.jpg\"\r\nContent-Type: image/jpeg\r\n\r\n").encode() \
            + data + f"\r\n--{boundary}--\r\n".encode()
        req = urllib.request.Request(
            f"{self.vlm_url}/detect", data=body,
            headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
            method="POST")
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                return json.loads(resp.read().decode())
        except Exception as exc:  # noqa: BLE001
            raise TaskError(f"vlm detect failed: {exc}") from exc

    def send_message(self, node, output_id: str, payload: dict) -> None:
        import pyarrow as pa  # 下沉：本机无 dora/pyarrow

        self.node.send_output(output_id, pa.array([json.dumps(payload)]))

    def wait_message(self, channel: str, timeout_s: float,
                     expected_request_id=None) -> dict:
        return self._waiters[channel].wait(timeout_s, expected_request_id)

    def deliver(self, event_id: str, payload: dict) -> None:
        """Called from the dora event loop when a node message arrives."""
        if event_id == "capture_result":
            self._waiters["capture"].deliver(payload)
        elif event_id == "point3d":
            self._waiters["geometry"].deliver(payload)


def find_robot_config(skill_dir: str) -> str:
    """统一配置 valve_config.yaml 查找：env > ~/（20T 家目录）> 仓库根 > skill 目录。"""
    candidates = [
        os.environ.get("VALVE_ROBOT_CONFIG"),
        os.path.expanduser("~/valve_config.yaml"),
        os.path.join(os.path.dirname(skill_dir), "valve_config.yaml"),
        os.path.join(skill_dir, "valve_config.yaml"),
    ]
    for cand in candidates:
        if cand and os.path.isfile(cand):
            return cand
    raise FileNotFoundError("valve_config.yaml not found; set VALVE_ROBOT_CONFIG")


def load_task_config(skill_dir: str) -> dict:
    """Read valve_config.yaml: valve_task block + detect/travel arm poses."""
    import yaml

    with open(find_robot_config(skill_dir), encoding="utf-8") as fh:
        raw = yaml.safe_load(fh) or {}
    pose = (raw.get("arm") or {}).get("detect_pose_deg") or {}
    safe_pose = (raw.get("arm") or {}).get("safe_pose") or [0, -57.3, 57.3, 0, 0]
    if not isinstance(safe_pose, list) or len(safe_pose) != 5:
        raise ValueError("arm.safe_pose must contain five joint angles in degrees")
    order = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
    task = raw.get("valve_task") or {}
    detector_mode = str(task.get("detector_mode", "vlm")).strip().lower()
    if detector_mode not in ("vlm", "opencv"):
        raise ValueError("valve_task.detector_mode must be vlm or opencv")
    # I3: 行程必须落在物理安全范围，配置笔误（如 7.5m）拒绝启动而不是让臂压下去
    press_travel_m = float(task.get("press_travel_m", 0.075))
    approach_offset_m = float(task.get("approach_offset_m", 0.05))
    if not 0.01 <= press_travel_m <= 0.15:
        raise ValueError(
            f"valve_config.yaml press_travel_m={press_travel_m} "
            f"out of safe range [0.01, 0.15]")
    if not 0.01 <= approach_offset_m <= 0.1:
        raise ValueError(
            f"valve_config.yaml approach_offset_m={approach_offset_m} "
            f"out of safe range [0.01, 0.1]")
    # 运动到位后等臂停稳再拍摄（eye-in-hand 相机随臂运动，残余振动会糊片）；
    # 上限防配置笔误把闭环拖到全局超时
    capture_settle_s = float(task.get("capture_settle_s", 5.0))
    if not 0 <= capture_settle_s <= 30:
        raise ValueError(
            f"valve_config.yaml capture_settle_s={capture_settle_s} "
            f"out of safe range [0, 30]")
    # 本地屏幕相机窗口（20T 显示器），run 期间弹 WristCam/EnvCam，结束自动关
    _sw = task.get("show_cam_windows", True)
    show_cam_windows = (_sw if isinstance(_sw, bool)
                        else str(_sw).strip().lower() in ("1", "true", "yes", "on"))
    return {
        "initial_joints_rad": [math.radians(float(pose[n])) for n in order],
        "travel_joints_rad": [math.radians(float(v)) for v in safe_pose],
        # The observed travel pose is outside the current IK joint limits.
        # Until it is calibrated, never issue the older, unrelated safe_pose
        # automatically at the end of an observation task.
        "auto_return_to_travel_pose": task.get("auto_return_to_travel_pose") is True,
        "press_travel_m": press_travel_m,
        # A camera pixel/depth point and a collision-free arm trajectory need
        # physical validation at this workstation before any real press.
        "press_calibration_verified": task.get("press_calibration_verified") is True,
        "detector_mode": detector_mode,
        "approach_offset_m": approach_offset_m,
        "max_attempts": int(task.get("max_attempts", 1)),
        "capture_settle_s": capture_settle_s,
        "show_cam_windows": show_cam_windows,
        "bridge_url": os.environ.get("ARM_BRIDGE_URL", "http://127.0.0.1:8768"),
        "vlm_url": (os.environ.get("VALVE_SERVER")
                    or raw.get("vlm_server")
                    or "http://10.0.0.113:8789"),
        "hand_eye_file": task.get("hand_eye_file", ""),
        "model_xml": task.get("model_xml", ""),
        "motion_joint_tolerance_rad": float(task.get("motion_joint_tolerance_rad", 0.06)),
    }


def validate_run_params(params) -> dict:
    """Validate /run body; returns normalized params or raises ValueError.

    I1: dry_run 未知值会静默变成真实运动；max_attempts="abc" 会走
    int() TypeError 崩溃路径。非法输入一律 ValueError，由 do_POST 转 400。
    """
    if not isinstance(params, dict):
        raise ValueError("request body must be a JSON object")
    errors = []

    dry_run = params.get("dry_run", "none")
    if dry_run not in ("none", "arm", "full"):
        errors.append(f"dry_run must be none|arm|full, got {dry_run!r}")

    target_state = params.get("target_state", "open")
    if target_state not in ("open", "closed"):
        errors.append(f"target_state must be open|closed, got {target_state!r}")

    decision = params.get("decision", "rule")
    if decision not in ("rule", "vlm"):
        errors.append(f"decision must be rule|vlm, got {decision!r}")

    has_max_attempts = "max_attempts" in params
    max_attempts = params.get("max_attempts")
    if has_max_attempts:
        if isinstance(max_attempts, bool):
            errors.append(
                f"max_attempts must be a positive integer, got {max_attempts!r}")
        else:
            try:
                if isinstance(max_attempts, str):
                    if not max_attempts.isdigit():
                        raise ValueError("max_attempts string is not digits")
                elif isinstance(max_attempts, float) and not max_attempts.is_integer():
                    raise ValueError("max_attempts is not integer-valued")
                value = int(max_attempts)
                if value < 1:
                    raise ValueError("max_attempts must be >= 1")
            except (ValueError, TypeError):
                errors.append(
                    f"max_attempts must be a positive integer, got {max_attempts!r}")
            else:
                max_attempts = value

    if errors:
        raise ValueError("; ".join(errors))
    normalized = dict(params)
    normalized["target_state"] = target_state
    normalized["dry_run"] = dry_run
    normalized["decision"] = decision
    if has_max_attempts:
        normalized["max_attempts"] = max_attempts
    return normalized


def select_detection(detection: dict, object_type: str) -> dict:
    """Return the first object of the requested type from a VLM detection."""
    for obj in detection.get("valves", []):
        if obj.get("type") == object_type:
            return obj
    raise TaskError(f"no {object_type} detected")


class TaskRunner:
    """Executes one closed loop. All IO goes through the injected transport."""

    def __init__(self, run_id: str, params: dict, config: dict,
                 transport, logger: RunLogger):
        self.run_id = run_id
        self.params = params  # target_state/decision/max_attempts/dry_run
        self.config = config
        self.transport = transport
        self.logger = logger
        self.machine = StateMachine(int(params.get("max_attempts", config["max_attempts"])))
        self._status = {"run_id": run_id, "state": TaskState.IDLE,
                        "attempt": 0, "last_detection": None, "detail": {}, "error": None}
        self._done = threading.Event()
        self.round_no = 0
        self._last_cap = None
        self._last_detection = None
        self._last_valve_detection = None
        self._last_handle_detection = None
        self._last_detection_result = None
        self._point3d = None
        self._travel = 0.0
        self._closed_handle_evidence = None
        self._arm_started = False
        self._press_target = None
        self._press_pixel = None
        self._press_pixel_source = None

    def start(self) -> None:
        threading.Thread(target=self._run, daemon=True).start()

    def status(self) -> dict:
        with threading.Lock():
            return dict(self._status)

    def _set_status(self, **kv) -> None:
        self._status.update(kv)
        self._status["attempt"] = self.machine.attempt
        self.logger.write_status(self._status)

    def _advance(self, outcome) -> TaskState:
        old = self.machine.state
        new = self.machine.advance(outcome)
        self.logger.log(new, "state transition", from_state=old, to_state=new,
                        outcome=outcome)
        self._set_status(state=new)
        return new

    def _bridge_tool(self, verb: str, args: dict) -> dict:
        t0 = time.monotonic()
        try:
            return self.transport.bridge_tool(verb, args)
        finally:
            self.logger.log(self.machine.state, "bridge call", verb=verb,
                            elapsed_ms=round((time.monotonic() - t0) * 1000))

    def _bridge_healthz(self, timeout=2) -> bool:
        try:
            with urllib.request.urlopen(
                    f"{self.config['bridge_url']}/healthz", timeout=timeout) as resp:
                return json.loads(resp.read().decode()).get("status") == "ok"
        except Exception:  # noqa: BLE001
            return False

    def _bridge_state_fresh(self, timeout=5, max_age_s=5.0) -> bool:
        # transport.bridge_tool 返回整个 body {"ok":..., "data":{...}}，
        # stale/last_age_s 在 data 层（：直接查顶层恒 True
        # 误判 bridge 不健康 → 每次闭环都重启 bridge、臂被带回 SAFE_CONFIG）
        try:
            body = self.transport.bridge_tool("get_state", {}, timeout_s=timeout)
            data = body.get("data", {}) if isinstance(body, dict) else {}
        except Exception:  # noqa: BLE001
            return False
        if data.get("stale", True):
            return False
        return float(data.get("last_age_s", 999)) < max_age_s

    def _restart_bridge(self) -> None:
        """重启 bridge dataflow（stop/start 脚本内部精确清理，无自杀风险）。

        bridge 是 daemon 模式（coordinator 6112），stop_bridge.sh 按 UUID/
        name/PID 文件精确停止，不影响本闭环自己的 dora run coordinator。
        """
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
                self.logger.log(TaskState.IDLE, "bridge restarted healthy")
                return
            time.sleep(3)
        raise TaskError("bridge 重启后未在 180s 内恢复健康")

    def _ensure_bridge_ready(self) -> None:
        """任务开始前确保 bridge 健康（healthz + get_state 新鲜度）。

        bridge 启动时机械臂会先到 SAFE_CONFIG，随后闭环状态机再运动到
        detect-pose（MOVING_TO_DETECT）。
        """
        if self.params.get("dry_run") == "full":
            return
        if os.environ.get("VALVE_TASK_SKIP_BRIDGE_CHECK") == "1":
            self.logger.log(TaskState.IDLE,
                            "bridge check skipped (VALVE_TASK_SKIP_BRIDGE_CHECK=1)")
            return
        if self._bridge_healthz() and self._bridge_state_fresh():
            return
        self.logger.log(TaskState.IDLE, "bridge unhealthy, restarting")
        self._restart_bridge()

    @staticmethod
    def _extract_joint_positions(payload: dict) -> list[float]:
        candidates = [
            payload,
            payload.get("data", {}) if isinstance(payload, dict) else {},
            (payload.get("data", {}) or {}).get("stream", {}) if isinstance(payload, dict) else {},
            payload.get("stream", {}) if isinstance(payload, dict) else {},
        ]
        for candidate in candidates:
            if not isinstance(candidate, dict):
                continue
            joints = candidate.get("joint_positions")
            if isinstance(joints, list) and len(joints) >= 5:
                return [float(v) for v in joints[:5]]
        raise TaskError("no live joint state available from bridge")

    def _current_joints(self) -> list[float]:
        return self._extract_joint_positions(self._bridge_tool("get_state", {}))

    def _press_model_xml(self) -> str:
        """MJCF model path for the press IK: config override, else the env var
        injected by the dataflow YAML (same file the geometry node uses)."""
        path = self.config.get("model_xml") or os.environ.get("VALVE_MODEL_XML", "")
        if not path:
            raise TaskError("model_xml not configured for press IK")
        return path

    def _accept_if_target_reached_after_timeout(self, joints, error: TaskError) -> bool:
        text = str(error)
        if "BRIDGE_TIMEOUT" not in text and "motion did not complete" not in text:
            return False
        current = self._current_joints()
        tolerance = float(self.config.get("motion_joint_tolerance_rad", 0.06))
        max_delta = max(abs(float(a) - float(b)) for a, b in zip(current[:5], joints[:5]))
        if max_delta > tolerance:
            self.logger.log(self.machine.state, "move timeout not accepted",
                            max_delta_rad=round(max_delta, 4),
                            tolerance_rad=round(tolerance, 4),
                            current=[round(v, 4) for v in current[:5]],
                            target=[round(float(v), 4) for v in joints[:5]])
            return False
        self.logger.log(self.machine.state, "move timeout accepted; joints reached",
                        max_delta_rad=round(max_delta, 4),
                        tolerance_rad=round(tolerance, 4))
        self._bridge_tool("robot.release_control", {"control_source": "octos"})
        return True

    def _move_joints(self, joints, *, move_in_arm_dry_run=False) -> None:
        if self.params.get("dry_run") == "full":
            self.logger.log(self.machine.state, "dry_run skip move_to_joint_state",
                            joints=[round(j, 3) for j in joints])
            return
        if not move_in_arm_dry_run and self.params.get("dry_run") == "arm":
            self.logger.log(self.machine.state, "dry_run skip move_to_joint_state",
                            joints=[round(j, 3) for j in joints])
            return
        try:
            self._bridge_tool(
                "vendor.moveit.arm.move_to_joint_state",
                {"joints": joints, "control_source": "octos"})
        except TaskError as exc:
            if self._accept_if_target_reached_after_timeout(joints, exc):
                return
            raise

    def _move_pose(self, position) -> None:
        if self.params.get("dry_run") in ("arm", "full"):
            self.logger.log(self.machine.state, "dry_run skip move_to_pose",
                            position=[round(v, 3) for v in position])
            return
        self._bridge_tool(
            "vendor.moveit.arm.move_to_pose",
            {"pose": {"position": position, "orientation": [1, 0, 0, 0]},
             "control_source": "octos"})

    def _capture(self) -> dict:
        if self.params.get("dry_run") == "full":
            return {"request_id": self.run_id,
                    "image_path": os.environ.get("VALVE_TASK_FAKE_IMAGE", "/tmp/valve_task/rgb.jpg"),
                    "depth_path": os.environ.get("VALVE_TASK_FAKE_DEPTH", "/tmp/valve_task/depth.npy"),
                    "intrinsics": {"fx": 400.0, "fy": 400.0, "cx": 320.0, "cy": 240.0,
                                   "width": 640, "height": 480},
                    "width": 640, "height": 480,
                    "depth_valid_ratio": 1.0}
        settle_s = float(self.config.get("capture_settle_s", 5.0))
        if settle_s > 0:
            self.logger.log(self.machine.state, "settling before capture",
                            seconds=settle_s)
            time.sleep(settle_s)
        self.transport.send_message(None, "trigger", {"request_id": self.run_id})
        result = self.transport.wait_message("capture", CAMERA_TIMEOUT_S, self.run_id)
        if "error" in result:
            raise TaskError(f"camera error: {result['error']}")
        return result

    def _detect(self, image_path: str) -> dict:
        t0 = time.monotonic()
        if self.config.get("detector_mode") == "opencv":
            result = opencv_detect_valve(image_path)
            self.logger.log(self.machine.state, "opencv detect call",
                            elapsed_ms=round((time.monotonic() - t0) * 1000),
                            **result.get("opencv", {}))
        else:
            try:
                result = self.transport.detect(image_path)
            finally:
                self.logger.log(self.machine.state, "vlm detect call",
                                elapsed_ms=round((time.monotonic() - t0) * 1000))
        valves = result.get("valves", [])
        if not valves:
            raise TaskError("no valve detected (check detect pose / camera view)")
        return result

    def _crosscheck_handle(self, det: dict, image_path: str) -> dict:
        """Use the visible orange bar to correct VLM state and press pixel.

        The VLM occasionally labels the horizontal orange handle as open/down
        and places its press pixel on the valve body. This check is specific to
        the known contest fixture. Absence of the bar is not proof of open.
        """
        valve = select_detection(det, "valve")
        evidence = closed_right_handle(image_path, valve.get("bbox"))
        self._closed_handle_evidence = evidence
        if evidence is None:
            self.logger.log(self.machine.state, "orange handle not confirmed",
                            vlm_state=valve.get("state"))
            return det
        old_state = valve.get("state")
        valve["state"] = "closed"
        valve["handle_orientation"] = "right"
        try:
            handle = select_detection(det, "handle")
        except TaskError:
            handle = {"type": "handle"}
            det.setdefault("valves", []).append(handle)
        handle.update({"bbox": evidence["bbox"],
                       "centroid_px": evidence["centroid_px"],
                       "operation_px": evidence["centroid_px"],
                       "handle_orientation": "right"})
        det["visual_crosscheck"] = {"evidence": "orange_horizontal_handle",
                                    "vlm_state": old_state, **evidence}
        self.logger.log(self.machine.state, "orange handle confirmed",
                        vlm_state=old_state, corrected_state="closed", **evidence)
        return det

    def _confirm_open_with_fresh_capture(self) -> None:
        """Require a second camera frame before accepting VLM-only open."""
        if self._closed_handle_evidence is not None:
            return
        if self._last_valve_detection.get("state") != "open":
            return
        self.logger.log(self.machine.state, "confirming open in fresh frame")
        cap = self._capture()
        det = self._crosscheck_handle(self._detect(cap["image_path"]),
                                      cap["image_path"])
        self.round_no += 1
        self._save_asset_safe(self.round_no, "rgb.jpg", cap["image_path"])
        self._save_pictures_safe(self.round_no, "rgb.jpg", cap["image_path"])
        self._save_asset_safe(self.round_no, "detections.json",
                              self._write_tmp_json(det))
        self._save_annotated_safe(cap["image_path"], det)
        self._last_cap = cap
        self._last_detection_result = det
        self._last_valve_detection = select_detection(det, "valve")
        self._last_handle_detection = select_detection(det, "handle")
        self._last_detection = self._last_handle_detection
        if self._closed_handle_evidence is not None:
            self.logger.log(self.machine.state,
                            "open claim rejected by fresh-frame handle evidence")
        else:
            self.logger.log(self.machine.state, "open repeated in fresh frame",
                            valve_state=self._last_valve_detection.get("state"))

    def _save_asset_safe(self, round_no: int, kind: str, src_path: str) -> None:
        """Debug asset archiving must never break the loop (spec 13.3)."""
        try:
            self.logger.save_asset(round_no, kind, src_path)
        except (FileNotFoundError, OSError) as exc:
            self.logger.log(self.machine.state, "asset save skipped",
                            kind=kind, error=str(exc))

    def _save_pictures_safe(self, round_no: int, kind: str, src_path: str) -> None:
        """Flat copy into ~/Pictures for human viewing; never break the loop."""
        try:
            self.logger.save_pictures_asset(kind, src_path)
        except (FileNotFoundError, OSError) as exc:
            self.logger.log(self.machine.state, "pictures copy skipped",
                            kind=kind, error=str(exc))

    def _save_annotated_safe(self, image_path: str, det: dict) -> None:
        """生成 VLM 标注图：归档进 logs round 目录 + 平铺到 Pictures。

        标注失败只记日志（如采集图不可读），不影响闭环。
        """
        try:
            ann_path = str(self.logger.run_dir / f"round-{self.round_no}"
                           / "annotated.jpg")
            annotate(image_path, det, ann_path)
            self._save_pictures_safe(self.round_no, "annotated.jpg", ann_path)
        except Exception as exc:  # noqa: BLE001 - viewing convenience only
            self.logger.log(self.machine.state, "annotation skipped",
                            error=str(exc))

    def _start_cam_windows(self) -> None:
        """run 开始时在 20T 本地屏幕弹双路相机窗口（WristCam/EnvCam）。"""
        if not self.config.get("show_cam_windows", True):
            return
        display = os.environ.get("VALVE_TASK_DISPLAY", ":0")
        env = dict(os.environ, DISPLAY=display)
        self._cam_procs = []
        try:
            subprocess.run(["pkill", "-f", "ffplay.*cam.mjpg"], check=False,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            for title, url in (("WristCam", "http://127.0.0.1:8082/cam.mjpg"),
                               ("EnvCam", "http://127.0.0.1:8081/cam.mjpg")):
                self._cam_procs.append(subprocess.Popen(
                    ["ffplay", "-loglevel", "error", "-window_title", title,
                     "-fflags", "nobuffer", "-x", "640", url],
                    env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    start_new_session=True))
        except Exception as exc:  # noqa: BLE001 - 窗口只是调试辅助
            self.logger.log(self.machine.state, "cam windows open failed",
                            error=str(exc))
        else:
            self.logger.log(self.machine.state, "cam windows opened")

    def _stop_cam_windows(self) -> None:
        """run 结束（成功/失败/异常）关闭相机窗口（回收句柄防僵尸进程）。"""
        if not self.config.get("show_cam_windows", True):
            return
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
            self.logger.log(self.machine.state, "cam windows closed")
        except Exception as exc:  # noqa: BLE001
            self.logger.log(self.machine.state, "cam windows close failed",
                            error=str(exc))

    def _open_gripper_safe(self, context: str) -> None:
        """松开夹爪收尾；dry_run 跳过，失败只记日志不改变闭环结果。"""
        if self.params.get("dry_run") in ("arm", "full"):
            return
        try:
            self._bridge_tool("vendor.moveit.arm.gripper.open", {})
        except Exception as exc:  # noqa: BLE001
            self.logger.log(self.machine.state, "gripper open failed",
                            context=context, error=str(exc))

    def _release_dataflow(self) -> None:
        """终态后延迟数秒（给 main 轮询 /status 的窗口）再退出，释放相机。

        谁占用谁释放，且走 dora 原生机制：
        1. 本节点退出 → dora daemon 级联停 camera/geometry 节点
           → camera_node 进程退出、Gemini335 SDK pipeline 释放
        2. keepalive 感知 /status 不可达后自行退出 → 唯一 source 全灭
           → dora run 判 AllInputsClosed 自拆整个 dataflow
        全程零 pkill。

        必须用 os._exit（进程级立即退出）：本函数跑在 runner 线程里，
        sys.exit 只结束线程，HTTP server 主线程仍在，进程不会退出。

        VALVE_TASK_RELEASE=0 时跳过（单元测试/调试用）。
        """
        if os.environ.get("VALVE_TASK_RELEASE") == "0":
            self.logger.log(TaskState.DONE, "release skipped (VALVE_TASK_RELEASE=0)")
            return
        delay_s = float(os.environ.get("VALVE_TASK_RELEASE_DELAY_S", "5.0"))
        self.logger.log(TaskState.DONE, "releasing dataflow", delay_s=delay_s)
        time.sleep(delay_s)
        os._exit(0)

    def _fail(self, reason: str) -> None:
        self.logger.log(self.machine.state, "failure", reason=reason)
        self._set_status(error=reason)
        # 安全方向：PRESSING 已闭爪，回位前必须先尝试开爪，避免闭爪拖拽手柄。
        # 开爪失败不阻断回位流程（仅记日志）。
        self._open_gripper_safe("fail")
        try:
            self._move_joints(self.config["initial_joints_rad"])
            self.logger.log(self.machine.state, "returned to detect pose after failure")
        except Exception as exc:  # noqa: BLE001
            self.logger.log(self.machine.state, "return failed, estop", error=str(exc))
            self._set_status(error=f"{reason}; return failed: {exc}; arm position unknown")
            if self.params.get("dry_run") not in ("arm", "full"):
                try:
                    self._bridge_tool("robot.estop", {})
                except Exception:  # noqa: BLE001
                    pass
        self._advance(StepOutcome.FAILED)
        self.logger.log(TaskState.FAILED, "loop finished",
                        total_rounds=self.round_no, attempts=self.machine.attempt)
        self._done.set()

    def _run(self) -> None:
        deadline = time.monotonic() + GLOBAL_DEADLINE_S
        self._ensure_bridge_ready()
        self._start_cam_windows()
        try:
            self._advance(StepOutcome.OK)  # IDLE -> MOVING_TO_DETECT
            # 检测位是观察位姿：先开爪，避免夹爪遮挡 eye-in-hand 相机视野
            self._open_gripper_safe("start")
            # detect-pose 运动即使在 arm 模式也执行（arm = 去检测位+采集识别，
            # 仅跳过按压相关运动；main 不再替闭环摆位）
            # The operator has already placed the arm in the front-facing
            # detect posture.  A redundant tiny MoveIt goal can time out
            # without moving (the hardware feedback is within ~0.07 rad),
            # blocking the actual valve operation.  Photograph directly when
            # the observed joints are already close to that pose.
            current = self._current_joints()
            detect_error = max(abs(a - b) for a, b in zip(
                current, self.config["initial_joints_rad"]))
            if detect_error <= 0.08:
                self.logger.log(TaskState.MOVING_TO_DETECT,
                                "already at detect pose; skip redundant move",
                                max_delta_rad=round(detect_error, 4))
            else:
                self._move_joints(self.config["initial_joints_rad"],
                                  move_in_arm_dry_run=True)
            self._arm_started = self.params.get("dry_run") != "full"
            while not self._done.is_set():
                if time.monotonic() > deadline:
                    raise TaskError("global deadline exceeded")
                state = self.machine.state
                if state == TaskState.MOVING_TO_DETECT:
                    self._advance(StepOutcome.OK)
                elif state == TaskState.CAPTURING:
                    self.round_no += 1
                    cap = self._capture()
                    self._save_asset_safe(self.round_no, "rgb.jpg", cap["image_path"])
                    self._save_asset_safe(self.round_no, "depth.npy", cap["depth_path"])
                    self._save_pictures_safe(self.round_no, "rgb.jpg", cap["image_path"])
                    self._last_cap = cap
                    self.logger.log(state, "captured",
                                    width=cap.get("width"), height=cap.get("height"),
                                    depth_valid_ratio=round(cap.get("depth_valid_ratio", 0), 3))
                    self._advance(StepOutcome.OK)
                elif state == TaskState.DETECTING:
                    det = self._crosscheck_handle(
                        self._detect(self._last_cap["image_path"]),
                        self._last_cap["image_path"])
                    self._last_valve_detection = select_detection(det, "valve")
                    if self._last_valve_detection.get("state") == "open":
                        self._last_detection_result = det
                        self._confirm_open_with_fresh_capture()
                        det = self._last_detection_result
                    self._last_detection_result = det
                    self._last_valve_detection = select_detection(det, "valve")
                    self._last_handle_detection = select_detection(det, "handle")
                    self._last_detection = self._last_handle_detection
                    press_pixel = select_press_pixel_from_image(
                        self._last_cap["image_path"], self._last_handle_detection)
                    self._press_pixel = press_pixel["press_px"]
                    self._press_pixel_source = press_pixel["source"]
                    self._last_handle_detection["press_px"] = self._press_pixel
                    self._last_handle_detection["press_source"] = self._press_pixel_source
                    self._save_asset_safe(self.round_no, "detections.json",
                                          self._write_tmp_json(det))
                    self._save_annotated_safe(self._last_cap["image_path"], det)
                    self.logger.log(state, "detected",
                                    valve_state=self._last_valve_detection.get("state"),
                                    orientation=self._last_handle_detection.get("handle_orientation"),
                                    centroid_px=self._last_handle_detection.get("centroid_px"),
                                    press_px=self._press_pixel,
                                    press_source=self._press_pixel_source,
                                    handle_px_length=self._last_handle_detection.get("handle_px_length"))
                    self._set_status(last_detection=self._last_detection)
                    self._advance(StepOutcome.OK)
                elif state == TaskState.COMPUTING_3D:
                    if self.params.get("dry_run") == "full":
                        joints = [0.0] * 5  # bridge not running in full dry-run
                    else:
                        # 必须用 _extract_joint_positions：真实 bridge 的
                        # joint_positions 在 data.stream 层；按
                        # data.joint_positions 直接取会恒得默认零位，
                        # FK 恒在默认姿态（3D 点差 0.27m）
                        joints = self._extract_joint_positions(
                            self._bridge_tool("get_state", {}))
                    self.transport.send_message(
                        None, "compute_request",
                        {"request_id": self.run_id,
                         "centroid_px": self._press_pixel,
                         "depth_path": self._last_cap["depth_path"],
                         "rgb_image_path": self._last_cap["image_path"],
                         "debug_output_dir": default_pictures_dir(),
                         "intrinsics": self._last_cap["intrinsics"],
                         "joint_positions": joints})
                    geo = self.transport.wait_message(
                        "geometry", GEOMETRY_TIMEOUT_S, self.run_id)
                    if "error" in geo:
                        raise TaskError(f"geometry error: {geo['error']}")
                    self._point3d = geo
                    self.logger.log(state, "point3d",
                                    position=[round(v, 4) for v in geo["position"]],
                                    **geo.get("quality", {}))
                    self._advance(StepOutcome.OK)
                elif state == TaskState.DECIDING:
                    d = decide(
                        self.params.get("decision", "rule"),
                        self._last_valve_detection.get("state"),
                        self.config["press_travel_m"],
                        self._last_cap["image_path"], self._last_detection_result,
                        self.params["target_state"], self.config["vlm_url"])
                    self._save_asset_safe(
                        self.round_no, "decision.json",
                        self._write_tmp_json({"decision_type": d.decision_type,
                                              "press": d.press,
                                              "travel_m": d.travel_m,
                                              "fallback": d.fallback}))
                    self.logger.log(state, "decision",
                                    decision_type=d.decision_type, press=d.press,
                                    travel_m=d.travel_m, fallback=d.fallback)
                    if self.params.get("dry_run") == "arm":
                        self.machine.mark_done()
                        self._set_status(
                            state=TaskState.DONE,
                            detail={"preview_only": True,
                                    "valve_state": self._last_valve_detection.get("state"),
                                    "would_press": d.press,
                                    "planned_travel_m": d.travel_m,
                                    "press_px": self._press_pixel,
                                    "press_source": self._press_pixel_source,
                                    "point3d": self._point3d})
                        self.logger.log(TaskState.DONE,
                                        "observation preview complete; no press",
                                        valve_state=self._last_valve_detection.get("state"),
                                        would_press=d.press)
                        self._done.set()
                        break
                    if not d.press:
                        self.machine.mark_done()
                        self._open_gripper_safe("done")
                        self._set_status(state=TaskState.DONE)
                        self.logger.log(TaskState.DONE, "target already open, no press")
                        self.logger.log(TaskState.DONE, "loop finished",
                                        total_rounds=self.round_no,
                                        attempts=self.machine.attempt)
                        self._done.set()
                        break
                    if not self.config.get("press_calibration_verified", False):
                        raise TaskError(
                            "real press disabled: handle 3D calibration and wood-board "
                            "clearance must be revalidated after the reported collision")
                    if self._press_pixel_source != "orange_mask":
                        raise TaskError("real press disabled: orange handle tail not confirmed")
                    self._travel = d.travel_m
                    self._advance(StepOutcome.OK)
                elif state == TaskState.APPROACHING:
                    x, y, z = self._point3d["position"]
                    approach_target = [x, y, z + self.config["approach_offset_m"]]
                    self._press_target = [x, y,
                                          approach_target[2] - self._travel]
                    # The 5-DOF SO-101 cannot reliably satisfy the fixed
                    # quaternion imposed by bridge move_to_pose. Solve the
                    # pinch-site position in joint space for *both* stages
                    # before moving. An unreachable press is rejected early.
                    if self.params.get("dry_run") not in ("arm", "full"):
                        current = self._current_joints()
                        approach_joints = solve_press_joints(
                            current, approach_target, self._press_model_xml())
                        press_preview = solve_press_joints(
                            approach_joints, self._press_target,
                            self._press_model_xml())
                        self.logger.log(state, "joint-space targets reachable",
                                        approach_joints=[round(v, 4) for v in approach_joints],
                                        press_joints=[round(v, 4) for v in press_preview])
                        self._move_joints(approach_joints)
                    self.logger.log(state, "approached",
                                    position=[round(v, 4) for v in approach_target])
                    self._advance(StepOutcome.OK)
                elif state == TaskState.PRESSING:
                    if self.params.get("dry_run") not in ("arm", "full"):
                        self._bridge_tool("vendor.moveit.arm.gripper.close", {})
                    x, y, z = self._point3d["position"]
                    target_z = self._press_target[2]
                    if self.params.get("dry_run") in ("arm", "full"):
                        self.logger.log(state, "dry_run skip press",
                                        target_z=round(target_z, 4))
                    else:
                        # 方案A：锁定 wrist_roll 的关节空间下压。DE IK 对姿态
                        # 无约束（wrist_roll 对 pinch 位置影响 <=1.5cm），
                        # approach/press 两次独立求解会让第 5 关节中途旋转、
                        # 把手柄扭偏导致压不到位。
                        joints = solve_press_joints(
                            self._current_joints(), [x, y, target_z],
                            self._press_model_xml())
                        self._move_joints(joints)
                        self.logger.log(state, "pressed", travel_m=self._travel,
                                        target_z=round(target_z, 4),
                                        joints=[round(v, 4) for v in joints])
                    self._advance(StepOutcome.OK)
                elif state == TaskState.RETURNING:
                    # 按压时已闭爪：回检测位复核前先开爪，照片不被夹爪遮挡
                    self._open_gripper_safe("verify")
                    self._move_joints(self.config["initial_joints_rad"])
                    self.logger.log(state, "returned to detect pose")
                    self._advance(StepOutcome.OK)
                elif state == TaskState.VERIFYING:
                    self.round_no += 1
                    cap = self._capture()
                    # 平铺图片与标注也要覆盖式更新（用户发现：
                    # current_rgb.jpg/current_annotated.jpg 停在第一轮——
                    # VERIFYING 原先只存 round 资产，重试轮图片不落平铺目录；
                    # 深度图每轮由几何节点写所以有更新）
                    self._save_asset_safe(self.round_no, "rgb.jpg", cap["image_path"])
                    self._save_pictures_safe(self.round_no, "rgb.jpg", cap["image_path"])
                    self._last_cap = cap
                    det = self._crosscheck_handle(self._detect(cap["image_path"]),
                                                  cap["image_path"])
                    self._last_detection_result = det
                    self._save_asset_safe(self.round_no, "detections.json",
                                          self._write_tmp_json(det))
                    self._save_annotated_safe(cap["image_path"], det)
                    self._last_valve_detection = select_detection(det, "valve")
                    try:
                        self._last_handle_detection = select_detection(det, "handle")
                        self._last_detection = self._last_handle_detection
                    except TaskError:
                        self._last_detection = self._last_valve_detection
                    new_state = self._last_valve_detection.get("state")
                    if new_state == "open":
                        self._confirm_open_with_fresh_capture()
                        new_state = self._last_valve_detection.get("state")
                    self.logger.log(state, "verify result", attempt=self.machine.attempt + 1,
                                    valve_state=new_state)
                    self._set_status(last_detection=self._last_detection)
                    if new_state == self.params["target_state"]:
                        outcome = StepOutcome.DETECTED_OPEN
                    else:
                        outcome = StepOutcome.DETECTED_NOT_OPEN
                    final = self._advance(outcome)
                    if final in (TaskState.DONE, TaskState.FAILED):
                        if final == TaskState.FAILED:
                            self._set_status(
                                detail={"rounds": self.round_no},
                                error="max attempts reached, valve still not open")
                        else:
                            # 按压流程已闭爪，结束前松开，避免离开时拖拽手柄
                            self._open_gripper_safe("done")
                            self._set_status(detail={"rounds": self.round_no})
                        self.logger.log(final, "loop finished",
                                        total_rounds=self.round_no,
                                        attempts=self.machine.attempt)
                        self._done.set()
                else:
                    raise TaskError(f"unexpected state {state}")
        except Exception as exc:  # noqa: BLE001
            self._fail(f"{type(exc).__name__}: {exc}")
        finally:
            self._stop_cam_windows()
            if self._arm_started and self.config.get("auto_return_to_travel_pose", False):
                try:
                    self._open_gripper_safe("travel")
                    self._move_joints(self.config["travel_joints_rad"],
                                      move_in_arm_dry_run=True)
                    self.logger.log(self.machine.state, "arm returned to travel pose")
                except Exception as exc:  # noqa: BLE001
                    reason = f"arm travel pose failed: {exc}; do not navigate"
                    self.logger.log(self.machine.state, "failure", reason=reason)
                    self._set_status(state=TaskState.FAILED,
                                     error=f"{self._status.get('error') or ''}; {reason}")
            elif self._arm_started:
                self.logger.log(self.machine.state,
                                "automatic travel return disabled; arm remains at observed pose")
            # 终态收尾（exit 前完成）：结果文件（octos wrapper 读取回传）
            # + done 广播（keepalive 收到后退出 → dora run 自拆）
            write_result_file(self, _result_file_path())
            try:
                self.transport.send_message(None, "done", {
                    "run_id": self.run_id,
                    "state": str(self.status()["state"]),
                })
            except Exception:  # noqa: BLE001
                pass
            # 拆 dataflow 释放相机（谁占用谁释放，dora 原生级联）
            self._release_dataflow()

    def _write_tmp_json(self, payload: dict) -> str:
        import tempfile
        fd, path = tempfile.mkstemp(suffix=".json")
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            json.dump(payload, fh, ensure_ascii=False, indent=2)
        return path


def _result_file_path() -> str:
    return os.environ.get("VALVE_TASK_RESULT_FILE", "/tmp/valve_task_result.json")


PARAMS_FILE = "/tmp/valve_task_params.json"


def _params_from_env() -> dict:
    """任务参数读取：VALVE_TASK_PARAMS（JSON env，调试用）> PARAMS_FILE 文件
    > 默认。octos 工具 wrapper 写入 PARAMS_FILE——dora run 不把父进程 env
    传给节点。"""
    raw = os.environ.get("VALVE_TASK_PARAMS")
    if raw is None:
        try:
            with open(PARAMS_FILE, encoding="utf-8") as fh:
                raw = fh.read()
        except OSError:
            raw = "{}"
    try:
        params = json.loads(raw or "{}")
    except json.JSONDecodeError:
        params = {}
    return validate_run_params(params)


def write_result_file(runner: "TaskRunner", path: str) -> str:
    """终态结果写入文件（octos 工具 wrapper 读此文件回传结构化结果）。"""
    status = dict(runner.status())
    status["rounds"] = runner.round_no
    status["attempts"] = runner.machine.attempt
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(status, fh, ensure_ascii=False, indent=2)
    return path


def main_loop(node) -> None:
    """启动即跑：dataflow 起来即执行一轮闭环。

    octos 调工具 = dora run 本 dataflow；参数经 VALVE_TASK_PARAMS（JSON env）。
    任务终态后由 runner 线程写结果文件 + 广播 done + os._exit（dora 原生
    级联拆除）；本循环只负责分发 dora 消息，进程由 runner 线程终止。
    """
    skill_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    config = load_task_config(skill_dir)
    params = _params_from_env()
    run_id = new_run_id()
    logger = RunLogger(run_id)
    logger.log(TaskState.IDLE, "run accepted (start-on-boot)",
               target_state=params.get("target_state"),
               decision=params.get("decision", "rule"),
               max_attempts=params.get("max_attempts"),
               dry_run=params.get("dry_run", "none"))
    transport = DoraHttpTransport(config["bridge_url"], config["vlm_url"], node)
    runner = TaskRunner(run_id, params, config, transport, logger)
    runner.start()
    for event in node:
        if event["type"] != "INPUT":
            continue
        payload = json.loads(event["value"].to_pylist()[0])
        runner.transport.deliver(event["id"], payload)
    # 正常流程走不到这里（runner 终态后 os._exit 终止进程）；
    # 输入源关闭等异常情况下兜底退出
    os._exit(1)


def main() -> None:
    from dora import Node  # 下沉：本机无 dora

    main_loop(Node("orchestration"))


if __name__ == "__main__":
    main()
