"""Object operate-loop orchestration node: start-on-boot single-pass task.

启动即跑：dataflow 起来即执行一轮可乐识别抓取放置闭环（与 meter/valve
同架构，spec §4 状态机）。终态后写结果文件 + 广播 done + os._exit
（dora 原生级联自拆，相机释放）。

无运行时参数（octos 调 object_operate_loop 不传参），配置来自
object_config.yaml（OBJECT_ROBOT_CONFIG 环境变量优先）。
"""
from __future__ import annotations

import json
import math
import os
import queue
import shutil
import subprocess
import threading
import time
import urllib.request

from object_task_nodes import grasp_geometry

# NOTE: dora/pyarrow import 下沉到 main_loop（本机无 dora，单测走 FakeTransport）

ARM_JOINT_ORDER = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
CAMERA_TIMEOUT_S = 120.0
DETECT_TIMEOUT_S = 300.0
PLAN_TIMEOUT_S = 300.0
BRIDGE_TIMEOUT_S = 60.0
DETECT_RETRIES = 2  # 检测为空时的重试次数（合计最多 3 次）
PARAMS_FILE = "/tmp/object_task_params.json"  # octos wrapper 写入（valve 同机制）


class TaskError(Exception):
    pass


def skill_dir() -> str:
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def find_config() -> str | None:
    candidates = [
        os.environ.get("OBJECT_ROBOT_CONFIG"),
        os.path.expanduser("~/object_config.yaml"),
        os.path.join(skill_dir(), "object_config.yaml"),
        os.path.join(os.path.dirname(skill_dir()), "object_config.yaml"),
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
    return _env_or_config(config, "OBJECT_SERVER", "vlm_server",
                          "http://10.0.0.113:8789")


def results_dir(config: dict) -> str:
    return os.path.expanduser(_env_or_config(
        config, "OBJECT_RESULTS_DIR", "results_dir",
        os.path.join("~", "Pictures", "object_results")))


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


def parse_params(raw: str) -> dict:
    """OBJECT_TASK_PARAMS（JSON）解析：phase / target_object / dry_run / max_attempts。

    只保留合法键（解析失败/非法值 → 该键缺席，消费方回退 config/默认值）；
    dry_run 枚举校验（detect/arm/none）；max_attempts 解析处 clamp ≥1
    （fix round 2 同款语义，参数路径）。
    """
    try:
        parsed = json.loads(raw or "{}")
    except (json.JSONDecodeError, TypeError, ValueError):
        parsed = {}
    if not isinstance(parsed, dict):
        parsed = {}
    params = {}
    if parsed.get("phase") in ("pick", "place", "full"):
        params["phase"] = parsed["phase"]
    elif "phase" in parsed:
        params["phase"] = "invalid"
    target = parsed.get("target_object")
    if isinstance(target, str) and target.strip():
        params["target_object"] = target.strip()
    if parsed.get("dry_run") in ("detect", "arm", "trial", "none"):
        params["dry_run"] = parsed["dry_run"]
    if isinstance(parsed.get("max_attempts"), (int, float)) and \
            not isinstance(parsed.get("max_attempts"), bool):
        params["max_attempts"] = max(1, int(parsed["max_attempts"]))
    return params


def params_from_env() -> dict:
    """任务参数读取：OBJECT_TASK_PARAMS（JSON env，调试用）> PARAMS_FILE 文件
    > 默认。octos 工具 wrapper 写入 PARAMS_FILE——dora run 不把父进程 env
    传给节点（valve 同机制）。"""
    raw = os.environ.get("OBJECT_TASK_PARAMS")
    if raw is None:
        try:
            with open(PARAMS_FILE, encoding="utf-8") as fh:
                raw = fh.read()
        except OSError:
            raw = "{}"
    return parse_params(raw)


def result_file() -> str:
    """结果 JSON 路径（写时解析，env 注入在测试/部署时可后设）。"""
    return os.environ.get("OBJECT_TASK_RESULT_FILE", "/tmp/object_task_result.json")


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

    def detect(self, image_path: str, target_object: str | None = None,
               timeout_s: float = DETECT_TIMEOUT_S) -> dict:
        """POST /detect-cola（兼容端点），返回 {colas: [...]}。"""
        import requests

        with open(image_path, "rb") as f:
            r = requests.post(f"{self.vlm_url}/detect-cola",
                              files={"file": ("shot.jpg", f, "image/jpeg")},
                              data={"target_object": target_object or ""},
                              timeout=timeout_s)
        r.raise_for_status()
        return r.json()

    def plan(self, image_path: str, stage: str, detections: list,
             target_object: str | None = None,
             timeout_s: float = PLAN_TIMEOUT_S) -> dict:
        """POST /plan-object-action（multipart 照片 + form stage + form detections）。"""
        import requests

        with open(image_path, "rb") as f:
            r = requests.post(
                f"{self.vlm_url}/plan-object-action",
                files={"file": ("shot.jpg", f, "image/jpeg")},
                data={"stage": stage, "detections": json.dumps(detections),
                      "target_object": target_object or ""},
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


def write_result_file(runner: "TaskRunner", path: str) -> str:
    status = runner.status()
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(status, fh, ensure_ascii=False, indent=2)
    return path


class TaskRunner:
    """Executes one object operate pass. All IO goes through the transport."""

    def __init__(self, run_id: str, params: dict, config: dict, transport, logger):
        self.run_id = run_id
        self.params = params or {}  # octos 工具参数（target_object/dry_run/max_attempts）
        self.config = config
        self.transport = transport
        self.logger = logger
        self._status = {"run_id": run_id, "state": "IDLE",
                        "objects": [], "placed": False, "attempts": 0,
                        "results_file": None, "image": None, "error": None}
        self._grasp_width_check = None  # §8.2 闭爪后宽度粗判（VLM 终判的辅助）

    def status(self) -> dict:
        return dict(self._status)

    def _set_status(self, **fields) -> None:
        self._status.update(fields)

    # ---- bridge 自愈（与 meter/valve orchestration 同模式） ----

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
        if os.environ.get("OBJECT_SKIP_BRIDGE_CHECK") == "1":
            self.logger.log("bridge check skipped")
        elif not (self._bridge_healthz() and self._bridge_state_fresh()):
            self.logger.log("bridge unhealthy, restarting")
            self._restart_bridge()
        # §8.3（Ruling 13）：estop 安全门——与自愈开关无关，每轮运行前必查
        if self._extract_estopped(self.transport.bridge_tool("get_state", {})):
            raise TaskError("estop engaged, refusing to run")

    # ---- 运动 ----

    def _move_joints(self, joints: list[float]) -> None:
        self.transport.bridge_tool(
            "vendor.moveit.arm.move_to_joint_state",
            {"joints": joints, "control_source": "octos"})

    def _open_gripper(self) -> None:
        self.transport.bridge_tool("vendor.moveit.arm.gripper.open", {})

    def _close_gripper(self, width_override_m: float | None = None) -> dict:
        """闭爪到目标宽度 + 实测宽度粗判（spec §8.2）。

        目标宽度 = config 的 grasp_close_width_m（⚠️ 命令宽度 ≠ 物理
        间隙：现场标定命令 8mm = 轻微压住 3cm 盖，2026-09-15 实测
        10mm 才刚好贴住——后端线性换算 + 旋转动片，不能从盖径推导）。
        闭爪后读 get_state 的夹爪宽度，与目标差 >0.01m 记夹持异常
        （仅日志/辅助信号，VLM 拍照是终判）。
        返回 {"target_m", "actual_m", "ok"} 供 VERIFY_GRASP 辅助参考。

        ⚠️ bridge 接口：带宽度闭爪是 vendor.moveit.arm.gripper.set
        （参数名 width，单位米）；gripper.close 是无参全闭（坑 37，
        2026-09-15 真机 INVALID_PARAMS 暴露）。
        """
        width_m = (float(width_override_m) if width_override_m is not None else
                   float((self.config.get("arm") or {}).get(
                       "grasp_close_width_m", 0.008)))
        # ⚠️ bridge 动词精确 kwargs 匹配：gripper.set 只认 width，
        # 多传 control_source 会 INVALID_PARAMS（两次
        # 失败：close+width_m、set+control_source 各卡一次）
        self.transport.bridge_tool(
            "vendor.moveit.arm.gripper.set",
            {"width": width_m})
        actual = self._read_gripper_width()
        if (actual is None or abs(actual - width_m) > 0.01):
            # 瞬态丢失自愈（/31 同族：bridge 长跑后 zenoh 链路老化，
            # 命令可能被吞掉—— 巡检：set 返回 ok 但夹爪纹丝
            # 不动、状态保持 0.085）：等一个状态刷新周期后重发一次。
            time.sleep(1.0)
            self.transport.bridge_tool(
                "vendor.moveit.arm.gripper.set",
                {"width": width_m})
            actual = self._read_gripper_width()
        ok = actual is not None and abs(actual - width_m) <= 0.01
        self._grasp_width_check = {"target_m": width_m, "actual_m": actual,
                                   "ok": ok}
        if ok:
            self.logger.log("gripper width ok (rough check)",
                            target_m=width_m, actual_m=actual)
        else:
            self.logger.log("gripper width off target (rough check)",
                            target_m=width_m, actual_m=actual)
        return self._grasp_width_check

    def _read_gripper_width(self) -> float | None:
        """实测夹爪宽度：get_state 的 data.stream.gripper_width（坑 26 同层）。"""
        payload = self.transport.bridge_tool("get_state", {})
        if not isinstance(payload, dict):
            return None
        data = payload.get("data", payload)
        if isinstance(data, dict):
            stream = data.get("stream")
            if isinstance(stream, dict) and \
                    isinstance(stream.get("gripper_width"), (int, float)):
                return float(stream["gripper_width"])
            if isinstance(data.get("gripper_width"), (int, float)):
                return float(data["gripper_width"])
        return None

    def _move_locked(self, position) -> list[float]:
        """锁定 wrist_roll 的关节空间运动到 position（valve 方案 A 复用）。

        DE IK（move_to_pose）对 roll 无约束——2026-09-14 真机两次失败：
        恒等四元数 → roll 大幅扭转；FK 四元数 → 仍控制不住。改为
        solve_press_joints 解前 4 关节（roll 锁定当前值）+ joint-state 执行。
        """
        joints = grasp_geometry.solve_locked_roll_joints(
            self._extract_joint_positions(
                self.transport.bridge_tool("get_state", {}, timeout_s=3)),
            position,
            self._geometry_paths()[0])
        self._move_joints(joints)
        return joints

    def _opencv_screwdriver_point(self, cap: dict) -> tuple[list[int], list[dict]]:
        """Find the red/yellow screwdriver handle in the close wrist view.

        Close to the fixture the VLM occasionally returns an empty detection even
        though the handle fills the image.  Saturated red/orange/yellow is unique
        in this fixture, so use its largest connected component for the final
        centimetres of a supervised trial.
        """
        try:
            import cv2
            import numpy as np
        except ImportError as exc:
            raise TaskError("close-range OpenCV refinement unavailable") from exc
        image = cv2.imread(str(cap.get("image_path") or ""))
        if image is None:
            raise TaskError("close-range image unavailable")
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([0, 80, 70]),
                           np.array([35, 255, 255]))
        mask |= cv2.inRange(hsv, np.array([165, 70, 60]),
                            np.array([179, 255, 255]))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                np.ones((3, 3), np.uint8))
        count, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
        candidates = [(int(stats[i, cv2.CC_STAT_AREA]), i)
                      for i in range(1, count)
                      if int(stats[i, cv2.CC_STAT_AREA]) >= 400]
        if not candidates:
            raise TaskError("close-range OpenCV did not find screwdriver handle")
        _, idx = max(candidates)
        x = int(stats[idx, cv2.CC_STAT_LEFT])
        y = int(stats[idx, cv2.CC_STAT_TOP])
        w = int(stats[idx, cv2.CC_STAT_WIDTH])
        h = int(stats[idx, cv2.CC_STAT_HEIGHT])
        cx, cy = centroids[idx]
        point = [int(round(float(cx))), int(round(float(cy)))]
        objects = [{"class": self._target_object(),
                    "bbox": [x, y, x + w, y + h], "upright": True}]
        self.logger.log("close-range OpenCV screwdriver located",
                        point=point, bbox=objects[0]["bbox"],
                        area=max(candidates)[0])
        return point, objects

    def _start_cam_windows(self) -> None:
        """run 开始时在 20T 本地屏幕弹相机窗口（valve/meter 同机制）。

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
        """运动后固定驻留再起流，与 valve/meter 的 capture_settle_s 同机制。

        move_to_joint_state 返回后立即起流会撞上运动刚结束的线材应力/供电
        波动 → USB 起流数据错乱、彩色流平场（2026-09-14 真机排查结论）。
        """
        settle_s = float((self.config.get("arm") or {}).get("capture_settle_s", 5.0))
        if settle_s > 0:
            self.logger.log("settling before capture", seconds=settle_s)
            time.sleep(settle_s)

    # ---- 采集 ----

    def _capture(self) -> dict:
        # 照片直存结果目录（object_latest.jpg 覆盖式，无 /tmp 中转）
        out = os.path.join(results_dir(self.config), "object_latest.jpg")
        self.transport.send_message(None, "trigger",
                                    {"request_id": self.run_id, "out": out})
        result = self.transport.wait_message(
            "capture_result", CAMERA_TIMEOUT_S, self.run_id)
        if "error" in result:
            raise TaskError(f"camera error: {result['error']}")
        return result

    def _archive(self, cap: dict) -> str:
        """相机照片归档到结果目录（object_latest.jpg 覆盖式，meter 同逻辑）。"""
        image_path = cap["image_path"]
        out_dir = results_dir(self.config)
        archived = os.path.join(out_dir, "object_latest.jpg")
        os.makedirs(os.path.dirname(archived), exist_ok=True)
        # The camera writes directly to object_latest.jpg in the normal path.
        # Copying a file onto itself raises SameFileError before VLM detection.
        if os.path.abspath(image_path) != os.path.abspath(archived):
            shutil.copyfile(image_path, archived)
        return archived

    def _archive_annotated(self, detection: dict) -> None:
        """检测响应带标注图时归档到结果目录（object_latest_annotated.jpg
        覆盖式，valve 标注惯例）。

        跨机部署（skill 在 20T、8789 服务在本机）优先用响应内嵌的
        annotated_b64（base64）——annotated 路径是本机 /tmp 路径，在
        20T 上 isfile 恒 False 会静默丢失（2026-09-15 真机实锤）；
        annotated 路径仅在同机部署时兜底。
        """
        out_dir = results_dir(self.config)
        annotated_dst = os.path.join(out_dir, "object_latest_annotated.jpg")
        annotated_b64 = detection.get("annotated_b64")
        if annotated_b64:
            import base64

            os.makedirs(os.path.dirname(annotated_dst), exist_ok=True)
            with open(annotated_dst, "wb") as fh:
                fh.write(base64.b64decode(annotated_b64))
            return
        annotated_src = detection.get("annotated")
        if not annotated_src or not os.path.isfile(str(annotated_src)):
            return
        os.makedirs(os.path.dirname(annotated_dst), exist_ok=True)
        shutil.copyfile(str(annotated_src), annotated_dst)

    def _archive_capture_as(self, cap: dict, name: str) -> None:
        """归档一次采集照片为指定文件名（覆盖式，调试观察用）。

        verify 照片此前不归档、互相覆盖在 /tmp——抓取失败时看不到现场
        画面（2026-09-15 真机：attempt 2 闭爪 0.028 但 VLM 判 not_grasped，
        无照片可查）。失败静默，不阻断闭环。
        """
        try:
            src = cap.get("image_path")
            if not src or not os.path.isfile(str(src)):
                return
            dst = os.path.join(results_dir(self.config), name)
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.copyfile(str(src), dst)
        except OSError:
            pass

    def _mark_grasp_point_on_annotated(self, point: list) -> None:
        """把 VLM 选的抓取点画到标注图上（object_latest_annotated.jpg
        覆盖保存，valve 深度图同款三层矩形+十字）——标注图在检测阶段
        生成时只有 bbox，抓取点决策在之后，此处补画供现场核对
        （2026-09-15 现场反馈）。任何失败静默，不阻断闭环。"""
        try:
            import cv2
        except ImportError:
            return
        path = os.path.join(results_dir(self.config),
                            "object_latest_annotated.jpg")
        if not os.path.isfile(path):
            return
        img = cv2.imread(path)
        if img is None:
            return
        u, v = int(point[0]), int(point[1])
        for size, color in ((30, (255, 255, 255)), (15, (0, 255, 255)),
                            (5, (0, 0, 255))):
            half = size // 2
            x0, y0 = max(0, u - half), max(0, v - half)
            x1, y1 = min(img.shape[1] - 1, u + half), \
                min(img.shape[0] - 1, v + half)
            cv2.rectangle(img, (x0, y0), (x1, y1), color, 1)
        cv2.drawMarker(img, (u, v), (0, 0, 255),
                       markerType=cv2.MARKER_CROSS, markerSize=16,
                       thickness=2)
        try:
            cv2.imwrite(path, img)
        except cv2.error:
            pass

    # ---- 检测 ----

    def _target_object(self) -> str:
        """检测类别：octos 参数 > config > 默认 screwdriver。"""
        return (self.params.get("target_object")
                or (self.config.get("task") or {}).get("target_object")
                or "screwdriver")

    def _is_screwdriver_task(self) -> bool:
        return self._target_object().strip().lower() in {
            "screwdriver", "driver", "螺丝刀"}

    def _extract_objects(self, detection: dict) -> list[dict]:
        """/detect-cola 返回 {colas: [...]}（bbox_px 像素框）；objects 直传容错。

        Ruling 1：/detect-cola 输出缺 upright 字段，此处默认 True；class
        缺省用 target_object（params > config > screwdriver）。
        """
        if not isinstance(detection, dict):
            return []
        if isinstance(detection.get("objects"), list):
            return [dict(o) for o in detection["objects"]]
        target = self._target_object()
        objects = []
        for c in detection.get("colas") or []:
            if not isinstance(c, dict):
                continue
            bbox = c.get("bbox_px") or c.get("bbox")
            objects.append({
                "class": c.get("class", target),
                "bbox": bbox,
                "upright": c.get("upright", True),
            })
        return objects

    def _detect_objects(self) -> tuple[dict, list[dict], str]:
        """CAPTURING → DETECTING：拍照 + /detect-cola，为空最多重试 DETECT_RETRIES 次。

        返回 (最后采集 payload, 目标列表, 归档照片路径)。
        """
        target = self._target_object()
        for attempt in range(DETECT_RETRIES + 1):
            self._set_status(state="CAPTURING")
            cap = self._capture()
            archived = self._archive(cap)
            self._set_status(state="DETECTING")
            detection = self.transport.detect(archived, target_object=target)
            objects = self._extract_objects(detection)
            if objects:
                self._archive_annotated(detection)
                self.logger.log("detected", objects=len(objects), target=target)
                return cap, objects, archived
            self.logger.log("detect empty, retrying", attempt=attempt + 1,
                            target=target)
        raise TaskError(f"no object detected after {DETECT_RETRIES} retries "
                        f"(target={target})")

    def _fixture_target_present(self, reference_objects: list[dict],
                                current_objects: list[dict]) -> bool:
        """Whether a new detection still occupies the original rack cell."""
        def boxes(items):
            target = self._target_object()
            for item in items or []:
                if not isinstance(item, dict) or \
                        item.get("class") not in (None, target):
                    continue
                box = item.get("bbox")
                if not isinstance(box, (list, tuple)) or len(box) < 4:
                    continue
                try:
                    values = [float(value) for value in box[:4]]
                except (TypeError, ValueError):
                    continue
                if values[2] > values[0] and values[3] > values[1]:
                    yield values

        reference = list(boxes(reference_objects))
        current = list(boxes(current_objects))
        if not reference:
            return bool(current)
        x1, y1, x2, y2 = reference[0]
        width, height = x2 - x1, y2 - y1
        ref_area = width * height
        for cx1, cy1, cx2, cy2 in current:
            cx = (cx1 + cx2) / 2.0
            cy = (cy1 + cy2) / 2.0
            area_ratio = ((cx2 - cx1) * (cy2 - cy1)) / ref_area
            if (x1 - 0.20 * width <= cx <= x2 + 0.20 * width and
                    y1 - 0.20 * height <= cy <= y2 + 0.20 * height and
                    0.30 <= area_ratio <= 3.0):
                return True
        return False

    # ---- 抓取规划（GRASP_PLANNING） ----

    def _extract_estopped(self, payload: dict) -> bool:
        """get_state 的 estopped 在 data.stream 层（2026-09-14 实测 20T bridge）。

        字段缺失 → fail-open 并告警（宁可运行也不误判阻断，由 bridge 自身
        安全机制兜底）。
        """
        if not isinstance(payload, dict):
            self.logger.log("estop field missing (fail-open), non-dict payload")
            return False
        data = payload.get("data", payload)
        if isinstance(data, dict):
            stream = data.get("stream")
            if isinstance(stream, dict) and isinstance(stream.get("estopped"), bool):
                return stream["estopped"]
            if isinstance(data.get("estopped"), bool):
                return data["estopped"]
        self.logger.log("estop field missing (fail-open), assuming not estopped")
        return False

    @staticmethod
    def _extract_joint_positions(payload: dict) -> list[float]:
        """真实 bridge 的 joint_positions 在 data.stream 层（坑 26）。

        按 data.joint_positions 直接取会恒得默认零位 → FK 恒零位姿态，
        3D 点差 0.27m。
        """
        candidates = []
        if isinstance(payload, dict):
            data = payload.get("data", payload)
            if isinstance(data, dict):
                stream = data.get("stream")
                if isinstance(stream, dict):
                    candidates.append(stream.get("joint_positions"))
                candidates.append(data.get("joint_positions"))
            candidates.append(payload.get("joint_positions"))
        for cand in candidates:
            if isinstance(cand, (list, tuple)):
                return [float(v) for v in cand]
        return [0.0] * 5

    def _geometry_paths(self) -> tuple[str, str]:
        """FK 模型与手眼标定路径（compute_grasp_target 入参）。

        object-task.yaml 未注入时回退 valve 同名环境变量（几何链路复用
        valve 标定）；全空则走 grasp_geometry 的纯数学路径（本机单测）。
        """
        cfg = self.config.get("arm") or {}
        model = (cfg.get("model_xml_path")
                 or os.environ.get("OBJECT_TASK_MODEL_XML")
                 or os.environ.get("VALVE_MODEL_XML")
                 or "")
        hand_eye = (cfg.get("hand_eye_json_path")
                    or os.environ.get("OBJECT_TASK_HAND_EYE")
                    or os.environ.get("VALVE_HAND_EYE_FILE")
                    or "")
        return model, hand_eye

    def _plan_action(self, stage: str, objects: list, cap: dict) -> dict:
        """POST /plan-object-action（照片 + stage + detections）→ 动作决策。

        VLM 只给语义/像素级决策（grasp_at+point / grasped / placed 等），
        3D 全部走 grasp_geometry 深度几何链。
        """
        return self.transport.plan(
            cap["image_path"], stage, objects,
            target_object=self._target_object())

    def _compute_grasp_target(self, point: list, cap: dict) -> dict:
        """像素抓取点 → 抓取中心/接近点/姿态（grasp_geometry 全几何链）。

        瓶盖直径来自 config 的 arm.cap_width_m（现场实测 3cm，VLM 量
        盖径已弃用——同一瓶盖量出 13~41.5mm 乱跳，2026-09-15）。
        """
        model_xml, hand_eye = self._geometry_paths()
        joints = self._extract_joint_positions(
            self.transport.bridge_tool("get_state", {}))
        arm = self.config.get("arm") or {}
        target = grasp_geometry.compute_grasp_target(
            pick_px=[float(point[0]), float(point[1])],
            depth_npy_path=cap.get("depth_path", ""),
            intrinsics=cap.get("intrinsics") or {},
            joint_positions=joints,
            model_xml_path=model_xml,
            hand_eye_json_path=hand_eye,
            grasp_center_offset_m=float(arm.get("grasp_center_offset_m", 0.018)),
            approach_clearance_m=float(arm.get("approach_clearance_m", 0.08)),
            lateral_offset_m=float(arm.get("approach_lateral_offset_m", 0.0)),
            cap_width_m=float(arm.get("cap_width_m", 0.0)),
            pinch_cal_radius_m=float(arm.get("pinch_cal_radius_m", 0.033)),
            z_offset_m=float(arm.get("z_offset_m", 0.0)),
            # 深度调试图（valve 同款，复用）：结果目录出 latest_depth.jpg
            # + latest_depth_overlay.jpg，标定抓取点观察用
            rgb_image_path=cap.get("image_path", ""),
            debug_output_dir=results_dir(self.config),
        )
        self.logger.log(
            "grasp target computed",
            surface_position=[round(v, 4) for v in target["surface_position"]],
            grasp_position=[round(v, 4) for v in target["grasp_position"]],
            approach_position=[round(v, 4) for v in target["approach_position"]],
            lateral_m=float(arm.get("approach_lateral_offset_m", 0.0)),
            cap_width_m=float(arm.get("cap_width_m", 0.0)),
            close_width_m=float((self.config.get("arm") or {}).get(
                "grasp_close_width_m", 0.008)),
            rpy=[round(v, 4) for v in target.get("rpy", [])])
        return target

    def _check_grasp_trial(self, point: list, objects: list,
                           target: dict) -> None:
        """Bound a supervised, one-shot grasp trial before any approach motion.

        The trial does not validate the production grasp or carry calibration.
        It only tests the current screwdriver fixture with a fresh camera
        capture and depth. The lift is planned from the live closed-gripper
        position, rather than the earlier image-derived target.
        """
        if len(objects) != 1 or not isinstance(objects[0].get("bbox"), (list, tuple)):
            raise TaskError("grasp trial requires exactly one detected screwdriver")
        box = [float(v) for v in objects[0]["bbox"]]
        if len(box) != 4 or len(point) < 2:
            raise TaskError("grasp trial has no valid image target")
        x0, y0, x1, y1 = box
        u, v = float(point[0]), float(point[1])
        if not (x0 <= u <= x1 and y0 <= v <= y0 + 0.70 * (y1 - y0)):
            raise TaskError("grasp trial point is outside screwdriver handle")
        grasp = [float(v) for v in target["grasp_position"]]
        approach = [float(v) for v in target["approach_position"]]
        if not all(math.isfinite(v) for v in grasp + approach):
            raise TaskError("grasp trial geometry is not finite")
        if not (0.20 <= grasp[0] <= 0.50 and abs(grasp[1]) <= 0.35
                and 0.25 <= grasp[2] <= 0.45
                and approach[2] >= grasp[2] + 0.02):
            raise TaskError("grasp trial target is outside the reviewed fixture workspace")
        joints = self._extract_joint_positions(
            self.transport.bridge_tool("get_state", {}, timeout_s=3))
        model = self._geometry_paths()[0]
        if not model:
            raise TaskError("grasp trial needs the calibrated arm model")
        for name, position in (("approach", approach), ("grasp", grasp)):
            try:
                grasp_geometry.solve_locked_roll_joints(joints, position, model)
            except Exception as exc:  # noqa: BLE001
                raise TaskError(f"grasp trial {name} is unreachable: {exc}") from exc

    def _live_joints(self) -> list[float]:
        state = self.transport.bridge_tool("get_state", {}, timeout_s=3)
        outer = state.get("data") or {}
        data = outer.get("stream") or {}
        if outer.get("stale") is True or data.get("estopped") is True:
            raise TaskError("arm state is stale or estopped")
        joints = data.get("joint_positions")
        if not isinstance(joints, list) or len(joints) < 5:
            raise TaskError("live arm joints unavailable")
        return [float(v) for v in joints[:5]]

    def _wait_joints_reached(self, target: list[float], timeout_s: float = 8.0,
                             tolerance_rad: float = 0.025) -> list[float]:
        deadline = time.monotonic() + timeout_s
        joints = None
        while time.monotonic() < deadline:
            joints = self._live_joints()
            error = max(abs(a - b) for a, b in zip(joints, target))
            if error <= tolerance_rad:
                return joints
            time.sleep(0.25)
        raise TaskError(
            "arm did not reach lift joints: target={} actual={}".format(
                [round(v, 4) for v in target],
                [round(v, 4) for v in (joints or [])]))

    def _lift_vertical_from_live(self, height_m: float = 0.08) -> list[float]:
        """Lift from the measured pinch pose in 1 cm checked steps.

        Any unexpected forward motion, drop, IK failure or uncompleted joint
        command stops the sequence before another step is issued.
        """
        model = self._geometry_paths()[0]
        if not model:
            raise TaskError("vertical lift needs the calibrated arm model")
        origin = grasp_geometry.pinch_position(self._live_joints(), model)
        count = int(round(height_m / 0.01))
        for step in range(1, count + 1):
            before_joints = self._live_joints()
            before = grasp_geometry.pinch_position(before_joints, model)
            target = [origin[0], origin[1], origin[2] + step * 0.01]
            proposed = grasp_geometry.solve_locked_roll_joints(
                before_joints, target, model)
            if not grasp_geometry.vertical_joint_path_ok(
                    before_joints, proposed, model):
                raise TaskError("vertical lift path would move forward or downward")
            self.logger.log("vertical lift command", step=step,
                            origin=[round(v, 4) for v in origin],
                            target=[round(v, 4) for v in target],
                            joints=[round(v, 4) for v in proposed])
            self._move_joints(proposed)
            actual_joints = self._wait_joints_reached(proposed)
            actual = grasp_geometry.pinch_position(actual_joints, model)
            horizontal = math.hypot(actual[0] - origin[0],
                                    actual[1] - origin[1])
            if (horizontal > 0.012 or actual[2] < target[2] - 0.006
                    or actual[2] < before[2] + 0.004):
                self._set_status(vertical_lift_last={
                    "step": step, "before": before, "target": target,
                    "actual": actual, "horizontal_m": horizontal})
                raise TaskError(
                    f"vertical lift deviated: xy={horizontal:.3f}m, "
                    f"z={actual[2]:.3f}m, target_z={target[2]:.3f}m")
            self.logger.log("vertical lift step verified", step=step,
                            xy_m=round(horizontal, 4),
                            z_m=round(actual[2], 4))
        return grasp_geometry.pinch_position(self._live_joints(), model)

    def _lift_vertical_once_from_live(self, height_m: float = 0.08) -> list[float]:
        """One planned vertical lift after closing the gripper, with live feedback."""
        model = self._geometry_paths()[0]
        if not model:
            raise TaskError("vertical lift needs the calibrated arm model")
        start_joints = self._live_joints()
        start = grasp_geometry.pinch_position(start_joints, model)
        target = [start[0], start[1], start[2] + height_m]
        joints = grasp_geometry.solve_locked_roll_joints(start_joints, target, model)
        if not grasp_geometry.vertical_joint_path_ok(start_joints, joints, model):
            raise TaskError("one-shot vertical lift path moves forward or downward")
        self.logger.log("one-shot vertical lift", start=start, target=target,
                        joints=joints)
        self._move_joints(joints)
        time.sleep(0.8)
        actual = grasp_geometry.pinch_position(self._live_joints(), model)
        self._set_status(vertical_lift_last={"start": start, "target": target,
                                             "actual": actual})
        if (actual[2] < start[2] + 0.04 or
                math.hypot(actual[0] - start[0], actual[1] - start[1]) > 0.025):
            raise TaskError("one-shot lift did not raise the gripper clear; "
                            "arm and gripper hold current pose")
        return actual

    def _basket_positions(self) -> dict:
        """篮子位姿与上方预接近点（落点上方 + approach_clearance_m，spec §4）。"""
        task = self.config.get("task") or {}
        bp = task.get("basket_pose") or {}
        x = float(bp.get("x", 0.35))
        y = float(bp.get("y", -0.25))
        z = float(bp.get("z", 0.15))
        clearance = float((self.config.get("arm") or {}).get(
            "approach_clearance_m", 0.08))
        return {"above": [x, y, z + clearance], "pose": [x, y, z]}

    def _carry_state_path(self) -> str:
        return os.environ.get("OBJECT_CARRY_STATE_FILE", "/tmp/object_carry_state.json")

    def _save_carry_state(self) -> None:
        path = self._carry_state_path()
        with open(path, "w", encoding="utf-8") as fh:
            json.dump({"picked": True, "target": self._target_object(),
                       "run_id": self.run_id, "timestamp": time.time()}, fh)

    def _require_carry_state(self) -> None:
        try:
            with open(self._carry_state_path(), encoding="utf-8") as fh:
                state = json.load(fh)
        except (OSError, ValueError) as exc:
            raise TaskError("point4 placement refused: no verified point3 pickup") from exc
        if not isinstance(state, dict) or state.get("picked") is not True or \
                state.get("target") != self._target_object() or \
                not isinstance(state.get("timestamp"), (int, float)) or \
                not 0 <= time.time() - state["timestamp"] <= 1200:
            raise TaskError("point4 placement refused: pickup record invalid or expired")

    def _require_motion_calibration(self, phase: str) -> None:
        task = self.config.get("task") or {}
        if phase in ("pick", "full") and task.get("grasp_calibration_verified") is not True:
            raise TaskError("physical grasp disabled: screwdriver geometry is unverified")
        if phase in ("place", "full") and task.get("basket_calibration_verified") is not True:
            raise TaskError("physical placement disabled: point4 basket pose is unverified")
        if phase == "pick":
            carry = (self.config.get("arm") or {}).get("carry_pose_deg")
            if task.get("carry_pose_verified") is not True or \
                    not isinstance(carry, list) or len(carry) != 5:
                raise TaskError("physical pickup disabled: travel carry pose is unverified")

    def _run_place(self) -> None:
        self._require_motion_calibration("place")
        self._require_carry_state()
        basket = self._basket_positions()
        max_attempts = min(2, max(1, int(self.params.get(
            "max_attempts", 2))))
        for attempt in range(1, max_attempts + 1):
            self._set_status(state="MOVING_TO_BASKET", attempts=attempt)
            try:
                place_joints = self._move_locked(basket["pose"])
                self._wait_joints_reached(
                    place_joints, timeout_s=15.0, tolerance_rad=0.18)
                break
            except Exception as exc:  # noqa: BLE001 - one bounded retry
                self.logger.log("basket pose not reached; retrying once",
                                attempts=attempt, error=str(exc))
                if attempt >= max_attempts:
                    raise
        self._set_status(state="RELEASING")
        self._open_gripper()
        time.sleep(1.0)
        # A released object is no longer carried even when vision fails.
        os.unlink(self._carry_state_path())
        detect_joints = initial_joints_rad(self.config)
        self._move_joints(detect_joints)
        self._wait_joints_reached(
            detect_joints, timeout_s=15.0, tolerance_rad=0.10)
        self._set_status(state="DONE", placed=True, attempts=attempt,
                         release_pose=basket["pose"], error=None)

    # ---- 终态自拆（dora 原生，与 valve/meter 同模式） ----

    def _release_dataflow(self) -> None:
        if os.environ.get("OBJECT_TASK_RELEASE") == "0":
            self.logger.log("release skipped (OBJECT_TASK_RELEASE=0)")
            return
        delay_s = float(os.environ.get("OBJECT_TASK_RELEASE_DELAY_S", "5.0"))
        self.logger.log("releasing dataflow", delay_s=delay_s)
        time.sleep(delay_s)
        # runner 线程里 sys.exit 只退线程，必须 os._exit 杀整个进程
        os._exit(0)

    # ---- 主流程 ----

    def _run(self) -> None:
        try:
            self._ensure_bridge_ready()
            phase = self.params.get("phase", "full")
            if phase not in ("pick", "place", "full"):
                raise TaskError("phase must be pick, place or full")
            trial = self.params.get("dry_run") == "trial"
            if trial and phase != "pick":
                raise TaskError("grasp trial only supports phase=pick")
            if phase == "place":
                if self.params.get("dry_run", "none") != "none":
                    raise TaskError("point4 place does not support dry_run; no release was sent")
                self._start_cam_windows()
                self._run_place()
                return
            if self.params.get("dry_run") not in ("detect", "trial"):
                self._require_motion_calibration(phase)
            # ffplay 观众先连上 camera 节点的 PreviewServer：相机在机械扰动
            # 前起流并被持续消费（valve/meter 同机制）
            self._start_cam_windows()
            # 与 valve/meter 的 MOVING_TO_DETECT 顺序一致：先开爪再运动。
            # 开爪在起流前，起流后不再有机械扰动（扰动窗口内起流会平场）
            self._set_status(state="MOVING_TO_DETECT")
            self.logger.log("opening gripper")
            self._open_gripper()
            self.logger.log("moving to detect pose")
            self._move_joints(initial_joints_rad(self.config))
            self._wait_settle()
            # ---- 检测阶段（CAPTURING → DETECTING） ----
            cap, objects, archived = self._detect_objects()
            self._set_status(state="DETECTED", objects=objects,
                             image=archived, results_file=archived)
            self.logger.log("detect phase done", objects=len(objects),
                            image=archived)
            # ---- dry_run=detect：检测完成即止（不抓取）。MOVING_TO_DETECT 的
            # detect-pose 运动在检测阶段之前，始终执行（与 valve 的
            # dry_run=arm 语义一致：运动到检测位永远执行） ----
            if self.params.get("dry_run") == "detect":
                self._set_status(state="DONE", placed=False, attempts=0,
                                 error=None)
                self.logger.log("task done (dry_run=detect)",
                                objects=len(objects))
                return
            # ---- 抓取/放置循环（：attempt 共享抓取与放置重试预算） ----
            # clamp ≥1：max_attempts≤0 时外循环不执行会假 DONE（全程没抓取）；
            # 优先级 octos 参数 > config > 默认
            max_attempts = max(1, int(self.params.get(
                "max_attempts", (self.config.get("task") or {}).get(
                    "max_attempts", 3))))
            if trial:
                max_attempts = 1
            lift_height_m = float((self.config.get("arm") or {}).get(
                "lift_height_m", 0.15))
            attempts = 1
            placed = False
            while attempts <= max_attempts:
                # ---- 抓取阶段 ----
                # GRASP_PLANNING：首尝试复用检测帧；重试时重拍（场景可能已变）
                if attempts > 1:
                    cap = self._capture()
                    retry_detection = self.transport.detect(
                        cap["image_path"], target_object=self._target_object())
                    objects = self._extract_objects(retry_detection)
                    if not objects:
                        raise TaskError(
                            "second pickup view cannot locate screwdriver")
                    self._archive_annotated(retry_detection)
                    self.logger.log(
                        "second pickup uses fresh visual target",
                        objects=len(objects))
                self._set_status(state="GRASP_PLANNING", attempts=attempts)
                calibrated_screwdriver_pick = (
                    phase == "pick" and self._is_screwdriver_task())
                plan = None
                if calibrated_screwdriver_pick:
                    # The detector already supplies the screwdriver bbox and
                    # the field-calibrated pickup path replaces any VLM point
                    # with the upper-handle centre below.  Avoid a redundant
                    # second VLM request here: on the competition server it
                    # can block for minutes without changing the target.
                    target_obj = next((obj for obj in objects
                                       if obj.get("class") == self._target_object()),
                                      objects[0] if objects else None)
                    bbox = target_obj.get("bbox") if isinstance(target_obj, dict) else None
                    if isinstance(bbox, list) and len(bbox) >= 4:
                        x1, y1, x2, y2 = (float(v) for v in bbox[:4])
                        plan = {
                            "action": "grasp_at",
                            "point": [int(round((x1 + x2) / 2.0)),
                                      int(round(y1 + 0.45 * (y2 - y1)))],
                            "source": "calibrated_detection_bbox",
                        }
                        self.logger.log(
                            "using calibrated screwdriver bbox directly",
                            point=plan["point"])
                if plan is None:
                    plan = self._plan_action("grasp_planning", objects, cap)
                if plan.get("action") != "grasp_at" or \
                        not isinstance(plan.get("point"), (list, tuple)) or \
                        len(plan.get("point") or []) < 2:
                    self.logger.log("no grasp target from plan",
                                    action=plan.get("action"),
                                    attempts=attempts)
                    if attempts >= max_attempts:
                        raise TaskError(f"max_attempts ({max_attempts}) "
                                        f"exceeded: no grasp point")
                    attempts += 1
                    continue
                if trial or calibrated_screwdriver_pick:
                    # The VLM sometimes selects the shaft/base although the
                    # detector box correctly covers the whole upright tool.
                    # Use the centre of the upper handle for this one-shot
                    # supervised pickup.
                    target_obj = next((obj for obj in objects
                                       if obj.get("class") == self._target_object()),
                                      objects[0] if objects else None)
                    bbox = target_obj.get("bbox") if isinstance(target_obj, dict) else None
                    if isinstance(bbox, list) and len(bbox) >= 4:
                        x1, y1, x2, y2 = (float(v) for v in bbox[:4])
                        plan["point"] = [int(round((x1 + x2) / 2.0)),
                                         int(round(y1 + 0.45 * (y2 - y1)))]
                self._mark_grasp_point_on_annotated(plan["point"])
                grasp_target = self._compute_grasp_target(plan["point"], cap)
                if trial:
                    self._check_grasp_trial(plan["point"], objects, grasp_target)
                    self._set_status(grasp_trial_target=grasp_target,
                                     grasp_trial_point=plan["point"])
                self._set_status(state="APPROACHING")
                approach_joints = self._move_locked(
                    grasp_target["approach_position"])
                if trial or calibrated_screwdriver_pick:
                    # The SO-101 sags measurably after extending toward the
                    # fixture.  Re-observe from the reached pre-grasp pose so
                    # the last few centimetres use the live camera/FK pose,
                    # rather than the stale detect-pose projection.
                    self._wait_joints_reached(
                        approach_joints, timeout_s=15.0, tolerance_rad=0.08)
                    self._wait_settle()
                    refine_cap = self._capture()
                    refine_point, refine_objects = \
                        self._opencv_screwdriver_point(refine_cap)
                    # Field correction for this fixture: the calibrated close
                    # projection landed slightly to the operator's right.
                    # Apply the correction in image space so it remains valid
                    # when the arm's approach pose changes a little.
                    pixel_offset = ((self.config.get("arm") or {}).get(
                        "trial_refine_pixel_offset_px") or [-20, 0])
                    refine_point = [
                        int(refine_point[0] + float(pixel_offset[0])),
                        int(refine_point[1] + float(pixel_offset[1])),
                    ]
                    self._archive_capture_as(
                        refine_cap, "object_close_refine.jpg")
                    self._mark_grasp_point_on_annotated(refine_point)
                    grasp_target = self._compute_grasp_target(
                        refine_point, refine_cap)
                    world_offset = ((self.config.get("arm") or {}).get(
                        "trial_grasp_world_offset_m") or [0.0, 0.0, 0.0])
                    grasp_target["grasp_position"] = [
                        float(grasp_target["grasp_position"][i])
                        + float(world_offset[i]) for i in range(3)
                    ]
                    self._check_grasp_trial(
                        refine_point, refine_objects, grasp_target)
                    self._set_status(
                        grasp_trial_refined=True,
                        grasp_trial_refine_source="opencv",
                        grasp_trial_target=grasp_target,
                        grasp_trial_point=refine_point)
                    self.logger.log(
                        "close-range grasp target refined",
                        point=refine_point,
                        world_offset_m=world_offset,
                        grasp_position=[round(v, 4) for v in
                                        grasp_target["grasp_position"]])
                self._set_status(state="GRASPING")
                grasp_joints = self._move_locked(
                    grasp_target["grasp_position"])
                if trial or calibrated_screwdriver_pick:
                    self._wait_joints_reached(
                        grasp_joints, timeout_s=15.0, tolerance_rad=0.18)
                    time.sleep(0.8)
                width_check = self._close_gripper(0.0 if trial else None)
                if trial:
                    if not width_check.get("ok"):
                        raise TaskError("grasp trial gripper did not reach commanded width")
                    time.sleep(1.0)
                    self._set_status(state="TRIAL_RETURNING_TO_DETECT")
                    detect_joints = initial_joints_rad(self.config)
                    self._move_joints(detect_joints)
                    reached = self._wait_joints_reached(
                        detect_joints, timeout_s=15.0, tolerance_rad=0.10)
                    self._set_status(state="DONE", trial_lift_completed=True,
                                     trial_lift_final_position=reached,
                                     grasp_verified=False,
                                     picked=False, placed=False,
                                     attempts=1, error=None)
                    self.logger.log("grasp trial tightly closed and returned "
                                    "to detect pose; operator must confirm grip")
                    return
                if not width_check.get("ok"):
                    raise TaskError("gripper did not reach commanded width; arm holds current pose")
                if calibrated_screwdriver_pick:
                    # Field-verified competition path: the wrist camera cannot
                    # see the held tool after closure.  Keep the gripper fully
                    # closed and use the verified detect pose as the lift and
                    # travel pose, then persist the carry record for point4.
                    time.sleep(1.0)
                    detect_joints = initial_joints_rad(self.config)
                    self._move_joints(detect_joints)
                    reached = self._wait_joints_reached(
                        detect_joints, timeout_s=15.0, tolerance_rad=0.10)
                    self._set_status(state="VERIFY_RACK_REMOVAL")
                    verify_cap = self._capture()
                    self._archive_capture_as(
                        verify_cap,
                        f"object_verify_rack_attempt_{attempts}.jpg")
                    try:
                        verify_detection = self.transport.detect(
                            verify_cap["image_path"],
                            target_object=self._target_object())
                        verify_objects = self._extract_objects(
                            verify_detection)
                        still_in_fixture = self._fixture_target_present(
                            objects, verify_objects)
                        verification_error = None
                    except Exception as exc:  # noqa: BLE001
                        still_in_fixture = None
                        verification_error = f"{type(exc).__name__}: {exc}"
                    self._set_status(
                        rack_removal_confirmed=still_in_fixture is False,
                        rack_target_still_present=still_in_fixture,
                        rack_verification_error=verification_error)
                    if still_in_fixture is not False:
                        self.logger.log(
                            "pickup not confirmed; preparing one fresh retry",
                            attempts=attempts,
                            still_in_fixture=still_in_fixture,
                            error=verification_error)
                        if attempts >= max_attempts:
                            raise TaskError(
                                f"max_attempts ({max_attempts}) exceeded: "
                                "screwdriver removal from rack not confirmed")
                        self._open_gripper()
                        attempts += 1
                        continue
                    self._save_carry_state()
                    self._set_status(
                        state="DONE", picked=True, placed=False,
                        grasp_verified=True, carry_pose=reached,
                        attempts=attempts, error=None)
                    self.logger.log(
                        "point3 calibrated pickup complete; gripper remains closed")
                    return
                # Lift before any wrist-camera verification. At the grip pose
                # the camera looks away from the fixture, so a no-object frame
                # cannot prove that the screwdriver was missed. The live FK
                # loop also rejects forward/downward motion after each 1 cm.
                self._set_status(state="LIFTING")
                self._lift_vertical_from_live(min(lift_height_m, 0.08))
                self._set_status(state="VERIFY_GRASP")
                verify_cap = self._capture()
                self._archive_capture_as(
                    verify_cap, "object_verify_grasp.jpg")
                verdict = self._plan_action("verify_grasp", objects,
                                            verify_cap)
                # §8.2 宽度粗判作为辅助信号（VLM 是终判，不据此单独重试）
                width_check = self._grasp_width_check or {}
                self.logger.log("verify_grasp width auxiliary",
                                width_ok=width_check.get("ok"),
                                target_m=width_check.get("target_m"),
                                actual_m=width_check.get("actual_m"))
                if verdict.get("action") != "grasped":
                    self._set_status(grasp_verification="inconclusive",
                                     grasp_verdict=verdict)
                    raise TaskError("wrist camera cannot verify the held screwdriver; "
                                    "arm holds current pose")
                # ---- dry_run=arm：抓取验证成功即止（不放置、不提篮子） ----
                if self.params.get("dry_run") == "arm":
                    self._set_status(state="DONE", placed=False,
                                     attempts=attempts, error=None)
                    self.logger.log("task done (dry_run=arm)",
                                    attempts=attempts)
                    return
                if phase == "pick":
                    carry = (self.config.get("arm") or {})["carry_pose_deg"]
                    self._move_joints([math.radians(float(v)) for v in carry])
                    self._save_carry_state()
                    self._set_status(state="DONE", picked=True, placed=False,
                                     attempts=attempts, error=None)
                    self.logger.log("point3 pickup complete; gripper remains closed")
                    return
                # ---- 放置阶段（抓取后执行一次提起；
                # 放置失败仅重试放置，attempt 共享预算） ----
                while attempts <= max_attempts:
                    self._set_status(state="MOVING_TO_BASKET",
                                     attempts=attempts)
                    basket = self._basket_positions()
                    # 篮子移动同样保持腕部朝向（rpy）：恒等四元数会让
                    # IK 扭转 wrist_roll
                    self._move_locked(basket["above"])
                    self._move_locked(basket["pose"])
                    self._set_status(state="RELEASING")
                    self._open_gripper()
                    self._set_status(state="VERIFY_PLACE")
                    place_cap = self._capture()
                    self._archive_capture_as(
                        place_cap, "object_verify_place.jpg")
                    verdict = self._plan_action("verify_place", objects,
                                                place_cap)
                    if verdict.get("action") == "placed":
                        placed = True
                        break
                    self.logger.log("place not verified, retrying",
                                    attempts=attempts)
                    if attempts >= max_attempts:
                        raise TaskError(f"max_attempts ({max_attempts}) "
                                        f"exceeded: place not verified")
                    attempts += 1
                if placed:
                    break
            # ---- 终态 ----
            # （放置循环仅经 placed-break 或超限 raise 退出，placed 必为 True）
            self._set_status(state="DONE", placed=True, attempts=attempts,
                             objects=objects, image=archived,
                             results_file=archived, error=None)
            self.logger.log("task done", attempts=attempts,
                            objects=len(objects), results_file=archived)
        except Exception as exc:  # noqa: BLE001
            self._set_status(state="FAILED", error=f"{type(exc).__name__}: {exc}")
            self.logger.log("task failed", error=str(exc))
        finally:
            self._stop_cam_windows()
            write_result_file(self, result_file())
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
        if fields:
            line = f"[object-task][{self.run_id}][{event}] " + \
                " ".join(f"{k}={v}" for k, v in fields.items())
        else:
            line = f"[object-task][{self.run_id}][{event}]"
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
    params = params_from_env()
    logger = RunLogger(run_id)
    logger.log("run accepted (start-on-boot)", params=params)
    transport = Transport(bridge_url(config), vlm_server(config), node)
    runner = TaskRunner(run_id, params, config, transport, logger)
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
