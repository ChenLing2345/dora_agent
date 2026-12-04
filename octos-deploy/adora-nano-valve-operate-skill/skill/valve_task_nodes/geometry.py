"""Depth backprojection + FK + hand-eye -> SO-101 base coordinates (spec 4/5)."""
from __future__ import annotations

import json
import os
from dataclasses import dataclass
from typing import Any

import numpy as np


class GeometryError(Exception):
    """Invalid depth / hand-eye / model input."""


@dataclass(frozen=True)
class Point3DResult:
    position: list[float]  # [x, y, z] in SO-101 base frame (meters)
    quality: dict         # {"depth_samples": int, "depth_m": float}


def _depth_window_median(depth: np.ndarray, cx: int, cy: int) -> tuple[float, dict]:
    h, w = depth.shape
    debug_windows = _depth_debug_windows(depth, cx, cy)
    for radius in (2, 5, 15, 30):
        r0, r1 = max(0, cy - radius), min(h, cy + radius + 1)
        c0, c1 = max(0, cx - radius), min(w, cx + radius + 1)
        window = np.asarray(depth[r0:r1, c0:c1], dtype=np.float64)
        valid = window[(window >= 50.0) & (window <= 2000.0)]
        if valid.size >= 5:
            depth_m = float(np.median(valid)) / 1000.0
            return depth_m, {
                "depth_samples": int(valid.size),
                "depth_window_samples": int(window.size),
                "depth_radius_px": int(radius),
                "depth_source": "centroid_window",
                "depth_windows": debug_windows,
            }
    raise GeometryError(f"invalid depth around centroid [{cx}, {cy}]")


def _depth_debug_windows(depth: np.ndarray, cx: int, cy: int) -> list[dict]:
    h, w = depth.shape
    rows = []
    for size in (5, 15, 30):
        half = size // 2
        if size % 2:
            c0, c1 = cx - half, cx + half + 1
            r0, r1 = cy - half, cy + half + 1
        else:
            c0, c1 = cx - half, cx + half
            r0, r1 = cy - half, cy + half
        c0, c1 = max(0, c0), min(w, c1)
        r0, r1 = max(0, r0), min(h, r1)
        window = np.asarray(depth[r0:r1, c0:c1], dtype=np.float64)
        valid = window[(window >= 50.0) & (window <= 2000.0)]
        row = {
            "window": f"{window.shape[1]}x{window.shape[0]}",
            "total": int(window.size),
            "valid": int(valid.size),
            "zero": int((window == 0).sum()),
            "median_valid_mm": None,
            "mean_valid_mm": None,
            "min_valid_mm": None,
            "max_valid_mm": None,
        }
        if valid.size:
            row.update({
                "median_valid_mm": float(np.median(valid)),
                "mean_valid_mm": float(np.mean(valid)),
                "min_valid_mm": int(valid.min()),
                "max_valid_mm": int(valid.max()),
            })
        rows.append(row)
    return rows


def _write_depth_debug_images(depth: np.ndarray, cx: int, cy: int,
                              rgb_image_path: str | None,
                              debug_output_dir: str) -> dict:
    import cv2

    os.makedirs(debug_output_dir, exist_ok=True)
    depth64 = np.asarray(depth, dtype=np.float64)
    valid = depth64[(depth64 >= 50.0) & (depth64 <= 2000.0)]
    if valid.size:
        lo, hi = float(np.percentile(valid, 2)), float(np.percentile(valid, 98))
        if hi <= lo:
            hi = lo + 1.0
        norm = np.clip((depth64 - lo) * 255.0 / (hi - lo), 0, 255).astype(np.uint8)
    else:
        norm = np.zeros(depth64.shape, dtype=np.uint8)
    norm[depth64 <= 0] = 0
    depth_vis = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
    depth_vis[depth64 <= 0] = (0, 0, 0)

    vis_path = os.path.join(debug_output_dir, "latest_depth.jpg")
    if not cv2.imwrite(vis_path, depth_vis):
        raise GeometryError(f"failed to write depth debug image: {vis_path}")

    if not rgb_image_path:
        return {"depth_vis_path": vis_path}
    rgb = cv2.imread(rgb_image_path, cv2.IMREAD_COLOR)
    if rgb is None:
        raise GeometryError(f"cannot read rgb debug image: {rgb_image_path}")
    if rgb.shape[:2] != depth_vis.shape[:2]:
        depth_vis = cv2.resize(depth_vis, (rgb.shape[1], rgb.shape[0]),
                               interpolation=cv2.INTER_NEAREST)
    overlay = cv2.addWeighted(rgb, 0.65, depth_vis, 0.35, 0.0)
    for size, color in ((30, (255, 255, 255)), (15, (0, 255, 255)), (5, (0, 0, 255))):
        half = size // 2
        x0, y0 = max(0, cx - half), max(0, cy - half)
        x1, y1 = min(overlay.shape[1] - 1, cx + half), min(overlay.shape[0] - 1, cy + half)
        cv2.rectangle(overlay, (x0, y0), (x1, y1), color, 1)
    cv2.drawMarker(overlay, (cx, cy), (0, 0, 255), markerType=cv2.MARKER_CROSS,
                   markerSize=16, thickness=2)
    overlay_path = os.path.join(debug_output_dir, "latest_depth_overlay.jpg")
    if not cv2.imwrite(overlay_path, overlay):
        raise GeometryError(f"failed to write depth overlay image: {overlay_path}")
    return {"depth_vis_path": vis_path, "depth_overlay_path": overlay_path}


def _fk_gripper_pose(joint_positions, model_xml_path):
    """Forward kinematics of the gripper body via mujoco.

    Returns the gripper body pose (position, 3x3 rotation).

    两个约定必须与手眼标定对齐（2026-09-10 排查实锤）：
    1. joint_positions 按 hinge 关节的 qpos 地址写入：pick-place 场景模型
       的 qpos 以物体 freejoint 开头（qpos[0:7]），臂 hinge 在 qpos[7:12]，
       顺序写入会写进 freejoint 导致 FK 恒在默认姿态。
    2. 参考系用 gripper body 而非 wrist body：标定脚本
       so101-depth-pick/main 的 forward_kinematics() 默认返回 gripper
       body 位姿，因此 T_cam_in_wrist 语义是「相机在 gripper 系」。
       用 wrist body 会导致 3D 点系统性偏移（实测 ~0.17m）。
    """
    import mujoco

    model = mujoco.MjModel.from_xml_path(model_xml_path)
    data = mujoco.MjData(model)
    hinge_adrs = [
        model.jnt_qposadr[jid]
        for jid in range(model.njnt)
        if model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_HINGE
    ]
    n = min(len(joint_positions), len(hinge_adrs))
    for value, adr in zip(joint_positions[:n], hinge_adrs[:n]):
        data.qpos[adr] = float(value)
    mujoco.mj_forward(model, data)
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper")
    if body_id < 0:
        raise GeometryError("gripper body not found in model")
    return data.xpos[body_id], data.xmat[body_id].reshape(3, 3)


def _rpy_to_rot(rpy) -> np.ndarray:
    """roll/pitch/yaw -> 3x3 rotation (same convention as skill/main rpy_to_rot)."""
    roll, pitch, yaw = [float(v) for v in rpy]
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=np.float64)


def _load_hand_eye(hand_eye_json_path: str) -> np.ndarray:
    try:
        with open(hand_eye_json_path) as fh:
            payload = json.load(fh)
    except (OSError, json.JSONDecodeError) as exc:
        raise GeometryError(f"cannot read hand-eye file: {exc}") from exc
    mat = payload.get("T_cam_in_wrist")
    if mat is None:
        raise GeometryError("hand-eye file missing T_cam_in_wrist")
    if isinstance(mat, dict) and "rpy" in mat and "translation" in mat:
        # 实际标定文件格式：rpy + translation。字段名沿用标定输出的
        # T_cam_in_wrist，但语义是相机在 gripper 系（标定脚本 FK 返回
        # gripper body），rpy 为 ZYX 分解，与 _rpy_to_rot 互逆。
        transform = np.eye(4, dtype=np.float64)
        transform[:3, :3] = _rpy_to_rot(mat["rpy"])
        transform[:3, 3] = np.asarray(mat["translation"], dtype=np.float64)
        return transform
    arr = np.asarray(mat, dtype=np.float64)
    if arr.shape != (4, 4):
        raise GeometryError(f"bad T_cam_in_wrist shape: {arr.shape}")
    return arr


def solve_press_joints(joint_positions, target_position, model_xml_path):
    """Locked-wrist-roll IK: solve the first 4 joints so the pinch site reaches
    target_position while wrist_roll stays fixed at its current value.

    Why this exists (2026-09-10 真机观察): the bridge DE IK only minimizes
    position error — wrist_roll rotates about the approach axis and changes
    the pinch point by <=1.5cm, so DE leaves it unconstrained. Two independent
    DE solves (approach/press) yield different wrist_roll values and the
    gripper twists mid-press, knocking the handle off its rotation axis.

    Starting from the current joints (right after approach) and holding
    wrist_roll fixed makes the press a smooth joint-space downward motion.
    Returns the 5 joint angles (rad). Raises GeometryError if unreachable.
    """
    import mujoco
    from scipy.optimize import minimize

    model = mujoco.MjModel.from_xml_path(model_xml_path)
    data = mujoco.MjData(model)
    pinch_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "pinch")
    if pinch_id < 0:
        raise GeometryError("pinch site not found in model")
    hinge_jids = [
        jid for jid in range(model.njnt)
        if model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_HINGE
    ]
    if len(hinge_jids) < 5:
        raise GeometryError(f"model has {len(hinge_jids)} hinge joints, need 5")
    hinge_adrs = [model.jnt_qposadr[jid] for jid in hinge_jids]

    q0 = np.asarray([float(v) for v in joint_positions[:5]], dtype=np.float64)
    if q0.shape != (5,):
        raise GeometryError(f"joint_positions must have 5 values, got {len(joint_positions)}")
    target = np.asarray([float(v) for v in target_position[:3]], dtype=np.float64)

    def fk(q5):
        for value, adr in zip(q5, hinge_adrs[:5]):
            data.qpos[adr] = float(value)
        mujoco.mj_forward(model, data)
        return data.site_xpos[pinch_id].copy()

    lo = np.array([model.jnt_range[jid][0] for jid in hinge_jids[:4]])
    hi = np.array([model.jnt_range[jid][1] for jid in hinge_jids[:4]])

    def objective(q4):
        return float(np.linalg.norm(fk(np.append(q4, q0[4])) - target))

    result = minimize(
        objective, q0[:4], method="L-BFGS-B",
        bounds=[(float(a), float(b)) for a, b in zip(lo, hi)],
        options={"maxiter": 500, "ftol": 1e-12},
    )
    q = np.append(result.x, q0[4])
    error = float(np.linalg.norm(fk(q) - target))
    if error > 0.005:
        raise GeometryError(f"press IK not reachable, error={error:.4f}")
    return q.tolist()


def compute_handle_point(centroid_px, depth_npy_path, intrinsics, joint_positions,
                         hand_eye_json_path, model_xml_path,
                         rgb_image_path: str | None = None,
                         debug_output_dir: str | None = None) -> Point3DResult:
    """Compute the handle centroid in base coordinates (spec 13.2 #12)."""
    try:
        depth = np.load(depth_npy_path)
    except (OSError, ValueError) as exc:
        raise GeometryError(f"cannot load depth: {exc}") from exc

    cx, cy = int(centroid_px[0]), int(centroid_px[1])
    h, w = depth.shape
    if not (0 <= cx < w and 0 <= cy < h):
        raise GeometryError(f"centroid {centroid_px} outside depth {w}x{h}")
    depth_m, quality = _depth_window_median(depth, cx, cy)
    if debug_output_dir:
        try:
            quality.update(_write_depth_debug_images(
                depth, cx, cy, rgb_image_path, debug_output_dir))
        except Exception as exc:  # noqa: BLE001 - debug images must not break motion
            quality["depth_debug_image_error"] = str(exc)

    fx, fy = float(intrinsics["fx"]), float(intrinsics["fy"])
    px, py = float(intrinsics["cx"]), float(intrinsics["cy"])
    x_cam = (cx - px) / fx * depth_m
    y_cam = (cy - py) / fy * depth_m
    cam_point = np.array([x_cam, y_cam, depth_m, 1.0])

    if not hand_eye_json_path or not model_xml_path:
        # 纯数学单测路径：手眼单位阵
        t_cam_gripper = np.eye(4)
        t_base_gripper = np.eye(4)
    else:
        t_cam_gripper = _load_hand_eye(hand_eye_json_path)
        pos, rot = _fk_gripper_pose(joint_positions, model_xml_path)
        t_base_gripper = np.eye(4)
        t_base_gripper[:3, :3] = rot
        t_base_gripper[:3, 3] = pos

    base_point = t_base_gripper @ t_cam_gripper @ cam_point
    return Point3DResult(
        position=[float(v) for v in base_point[:3]],
        quality={**quality, "depth_m": depth_m},
    )
