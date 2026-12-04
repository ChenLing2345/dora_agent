"""可乐抓取几何：valve `compute_handle_point` 的薄封装 -> 抓取中心/接近点/姿态。

深度反投影、FK、手眼变换的 3D 链全部复用 adora-nano-valve-operate 的
valve_task_nodes.geometry（compute_handle_point / _load_hand_eye /
_fk_gripper_pose / _rpy_to_rot），本模块只做三件事：

1. 表面点 P_surface（基座系，米）——compute_handle_point 直接返回；
2. 抓取中心 P_grasp = P_surface + 光轴方向(基座系) × grasp_center_offset_m
   （沿光轴向物体推进）；接近点 P_approach = P_grasp − 光轴方向 ×
   approach_clearance_m（沿光轴向相机退）。全部基座系，与 bridge
   move_to_pose 同口径；
3. rpy = 当前 gripper 姿态（FK 旋转矩阵的 ZYX 分解，valve `_rpy_to_rot`
   的逆），即 detect-pose 下手腕朝向（夹爪水平前伸）；
4. 横向接近偏移 lateral_offset_m：瞄准线（grasp/approach）整体往画面
   左侧（相机 −X = 固定片一侧）平移，让固定片推进时离瓶身留出间隙——
   单动片夹爪的固定片相对 pinch 线位置恒定（≈闭合宽度/2），开爪只把
   动片摆开，固定片侧间隙不会变大，直线推进会贴瓶身扫过碰倒瓶
   （2026-09-15 现场观察）。偏移只在水平面内（夹爪水平开合；相机有
   roll 时画面左的竖直分量投影掉）。正值 = 画面左（固定片侧）。

坐标轴约定：相机光轴 = 相机系 +Z = 深度方向（指向物体）——valve 的
compute_handle_point 以 z_cam = depth_m 反投影，故光轴的基座系方向 =
(R_base_gripper @ R_cam_in_gripper) 的第三列。brief 所述"从 hand-eye
旋转矩阵取第三列"即 R_cam_in_gripper[:, 2]（光轴在 gripper 系），此处
再经 FK 旋转转到基座系，与基座系表面点对齐口径。

与 compute_handle_point 相同的约定：hand_eye_json_path / model_xml_path
任一为空 => 纯数学路径（手眼与 FK 均为单位阵，rpy=[0,0,0]），
供无 mujoco 的纯计算单测使用。
"""
from __future__ import annotations

import os
import sys

import numpy as np

# valve skill 独立部署（20T: ~/.octos/skills/adora-nano-valve-operate，见 object-task.yaml
# camera 节点），不在本 skill 的 PYTHONPATH 内：按 env > 20T 部署路径 >
# 本机开发路径注入。若 valve_task_nodes 已被同进程其它节点导入则不动 sys.path。
if "valve_task_nodes" not in sys.modules:
    for _candidate in (
        os.environ.get("VALVE_SKILL_DIR", ""),
        "/home/HwHiAiUser/.octos/skills/adora-nano-valve-operate",
        "/home/dora/gosim/valve-detect-skill/skill",
    ):
        if _candidate and os.path.isdir(_candidate) and _candidate not in sys.path:
            sys.path.insert(0, _candidate)

from valve_task_nodes import geometry as valve_geometry  # noqa: E402

GeometryError = valve_geometry.GeometryError

__all__ = ["compute_grasp_target", "GeometryError", "_rot_to_rpy",
           "rpy_to_quat"]


def solve_locked_roll_joints(joint_positions: list[float],
                             target_position: list[float],
                             model_xml_path: str) -> list[float]:
    """锁定 wrist_roll 的关节空间 IK（valve 方案 A 复用，坑 27）。

    2026-09-14 真机两次失败后转向：bridge DE IK（move_to_pose）只最小化
    位置误差——wrist_roll 绕接近轴旋转不影响 pinch 位置（<=1.5cm），是
    冗余自由度。恒等四元数与 FK 四元数方案都未能约束它，夹爪中途扭转
    影响抓取。valve 的 solve_press_joints：L-BFGS-B 解前 4 关节使 pinch
    到目标位置、roll 锁定当前值，joint-space 执行。
    """
    return valve_geometry.solve_press_joints(
        joint_positions, target_position, model_xml_path)


def pinch_position(joint_positions: list[float], model_xml_path: str) -> list[float]:
    """Read the modeled pinch point from the current five joint positions."""
    import mujoco

    model = mujoco.MjModel.from_xml_path(model_xml_path)
    data = mujoco.MjData(model)
    pinch_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "pinch")
    if pinch_id < 0:
        raise GeometryError("pinch site not found in model")
    hinge_adrs = [model.jnt_qposadr[jid] for jid in range(model.njnt)
                  if model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_HINGE]
    if len(hinge_adrs) < 5 or len(joint_positions) < 5:
        raise GeometryError("five arm joints are required for pinch FK")
    for value, adr in zip(joint_positions[:5], hinge_adrs[:5]):
        data.qpos[adr] = float(value)
    mujoco.mj_forward(model, data)
    return [float(v) for v in data.site_xpos[pinch_id]]


def vertical_joint_path_ok(start_joints: list[float], end_joints: list[float],
                           model_xml_path: str, max_xy_m: float = 0.008) -> bool:
    """Reject a joint-space lift whose modeled pinch path swerves forward."""
    import mujoco

    model = mujoco.MjModel.from_xml_path(model_xml_path)
    data = mujoco.MjData(model)
    pinch_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "pinch")
    hinge_adrs = [model.jnt_qposadr[jid] for jid in range(model.njnt)
                  if model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_HINGE][:5]
    if pinch_id < 0 or len(hinge_adrs) < 5:
        raise GeometryError("arm model lacks pinch site or five joints")
    q0 = np.asarray(start_joints[:5], dtype=np.float64)
    q1 = np.asarray(end_joints[:5], dtype=np.float64)

    def fk(q):
        for value, adr in zip(q, hinge_adrs):
            data.qpos[adr] = float(value)
        mujoco.mj_forward(model, data)
        return np.asarray(data.site_xpos[pinch_id], dtype=np.float64).copy()

    start = fk(q0)
    previous_z = start[2]
    for fraction in np.linspace(0.1, 1.0, 10):
        point = fk(q0 + (q1 - q0) * fraction)
        if np.linalg.norm(point[:2] - start[:2]) > max_xy_m:
            return False
        if point[2] < previous_z - 0.003:
            return False
        previous_z = point[2]
    return previous_z > start[2] + 0.002


def rpy_to_quat(rpy: list[float]) -> list[float]:
    """[roll, pitch, yaw]（ZYX）→ 四元数 [w, x, y, z]。

    与 _rot_to_rpy 互逆（同一 ZYX 约定，valve `_rpy_to_rot` 的逆）。
    move_to_pose 用它把 FK 腕部真实朝向传给 moveit——恒等四元数会让
    IK 大幅扭转 wrist_roll 来补偿（2026-09-14 真机观察）。
    """
    roll, pitch, yaw = (float(v) for v in rpy)
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    # Rz(yaw) @ Ry(pitch) @ Rx(roll) 的四元数合成：q = qz * qy * qx
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return [float(w), float(x), float(y), float(z)]


def _rot_to_rpy(rot) -> list[float]:
    """3x3 旋转矩阵 -> [roll, pitch, yaw]（ZYX 分解，valve `_rpy_to_rot` 的逆）。

    _rpy_to_rot 构造 R = Rz(yaw) @ Ry(pitch) @ Rx(roll)，反解：
    pitch = asin(-R[2,0])，roll = atan2(R[2,1], R[2,2])，yaw = atan2(R[1,0], R[0,0])。
    """
    r = np.asarray(rot, dtype=np.float64)
    if r.shape != (3, 3):
        raise GeometryError(f"bad rotation shape for rpy: {r.shape}")
    pitch = float(np.arcsin(np.clip(-r[2, 0], -1.0, 1.0)))
    if abs(np.cos(pitch)) > 1e-9:
        roll = float(np.arctan2(r[2, 1], r[2, 2]))
        yaw = float(np.arctan2(r[1, 0], r[0, 0]))
    else:
        # gimbal lock 附近 roll/yaw 不可分：roll 取 0，yaw 由 R[0,1]/R[1,1] 反解
        roll = 0.0
        yaw = float(np.arctan2(-r[0, 1], r[1, 1]))
    return [roll, pitch, yaw]


def compute_grasp_target(pick_px: list[float], depth_npy_path: str,
                         intrinsics: dict, joint_positions: list[float],
                         model_xml_path: str, hand_eye_json_path: str,
                         grasp_center_offset_m: float,
                         approach_clearance_m: float,
                         lateral_offset_m: float = 0.0,
                         cap_width_m: float = 0.0,
                         pinch_cal_radius_m: float = 0.033,
                         z_offset_m: float = 0.0,
                         rgb_image_path: str = "",
                         debug_output_dir: str = "") -> dict:
    """由像素抓取点计算抓取中心/接近点/姿态（全部基座系）。

    参数:
        pick_px: 像素抓取点 [u, v]（VLM 选的罐身中部）。
        depth_npy_path: 深度图 .npy（uint16 mm）。
        intrinsics: {"fx", "fy", "cx", "cy", ...} 相机内参。
        joint_positions: 当前 5 关节角（rad），用于 FK 与姿态 rpy。
        model_xml_path: mjcf 模型路径；空则纯数学路径。
        hand_eye_json_path: 手眼标定 json；空则纯数学路径。
        grasp_center_offset_m: 表面点 -> 罐中心的推进量（沿光轴向物体）。
        approach_clearance_m: 预接近点与抓取中心的距离（沿光轴向相机）。
        lateral_offset_m: 瞄准线横向偏移（正值 = 画面左 = 固定片侧，
            见模块 docstring 第 4 条；只平移不改变高度，默认 0）。
        cap_width_m: 瓶盖直径（米，配置写死，现场实测）。>0 时据此推导
            闭合宽度（−2mm）/推进量（半径+3mm）/不对称补偿；0 时全部
            回退调用方传入的配置值。
        pinch_cal_radius_m: pinch 标定物体的半径（66mm 罐 = 0.033）。
            不对称补偿 = 瞄准线朝动片方向退 (标定半径 − 盖半径)。
        rgb_image_path / debug_output_dir: 透传 valve compute_handle_point
            的调试可视化参数——debug_output_dir 非空时在该目录生成
            latest_depth.jpg（深度伪彩）+ latest_depth_overlay.jpg
            （RGB+深度叠加，需要 rgb_image_path 可读；valve 同款，
            供现场标定抓取点观察，失败不阻断计算）。

    返回:
        {"surface_position": [x,y,z], "grasp_position": [x,y,z],
         "approach_position": [x,y,z], "rpy": [r,p,y]}，坐标全部基座系。
    """
    surface_result = valve_geometry.compute_handle_point(
        centroid_px=pick_px,
        depth_npy_path=depth_npy_path,
        intrinsics=intrinsics,
        joint_positions=joint_positions,
        hand_eye_json_path=hand_eye_json_path,
        model_xml_path=model_xml_path,
        rgb_image_path=rgb_image_path or None,
        debug_output_dir=debug_output_dir or None,
    )
    surface = np.asarray(surface_result.position, dtype=np.float64)

    # 瓶盖直径（3cm，配置写死）：据此推导推进量
    # （盖半径+3mm 余量）。闭合宽度不从这里推导——命令宽度与物理间隙
    # 严重不符（后端线性换算+旋转动片，命令 10mm 才贴住 3cm 盖），
    # 闭合宽度用标定的 grasp_close_width_m（8mm）。
    if float(cap_width_m) > 0:
        grasp_center_offset_m = float(cap_width_m) / 2.0 + 0.003

    if hand_eye_json_path and model_xml_path:
        t_cam_gripper = valve_geometry._load_hand_eye(hand_eye_json_path)
        _, rot_base_gripper = valve_geometry._fk_gripper_pose(
            joint_positions, model_xml_path)
        rpy = _rot_to_rpy(rot_base_gripper)
    else:
        # 纯数学单测路径：手眼与 FK 均为单位阵（与 compute_handle_point 一致）
        t_cam_gripper = np.eye(4, dtype=np.float64)
        rot_base_gripper = np.eye(3, dtype=np.float64)
        rpy = [0.0, 0.0, 0.0]

    # 光轴基座系单位向量：相机 +Z 经 R_cam_in_gripper、R_base_gripper 转出
    axis_base = (rot_base_gripper @ t_cam_gripper[:3, :3])[:, 2]
    norm = float(np.linalg.norm(axis_base))
    if norm < 1e-9:
        raise GeometryError("degenerate camera optical axis (hand-eye/FK rotation)")
    axis_base = axis_base / norm

    # 横向接近偏移：瞄准线往画面左（相机 −X = 固定片侧）平移。夹爪水平
    # 开合 → 只取水平分量（相机 roll 的竖直分量投影掉后重新归一化）；
    # 相机直下视等退化场景（水平分量 ≈ 0）则不动偏移。
    lateral_shift = np.zeros(3, dtype=np.float64)
    if float(lateral_offset_m) != 0.0:
        cam_x_base = np.asarray(
            (rot_base_gripper @ t_cam_gripper[:3, :3])[:, 0],
            dtype=np.float64)
        left_dir = -cam_x_base
        left_dir[2] = 0.0
        norm = float(np.linalg.norm(left_dir))
        if norm > 1e-9:
            lateral_shift = left_dir / norm * float(lateral_offset_m)

    # 不对称夹爪瞄准补偿（方向经用户指正）：
    # pinch 是按 66mm 罐标定的"被夹物体中心"——固定片接触面恒在
    # pinch 的动片反方向 33mm 处。动片闭合把瓶盖推向固定片，盖中心
    # 最终 = 瞄准线 + (33mm − 盖半径)×(动片方向)。要让瓶盖留在原处，
    # 瞄准线应朝动片方向退 (pinch_cal_radius_m − 盖半径)。盖半径来自
    # 配置的 cap_width_m；未配置时补偿为 0（保持旧行为）。
    aim_shift = np.zeros(3, dtype=np.float64)
    if cap_width_m:
        moving_dir = np.asarray(rot_base_gripper[:, 1], dtype=np.float64)
        moving_dir[2] = 0.0  # 水平面内
        norm = float(np.linalg.norm(moving_dir))
        if norm > 1e-9:
            aim_shift = moving_dir / norm * (
                float(pinch_cal_radius_m) - cap_width_m / 2.0)

    grasp = surface + axis_base * float(grasp_center_offset_m) \
        + lateral_shift + aim_shift
    # 纵向补偿（正=抬高， 观察抓取点低 1~2cm）：舵机下垂
    # 在眼在手上互相抵消，偏低主要来自 VLM 选点偏下/手眼标定 Z 分量，
    # 用 z_offset_m 标定补偿
    if float(z_offset_m) != 0.0:
        grasp[2] += float(z_offset_m)
    approach = grasp - axis_base * float(approach_clearance_m)

    # valve 只把抓取点十字画在叠加图上，纯深度图（latest_depth.jpg）没有
    # 标记——核对抓取点不便。此处补画（valve 同款三层矩形+十字），
    # 失败不阻断（纯调试图， 反馈）。
    if debug_output_dir:
        _mark_depth_image(os.path.join(debug_output_dir, "latest_depth.jpg"),
                          pick_px, intrinsics)

    return {
        "surface_position": surface.tolist(),
        "grasp_position": grasp.tolist(),
        "approach_position": approach.tolist(),
        "rpy": rpy,
    }


def _mark_depth_image(vis_path: str, pick_px: list[float],
                      intrinsics: dict) -> None:
    """在纯深度调试图上画抓取点标记（valve 叠加图同款样式）。

    深度图尺寸可能小于 RGB：标记坐标按 intrinsics 的 width/height 缩放。
    任何失败静默返回——调试图不能阻断主流程。
    """
    if not os.path.isfile(vis_path):
        return
    try:
        import cv2
    except ImportError:
        return
    img = cv2.imread(vis_path)
    if img is None:
        return
    rgb_w = float(intrinsics.get("width") or img.shape[1])
    rgb_h = float(intrinsics.get("height") or img.shape[0])
    u = int(round(float(pick_px[0]) * img.shape[1] / rgb_w))
    v = int(round(float(pick_px[1]) * img.shape[0] / rgb_h))
    for size, color in ((30, (255, 255, 255)), (15, (0, 255, 255)),
                        (5, (0, 0, 255))):
        half = size // 2
        x0, y0 = max(0, u - half), max(0, v - half)
        x1, y1 = min(img.shape[1] - 1, u + half), min(img.shape[0] - 1, v + half)
        cv2.rectangle(img, (x0, y0), (x1, y1), color, 1)
    cv2.drawMarker(img, (u, v), (0, 0, 255), markerType=cv2.MARKER_CROSS,
                   markerSize=16, thickness=2)
    try:
        cv2.imwrite(vis_path, img)
    except cv2.error:
        pass
