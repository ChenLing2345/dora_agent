"""dora node shell around the pure geometry functions."""
from __future__ import annotations

import json
import os

# NOTE: dora/pyarrow import 下沉到 main_loop（本机无 dora，单测只测 compute_from_payload）

from valve_task_nodes.geometry import GeometryError, compute_handle_point


def compute_from_payload(payload: dict, hand_eye_json_path: str,
                         model_xml_path: str) -> dict:
    request_id = payload.get("request_id", "")
    try:
        result = compute_handle_point(
            centroid_px=payload["centroid_px"],
            depth_npy_path=payload["depth_path"],
            intrinsics=payload["intrinsics"],
            joint_positions=payload["joint_positions"],
            hand_eye_json_path=hand_eye_json_path,
            model_xml_path=model_xml_path,
            rgb_image_path=payload.get("rgb_image_path"),
            debug_output_dir=payload.get("debug_output_dir"),
        )
        return {"request_id": request_id, "position": result.position,
                "quality": result.quality}
    except (GeometryError, KeyError, TypeError, ValueError) as exc:
        # I5: 标定文件畸形（rpy 含字符串、translation 长度错）会在 rpy dict
        # 分支抛 ValueError；壳必须兜底返回 error，否则节点进程永久死亡
        return {"request_id": request_id, "error": str(exc)}


def main_loop(node) -> None:
    import pyarrow as pa  # 下沉：本机无 dora/pyarrow

    hand_eye = os.environ.get(
        "VALVE_HAND_EYE_FILE",
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                     "gemini335_hand_eye.json"),
    )
    model_xml = os.environ.get("VALVE_MODEL_XML", "")  # 20T 经 yaml env 注入
    for event in node:
        if event["type"] != "INPUT" or event["id"] != "compute_request":
            continue
        payload = json.loads(event["value"].to_pylist()[0])
        out = compute_from_payload(payload, hand_eye, model_xml)
        print(f"[valve-task][geometry] request_id={payload.get('request_id','')}"
              f" position={out.get('position')} error={out.get('error')}",
              flush=True)
        node.send_output("point3d", pa.array([json.dumps(out)]))


def main() -> None:
    from dora import Node  # 下沉：本机无 dora

    main_loop(Node("geometry"))


if __name__ == "__main__":
    main()
