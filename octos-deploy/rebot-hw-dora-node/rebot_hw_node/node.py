"""dora node: reBotArm execution backend (sim-swappable).

Drop-in replacement for the `mujoco_sim` node when running on real hardware. Same
dora I/O contract, so the rest of the dataflow (moveit_arm_node, planner, ik,
trajectory_executor, bridge, skills) is unchanged.

Inputs:
  joint_commands   <- trajectory_executor/joint_commands   (6 arm joint targets)
  gripper_command  <- moveit_arm/gripper_command           ({"width": meters})
  tick             <- dora timer                            (drives one control cycle)
Outputs:
  joint_positions, joint_velocities  (SIM qpos layout; ARM_QPOS_START unchanged)

NOTE: hardware needs no `gripper_merge` (that's MuJoCo-only glue) — this node takes
the gripper width directly. Backend selected by ROBOT_BACKEND (b601dm | loopback).
"""
from __future__ import annotations

import json
import os

import numpy as np


def _decode_floats(items) -> list:
    if len(items) == 1 and isinstance(items[0], str):
        return list(json.loads(items[0]))
    return [float(x) for x in items]


def main() -> None:  # pragma: no cover - requires dora runtime
    import pyarrow as pa
    from dora import Node

    from .backend import make_backend, load_manifest

    backend = make_backend(manifest=load_manifest())
    backend.start()
    print(f"[rebot_hw] backend={os.environ.get('ROBOT_BACKEND', 'loopback')} started", flush=True)

    node = Node()
    try:
        for event in node:
            if event["type"] != "INPUT":
                continue
            eid = event["id"]
            if eid == "joint_commands":
                backend.set_arm_target(np.asarray(_decode_floats(event["value"].to_pylist())))
            elif eid == "gripper_command":
                val = event["value"].to_pylist()[0]
                payload = json.loads(val) if isinstance(val, str) else val
                backend.set_gripper_width(float(payload["width"]))
            elif eid == "tick":
                if hasattr(backend, "step"):
                    backend.step()
                qpos, qvel = backend.read_state()
                node.send_output("joint_positions", pa.array(np.asarray(qpos, dtype=np.float64)))
                node.send_output("joint_velocities", pa.array(np.asarray(qvel, dtype=np.float64)))
    finally:
        backend.close()


if __name__ == "__main__":
    main()
