# rebot-hw-dora-node

Hardware execution backend for the **reBotArm B601-DM** as a dora node. It is a
**drop-in replacement for the `mujoco_sim` node** — same dora I/O contract — so the
rest of the octos stack (`moveit_arm_node`, planner, IK, trajectory_executor,
bridge, the skill pack, the `RobotConfig`, the MuJoCo model used for IK) runs
**unchanged** on real hardware.

```
                         control commands                     state feedback
  trajectory_executor ── joint_commands ──┐         ┌── joint_positions ──► planner / executor / moveit_arm
  moveit_arm ────────── gripper_command ──┤         │   joint_velocities
                                          ▼         │
                            ┌──────────── rebot_hw node ───────────┐
            ROBOT_BACKEND = │  b601dm  -> B601DMBackend (motors)    │
                            │  loopback-> LoopbackBackend (dev/CI)  │
                            └───────────────────────────────────────┘
```

The `if sim_only: MujocoRobot() else: B601DMHardware()` choice is made by **which
node the dataflow runs**: sim uses the existing `mujoco_sim`; hardware uses this
node. Both honor the `RobotBackend` contract (`backend.py`).

## Layout

```
rebot_hw_node/
  backend.py    RobotBackend Protocol + make_backend(ROBOT_BACKEND)
  mapping.py    sim<->real calibration, 2pi unwrap, rate clamp, gripper width<->angle,
                state-vector padding (keeps ARM_QPOS_START=7 -> downstream unchanged)
  safety.py     SafetyGuard: joint-limit clip + per-cycle rate limit + tracking-error
                breach (-> e-stop). Ported from the proven sim2real script, non-raising.
  b601dm.py     B601DMBackend: reBot RobotArm (POS_VEL) + gripper, guarded. motorbridge.
  lerobot_backend.py  LeRobotBackend: ONE backend for the whole LeRobot arm family
                (SO-100/101, koch, omx, openarm, rebot_b601) — LeRobot's unified Robot
                API (dict actions, degrees, 0-100% gripper). Adding such an arm = a
                manifest, no new backend code. Lazy SDK import, injectable robot.
  loopback.py   LoopbackBackend: echoes commands as state (no deps), N-DOF, for CI.
  node.py       the dora node.
manifests/rebot-hw.json   reBot calibration (signs/offsets/vlim/max_step/gripper angles)
manifests/so101-hw.json   SO-101 (5-DOF, LeRobot) — lerobot_class + motor order + calib
dataflows/rebot-hw-mujoco-bridge.yaml   sim dataflow with mujoco_sim+gripper_merge -> rebot_hw
tests/        pure-logic unit tests (run without hardware)
```

## Why no `gripper_merge`

`gripper_merge` is MuJoCo-only glue (MuJoCo takes one control vector). On hardware
this node takes the SPEC `gripper_command` ({"width": meters}) directly and maps it
to the gripper motor angle via the manifest's `grip_open_angle`/`grip_closed_angle`.

## Install / run

```bash
pip install -e .                 # pure logic + loopback (no hardware)
pip install -e .[hardware]       # adds reBotArm_control_py / motorbridge (on the robot)
python -m pytest tests -q        # unit tests, no hardware

# dataflow (hardware): resolve ${DM2} + ./venv-python, set the manifest, then:
ROBOT_BACKEND=b601dm  ROBOT_MANIFEST=manifests/rebot-hw.json dora start dataflows/rebot-hw-mujoco-bridge.yaml
ROBOT_BACKEND=lerobot ROBOT_MANIFEST=manifests/so101-hw.json dora start dataflows/rebot-hw-mujoco-bridge.yaml
# dev without motors (any robot):
ROBOT_BACKEND=loopback ROBOT_MANIFEST=manifests/so101-hw.json dora start dataflows/rebot-hw-mujoco-bridge.yaml
```

## One backend, many arms

`ROBOT_BACKEND` selects the backend: `b601dm` (reBot via motorbridge), `lerobot`
(SO-101 / koch / omx / openarm / rebot_b601 via LeRobot's unified Robot API), or
`loopback` (dev/CI). Adding a LeRobot-family arm is a **manifest only** — name the
`lerobot_class`, motor order, `num_joints`, and calibration. No new backend code:
```bash
echo "see manifests/so101-hw.json"
```

## Bring-up order (safety first)

1. `ROBOT_BACKEND=loopback` — verify the dataflow + bridge + skills end-to-end.
2. Bench-test motors off the dataflow (enable, POS_VEL a static target, e-stop).
3. **Calibrate** `signs` / `offsets` (match the MuJoCo zero/direction to the motor
   convention — see `rebot_mujoco_sim2real_position_setting.py --calibrate-current-as-keyframe`)
   and the gripper `open`/`closed` angles. Put them in `manifests/rebot-hw.json`.
4. `ROBOT_BACKEND=b601dm` with conservative `vlim`/`max_step`; joint moves first,
   then the full pick-and-place (object pose hand-specified until perception exists).

## Known integration notes

- **One bus, 7 motors:** arm (0x01–0x06) + gripper (0x07) share `/dev/ttyACM0`.
  Use a single combined `arm.yaml` (7 motors) via `arm_cfg_path` so one
  `RobotArm`/`Controller` owns the bus (two Controllers would double-open the port).
  If only 6 motors are configured, gripper control is skipped.
- **Object sensing:** sim reads the object pose from qpos; on hardware, a perception
  node should serve the same `/ball` HTTP the skill already GETs. Until then, pass
  the pick pose explicitly.
