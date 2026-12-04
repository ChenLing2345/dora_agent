"""LeRobotBackend (SO-101, 5-DOF) tests via a fake LeRobot Robot — no SDK, no motors.

Proves one generic backend drives a LeRobot-family arm: dict actions keyed
"<motor>.pos", degrees units, 0-100% gripper, and a 5-DOF arm padded into the sim
qpos layout (ARM_QPOS_START unchanged).
"""
import numpy as np

from rebot_hw_node.backend import make_backend
from rebot_hw_node.lerobot_backend import LeRobotBackend

SO101 = {
    "lerobot_class": "lerobot.robots.so_follower.SO101Follower",
    "num_joints": 5, "arm_qpos_start": 7, "gripper_slots": 1,
    "motor_names": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
    "gripper_name": "gripper", "use_degrees": True,
    "arm_home": [0.0, -1.0, 1.0, 0.0, 0.0],
    "signs": [1, 1, 1, 1, 1], "offsets": [0, 0, 0, 0, 0],
    "grip_open_w": 0.06, "grip_open_pct": 100.0, "grip_closed_pct": 0.0,
}


class FakeBus:
    def __init__(self): self.torque = True
    def disable_torque(self): self.torque = False


class FakeLeRobot:
    """Echoes send_action into get_observation (perfect tracking), dict API."""
    def __init__(self):
        self.is_connected = False
        self.sent = None
        self._obs = {}
        self.bus = FakeBus()

    def connect(self, calibrate=True): self.is_connected = True
    def send_action(self, action):
        self.sent = dict(action)
        self._obs = dict(action)   # echo as feedback
        return action
    def get_observation(self): return dict(self._obs)
    def disconnect(self): self.is_connected = False


def test_make_backend_lerobot_selects_class():
    b = make_backend("lerobot", manifest=SO101, arm=FakeLeRobot())
    assert isinstance(b, LeRobotBackend)


def test_send_action_is_dict_in_degrees_with_gripper_percent():
    fake = FakeLeRobot()
    b = LeRobotBackend(SO101, robot=fake)
    b.start()
    b.set_arm_target(np.array([0.0, -1.0, 1.0, 0.0, 0.0]))  # radians
    b.set_gripper_width(0.06)                                # fully open
    b.step()
    a = fake.sent
    assert set(a) == {"shoulder_pan.pos", "shoulder_lift.pos", "elbow_flex.pos",
                      "wrist_flex.pos", "wrist_roll.pos", "gripper.pos"}
    assert np.isclose(a["shoulder_lift.pos"], np.degrees(-1.0))   # rad -> deg
    assert np.isclose(a["elbow_flex.pos"], np.degrees(1.0))
    assert np.isclose(a["gripper.pos"], 100.0)                    # open -> 100%


def test_gripper_percent_scales():
    fake = FakeLeRobot()
    b = LeRobotBackend(SO101, robot=fake)
    b.start()
    b.set_gripper_width(0.0)
    b.step()
    assert np.isclose(fake.sent["gripper.pos"], 0.0)             # closed -> 0%


def test_read_state_roundtrips_5dof_into_sim_layout():
    fake = FakeLeRobot()
    b = LeRobotBackend(SO101, robot=fake)
    b.start()
    tgt = np.array([0.2, -0.8, 0.9, 0.1, -0.3])
    b.set_arm_target(tgt)
    b.set_gripper_width(0.03)
    b.step()                       # echo populates observation
    qpos, qvel = b.read_state()
    assert qpos.size == 7 + 5 + 1          # object pad + 5 arm + 1 gripper slot
    assert np.allclose(qpos[:7], 0.0)      # padded object slots
    assert np.allclose(qpos[7:12], tgt, atol=1e-9)   # 5-DOF arm at sim indices, deg->rad roundtrip
    assert np.isclose(qpos[12], 0.03)      # gripper width recovered


def test_estop_disables_torque():
    fake = FakeLeRobot()
    b = LeRobotBackend(SO101, robot=fake)
    b.start()
    b.estop()
    assert fake.bus.torque is False


def test_loopback_handles_5dof_so101():
    b = make_backend("loopback", manifest=SO101)
    b.start()
    b.set_arm_target(np.array([0.1, 0.2, 0.3, 0.4, 0.5]))
    qpos, _ = b.read_state()
    assert qpos.size == 7 + 5 + 1
    assert np.allclose(qpos[7:12], [0.1, 0.2, 0.3, 0.4, 0.5])


class FaultableRobot(FakeLeRobot):
    """断电/串口丢失期间 get_observation 抛错；支持外部直接改写观测。"""

    def __init__(self):
        super().__init__()
        self.faulted = False
        self.send_history = []

    def get_observation(self):
        if self.faulted:
            raise RuntimeError("There is no status packet!")
        return dict(self._obs)

    def send_action(self, action):
        self.send_history.append(dict(action))
        return super().send_action(action)

    def set_observation(self, obs):
        self._obs = dict(obs)


def _sent_arm_deg(sent):
    return np.array([sent[f"{n}.pos"] for n in SO101["motor_names"]])


def _obs_at_deg(deg):
    return {f"{n}.pos": float(v) for n, v in zip(SO101["motor_names"], deg)}


def test_recovery_after_outage_resyncs_target_to_current_position():
    # 断电期间人手摆到 reset；通电恢复后应追当前实测位置，而不是断电前的旧目标
    robot = FaultableRobot()
    b = LeRobotBackend(SO101, robot=robot)
    b.start()
    detect = np.array([0.0, -1.4, 0.8, 1.57, 0.0])
    b.set_arm_target(detect)
    b.step()  # 目标 = detect，观测回显 detect
    robot.faulted = True
    for _ in range(4):  # 连续 4 个失败周期 ≥ resync_after_failures(3)
        b.read_state()
    reset_deg = np.zeros(5)  # 人手把臂摆到 reset（全零度）
    robot.set_observation(_obs_at_deg(reset_deg))
    robot.faulted = False  # 通电
    b.read_state()  # 恢复
    b.step()
    assert np.allclose(_sent_arm_deg(robot.sent), reset_deg)


def test_single_cycle_blip_keeps_target():
    # 单次读取抖动（< 阈值）不应中断运动：恢复后仍追原目标
    robot = FaultableRobot()
    b = LeRobotBackend(SO101, robot=robot)
    b.start()
    detect = np.array([0.0, -1.4, 0.8, 1.57, 0.0])
    b.set_arm_target(detect)
    b.step()
    robot.faulted = True
    b.read_state()  # 仅 1 个失败周期
    robot.faulted = False
    b.read_state()
    b.step()
    assert np.allclose(_sent_arm_deg(robot.sent), np.degrees(detect))


def test_breach_recovers_with_resync_and_holds_current_position():
    # 断电时间超过 breach 阈值后恢复：清 breach 并把目标同步到当前位置，
    # 控制回路以"保持当前位置"方式重新接管，而不是追旧目标
    robot = FaultableRobot()
    manifest = dict(SO101, max_cached_state_reads=3, read_state_retries=1)
    b = LeRobotBackend(manifest, robot=robot)
    b.start()
    detect = np.array([0.0, -1.4, 0.8, 1.57, 0.0])
    b.set_arm_target(detect)
    b.step()
    robot.faulted = True
    for _ in range(5):  # ≥ max_cached_state_reads → breached
        b.read_state()
    assert b.breached is True
    reset_deg = np.zeros(5)
    robot.set_observation(_obs_at_deg(reset_deg))
    robot.faulted = False
    b.read_state()  # 恢复：重同步 + 清 breach
    assert b.breached is False
    b.step()  # 控制回路重新接管，但追当前位置
    assert np.allclose(_sent_arm_deg(robot.sent), reset_deg)


def test_step_gated_while_reads_failing():
    # 读取失败期间（断电中）状态未知，step 不得向串口下发任何命令
    robot = FaultableRobot()
    b = LeRobotBackend(SO101, robot=robot)
    b.start()
    b.set_arm_target(np.array([0.0, -1.4, 0.8, 1.57, 0.0]))
    b.step()
    robot.faulted = True
    b.read_state()  # 失败，counter=1
    mark = len(robot.send_history)
    b.step()
    assert len(robot.send_history) == mark  # 门控拦截，无新下发


def test_recovery_tick_step_before_read_does_not_send_stale_target():
    # node.py 的 tick 顺序是先 step 后 read_state：
    # 恢复 tick 上 step 必须被门控拦下，通电后第一条下发就是当前位姿
    robot = FaultableRobot()
    b = LeRobotBackend(SO101, robot=robot)
    b.start()
    detect = np.array([0.0, -1.4, 0.8, 1.57, 0.0])
    b.set_arm_target(detect)
    b.step()
    robot.faulted = True
    for _ in range(4):
        b.read_state()
    reset_deg = np.zeros(5)
    robot.set_observation(_obs_at_deg(reset_deg))
    robot.faulted = False  # 通电
    mark = len(robot.send_history)
    b.step()          # tick 顺序：step 先（counter=4>0，须被门控）
    b.read_state()    # 恢复 + 重同步
    b.step()
    post = robot.send_history[mark:]
    assert post, "通电后应有下发"
    assert np.allclose(_sent_arm_deg(post[0]), reset_deg)  # 第一条就是当前位姿


def test_read_state_does_not_overwrite_commanded_gripper_width():
    # 每 tick 用实测覆盖命令宽度会把开夹命令拉回闭合值（2026-09-08 根因）
    fake = FakeLeRobot()
    b = LeRobotBackend(SO101, robot=fake)
    b.start()
    b.set_gripper_width(0.0)   # 命令闭合
    b.step()                   # 观测回显闭合（gripper.pos=0）
    b.set_gripper_width(0.06)  # 命令张开
    b.read_state()             # 舵机尚未运动，观测仍是闭合——不得覆盖命令
    b.step()
    assert np.isclose(fake.sent["gripper.pos"], 100.0)  # 仍按命令发张开
