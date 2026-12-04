"""B601DMBackend pipeline tests using an injected FakeArm (no motors, no SDK)."""
import numpy as np

from rebot_hw_node.b601dm import B601DMBackend


class FakeArm:
    """Minimal RobotArm stand-in. mode='echo' tracks commands; 'frozen' never moves."""

    def __init__(self, num_joints=7, mode="echo", fb=None):
        self.num_joints = num_joints
        self.mode = mode
        self._fb = np.zeros(num_joints) if fb is None else np.asarray(fb, dtype=np.float64)
        self.last_cmd = None
        self.enabled = False
        self.mode_set = None
        self.estopped = False

    def connect(self): pass
    def enable(self): self.enabled = True
    def mode_pos_vel(self, vlim=None): self.mode_set = "pos_vel"; return True
    def get_positions(self, request=False): return self._fb.copy()
    def get_velocities(self, request=False): return np.zeros(self.num_joints)

    def pos_vel(self, pos, vlim=None):
        self.last_cmd = np.asarray(pos, dtype=np.float64)
        if self.mode == "echo":
            self._fb = self.last_cmd.copy()   # perfect tracking

    def estop(self): self.estopped = True
    def disconnect(self): pass


MANIFEST = {
    "arm_home": [0, 0, 0, 0, 0, 0], "arm_qpos_start": 7,
    "signs": [1, 1, 1, 1, 1, 1], "offsets": [0, 0, 0, 0, 0, 0],
    "vlim": [2, 2, 2, 3, 3, 3], "max_step": [0.1, 0.1, 0.1, 0.1, 0.1, 0.1],
    "max_tracking_error": 0.5, "tracking_breach_samples": 3,
    "grip_open_w": 0.085, "grip_open_angle": 0.0, "grip_closed_angle": 1.2,
}


def test_start_enables_and_sets_pos_vel():
    arm = FakeArm()
    b = B601DMBackend(MANIFEST, arm=arm)
    b.start()
    assert arm.enabled and arm.mode_set == "pos_vel"


# in-range for all joints (joints 2,3 have range -pi..0)
_TGT = np.array([0.3, -0.3, -0.3, 0.3, 0.3, 0.3])


def test_step_rate_limits_toward_target_and_includes_gripper():
    arm = FakeArm(mode="echo")
    b = B601DMBackend(MANIFEST, arm=arm)
    b.start()
    b.set_arm_target(_TGT)
    b.set_gripper_width(0.085)          # fully open -> angle 0.0
    b.step()
    assert arm.last_cmd is not None
    # one rate-limited step from 0 (max_step=0.1), direction per joint
    assert np.allclose(arm.last_cmd[:6], [0.1, -0.1, -0.1, 0.1, 0.1, 0.1])
    assert arm.last_cmd.size == 7               # gripper appended
    assert np.isclose(arm.last_cmd[6], 0.0)     # open angle


def test_state_layout_padded_and_reports_feedback():
    arm = FakeArm(mode="echo")
    b = B601DMBackend(MANIFEST, arm=arm)
    b.start()
    b.set_arm_target(_TGT)
    for _ in range(8):                  # converge (feedback lags command by a cycle)
        b.step()
    qpos, qvel = b.read_state()
    assert qpos.size == 7 + 6 + 2
    assert np.allclose(qpos[:7], 0.0)            # object slots padded
    assert np.allclose(qpos[7:13], _TGT, atol=1e-6)   # arm tracked to target at sim indices


def test_breach_triggers_estop_and_latches():
    arm = FakeArm(mode="frozen", fb=np.zeros(7))   # never tracks
    b = B601DMBackend(MANIFEST, arm=arm)
    b.start()
    b.set_arm_target(np.full(6, 2.0))              # far -> persistent tracking error
    for _ in range(3):
        b.step()
    assert b.breached and arm.estopped
    # further steps are no-ops once latched
    arm.last_cmd = None
    b.step()
    assert arm.last_cmd is None
