import numpy as np

from rebot_hw_node import mapping as M


def test_sim_real_roundtrip_with_signs_offsets():
    q_sim = np.array([0.1, -1.0, -1.5, 0.2, 0.0, 0.3])
    signs = np.array([1, -1, 1, -1, 1, 1.0])
    offsets = np.array([0.0, -0.5, 0.1, 0.0, 0.0, 0.2])
    q_real = M.sim_to_real(q_sim, signs, offsets)
    back = M.real_to_sim(q_real, signs, offsets)
    assert np.allclose(back, q_sim)


def test_unwrap_near_picks_nearest_branch():
    # target 3.10 rad with feedback near -3.18 -> should unwrap to ~ -3.18 branch
    out = M.unwrap_near(np.array([3.10]), np.array([-3.18]))
    assert abs(out[0] - (3.10 - 2 * np.pi)) < 1e-9


def test_clip_rate_limits_step():
    out = M.clip_rate(np.array([1.0, -1.0]), np.array([0.0, 0.0]), np.array([0.1, 0.2]))
    assert np.allclose(out, [0.1, -0.2])


def test_real_joint_limits_handles_sign_flip():
    lo = np.array([-1.0]); hi = np.array([2.0])
    rl, ru = M.real_joint_limits(lo, hi, np.array([-1.0]), np.array([0.0]), soft_margin=0.0)
    # sign flip swaps -> real range is [-2, 1]
    assert np.isclose(rl[0], -2.0) and np.isclose(ru[0], 1.0)


def test_gripper_width_angle_endpoints_and_inverse():
    ow, oa, ca = 0.085, 0.0, 1.2
    assert np.isclose(M.gripper_width_to_angle(0.085, ow, oa, ca), 0.0)   # open
    assert np.isclose(M.gripper_width_to_angle(0.0, ow, oa, ca), 1.2)     # closed
    mid = M.gripper_width_to_angle(0.0425, ow, oa, ca)
    assert np.isclose(M.gripper_angle_to_width(mid, ow, oa, ca), 0.0425, atol=1e-6)


def test_gripper_width_clamped():
    assert M.gripper_width_to_angle(10.0, 0.085, 0.0, 1.2) == 0.0   # over-open clamps


def test_build_state_vector_keeps_arm_at_qpos_start():
    arm = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    vec = M.build_state_vector(arm, 0.05, arm_qpos_start=7, gripper_slots=2)
    assert vec.size == 7 + 6 + 2
    assert np.allclose(vec[:7], 0.0)          # padded object slots
    assert np.allclose(vec[7:13], arm)        # arm at the sim indices
    assert np.allclose(vec[13:15], 0.05)      # gripper slots
