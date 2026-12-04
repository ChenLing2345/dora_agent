import numpy as np

from rebot_hw_node.safety import SafetyGuard


def _guard(max_step=0.1, max_tracking=0.5, breach_samples=3):
    return SafetyGuard(real_lower=np.full(6, -3.2), real_upper=np.full(6, 3.2),
                       max_step=np.full(6, max_step),
                       max_tracking_error=max_tracking, breach_samples=breach_samples)


def test_rate_limit_clamps_command_change():
    g = _guard(max_step=0.1)
    g.initialize(np.zeros(6))
    res = g.step(np.full(6, 1.0), np.zeros(6))
    assert np.allclose(res.command, 0.1)        # one step toward target
    assert not res.breached


def test_joint_limit_clip():
    g = _guard(max_step=10.0)
    g.initialize(np.zeros(6))
    res = g.step(np.full(6, 99.0), np.zeros(6))
    assert np.all(res.command <= 3.2 + 1e-9)


def test_tracking_breach_after_consecutive_samples():
    g = _guard(max_tracking=0.5, breach_samples=3)
    g.initialize(np.zeros(6))
    feedback = np.zeros(6)            # frozen feedback
    target = np.full(6, 2.0)         # far -> persistent tracking error
    breaches = [g.step(target, feedback).breached for _ in range(3)]
    assert breaches == [False, False, True]   # breaches only after 3rd consecutive


def test_no_breach_when_tracking_ok():
    g = _guard(max_tracking=0.5, breach_samples=3)
    g.initialize(np.zeros(6))
    for _ in range(10):
        # feedback follows command closely -> small error, never breaches
        res = g.step(np.full(6, 0.05), np.full(6, 0.04))
        assert not res.breached


def test_breach_counter_resets_on_good_cycle():
    g = _guard(max_tracking=0.5, breach_samples=3)
    g.initialize(np.zeros(6))
    g.step(np.full(6, 2.0), np.zeros(6))   # bad
    g.step(np.full(6, 2.0), np.zeros(6))   # bad
    g.step(np.full(6, 0.0), np.zeros(6))   # good -> reset
    assert not g.step(np.full(6, 2.0), np.zeros(6)).breached  # only 1 bad since reset
