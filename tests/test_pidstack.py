import math

import pytest

from pidstack import AntiWindup, Controller, Pid, PidConfig


def test_proportional_controller():
    controller = Controller(PidConfig(kp=2.0))
    controller.reset(0.0, 0.0)
    controller.target = 1.0
    assert controller.update(0.5, 0.01) == 1.0
    assert controller.target == 1.0
    assert controller.config.kp == 2.0
    assert controller.output_limits == (None, None)


def test_pid_reference_history_and_partial_integration():
    config = PidConfig(ki=1.0)
    pid = Pid(config, anti_windup=AntiWindup.PARTIAL_INTEGRATION)
    pid.reset(0.0, 0.0)
    assert pid.update(2.0, 0.0, 1.0, output_limits=(-1.0, 1.0)) == 1.0
    assert pid.update(0.0, 0.0, 1.0, output_limits=(-1.0, 1.0)) == 1.0
    assert pid.update(-0.5, 0.0, 1.0, output_limits=(-1.0, 1.0)) == 0.5


def test_config_rejects_bad_values_and_is_immutable():
    with pytest.raises(ValueError):
        PidConfig(kp=math.nan)
    with pytest.raises(ValueError):
        PidConfig(tau_d=-1.0)
    config = PidConfig(kp=1.0)
    with pytest.raises(AttributeError):
        config.kp = 2.0


@pytest.mark.parametrize("dt", [0.0, -1.0, math.nan, math.inf])
def test_invalid_dt_does_not_advance_history(dt):
    cfg = PidConfig(ki=1.0)
    a, b = Controller(cfg), Controller(cfg)
    for controller in (a, b):
        controller.reset(1.0, 0.0)
    with pytest.raises(ValueError):
        a.update(0.0, dt)
    assert a.update(0.0, 0.1) == b.update(0.0, 0.1)


def test_invalid_measurement_target_or_configuration():
    c = Controller(PidConfig(kp=1), output_limits=(-1, 2))
    c.target = 1.0
    with pytest.raises(ValueError):
        c.target = math.inf
    assert c.target == 1.0
    with pytest.raises(ValueError):
        c.update(math.nan, 1)
    with pytest.raises(ValueError):
        c.configure(PidConfig(kp=7), output_limits=(3, 2))
    assert c.config.kp == 1.0
    assert c.output_limits == (-1.0, 2.0)


def test_retune_preserves_integral_history():
    c = Controller(PidConfig(ki=1.0), output_limits=(-3.0, 3.0))
    c.reset(1.0, 0.0)
    assert c.update(0.0, 0.5) == 0.5
    c.configure(PidConfig(ki=2.0))
    assert c.update(0.0, 0.5) == 1.5
    assert c.output_limits == (-3.0, 3.0)
    c.configure(PidConfig(ki=2.0), output_limits=(None, None))
    assert c.output_limits == (None, None)


def test_known_rust_reference_sequence():
    pid = Pid(PidConfig(kp=1.7, ki=0.8, kd=0.13, beta=0.65, gamma=0.25, tau_d=0.08),
              anti_windup=AntiWindup.PARTIAL_INTEGRATION)
    pid.reset(-0.2, 0.15)
    target = [0.3, 1.4, 1.4, -1.0, -0.7]
    measurement = [0.18, 0.2, 0.7, 0.6, -0.1]
    dt = [0.01, 0.05, 0.1, 0.017, 0.4]
    expected = [0.16368222222222223, 0.7, 0.203713086419753, -0.65, -0.65]
    for t, m, h, e in zip(target, measurement, dt, expected):
        assert pid.update(t, m, h, output_limits=(-0.65, 0.7)) == pytest.approx(e, abs=3e-14)

@pytest.mark.parametrize("controller_type", [Pid, Controller])
def test_anti_windup_enum(controller_type):
    assert controller_type().anti_windup == AntiWindup.NONE
    assert controller_type(anti_windup=AntiWindup.NONE).anti_windup == AntiWindup.NONE
    selected = controller_type(anti_windup=AntiWindup.PARTIAL_INTEGRATION)
    assert isinstance(selected.anti_windup, AntiWindup)
    assert selected.anti_windup == AntiWindup.PARTIAL_INTEGRATION
    assert selected.anti_windup != AntiWindup.NONE
    assert hash(selected.anti_windup) == hash(AntiWindup.PARTIAL_INTEGRATION)
    for invalid in ("partial_integration", "none", 0, True, None):
        with pytest.raises(TypeError):
            controller_type(anti_windup=invalid)
