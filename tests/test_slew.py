import math

import pytest

from pidstack import AntiWindup, Controller, PidConfig, RateLimiter, RateLimiterConfig, TrapezoidalProfiler


def test_standalone_asymmetric_and_retuning():
    cfg = RateLimiterConfig(rise_rate=2.0, fall_rate=3.0)
    limiter = RateLimiter(cfg)
    limiter.reset(0.5)
    assert limiter.reachable(0.25) == (-0.25, 1.0)
    assert limiter.value == 0.5
    assert limiter.update(10.0, 0.25) == 1.0
    assert limiter.update(-10.0, 0.1) == pytest.approx(0.7)
    limiter.configure(RateLimiterConfig.symmetric(1.0))
    assert limiter.value == pytest.approx(0.7)
    assert limiter.reachable(0.2) == pytest.approx((0.5, 0.9))
    limiter.configure(RateLimiterConfig(rise_rate=0.0, fall_rate=1.0))
    assert limiter.update(10.0, 1.0) == pytest.approx(0.7)


def test_invalid_rates_and_standalone_updates():
    for rate in (-1.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            RateLimiterConfig(rise_rate=rate, fall_rate=1.0)
        with pytest.raises(ValueError):
            RateLimiterConfig.symmetric(rate)
    cfg = RateLimiterConfig.symmetric(1.0)
    with pytest.raises(AttributeError):
        cfg.rise_rate = 2.0
    limiter = RateLimiter(cfg)
    limiter.reset(0.25)
    for dt in (0.0, -1.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            limiter.update(1.0, dt)
        assert limiter.value == 0.25
    with pytest.raises(ValueError):
        limiter.update(math.nan, 0.1)
    assert limiter.value == 0.25


def test_controller_slew_and_amplitude_priority():
    cfg = RateLimiterConfig(rise_rate=2.0, fall_rate=0.5)
    controller = Controller(PidConfig(kp=10.0), output_limits=(-1.0, 1.0), output_slew=cfg)
    controller.reset(10.0, 0.0, previous_output=0.0)
    assert controller.update(0.0, 0.25) == 0.5
    assert controller.update(0.0, 0.25) == 1.0
    controller.target = -10.0
    assert controller.update(0.0, 0.5) == 0.75
    # A narrower disjoint amplitude range takes priority, and the actual
    # limited output is the starting point of the following interval.
    controller.configure(PidConfig(kp=10.0), output_limits=(-1.0, 0.0))
    assert controller.update(0.0, 0.1) == 0.0
    assert controller.update(0.0, 0.2) == pytest.approx(-0.1)


def test_controller_config_and_disabled():
    cfg = RateLimiterConfig.symmetric(2.0)
    controller = Controller(PidConfig(kp=10.0), output_slew=cfg)
    controller.reset(5.0, 0.0, previous_output=0.25)
    assert controller.update(0.0, 0.25) == 0.75
    assert controller.output_slew_config.rise_rate == 2.0
    controller.configure_output_slew(RateLimiterConfig.symmetric(1.0))
    assert cfg.rise_rate == 2.0
    assert controller.output_slew_config.fall_rate == 1.0
    assert controller.update(0.0, 0.25) == 1.0
    plain = Controller(PidConfig(kp=10.0))
    assert plain.output_slew_config is None
    with pytest.raises(ValueError):
        plain.configure_output_slew(cfg)
    with pytest.raises(TypeError):
        Controller(output_slew=(1.0, 2.0))


def test_profile_and_slew_advance_once():
    cfg = RateLimiterConfig.symmetric(0.2)
    controller = Controller(
        PidConfig(kp=10.0),
        profiler=TrapezoidalProfiler(max_velocity=1.0, max_acceleration=2.0),
        output_slew=cfg,
        anti_windup=AntiWindup.PARTIAL_INTEGRATION,
    )
    controller.reset(0.0, 0.0)
    controller.target = 3.0
    first = controller.update(0.0, 0.5)
    assert first == pytest.approx(0.1)
    assert controller.reference.position == pytest.approx(0.25)
    assert controller.reference.velocity == pytest.approx(1.0)
    with pytest.raises(ValueError):
        controller.update(0.0, 0.0)
    assert controller.reference.position == pytest.approx(0.25)
    assert controller.update(0.0, 0.5) == pytest.approx(0.2)
    assert controller.reference.position == pytest.approx(0.75)


def test_partial_integration_uses_reachable_interval():
    controller = Controller(
        PidConfig(ki=1.0),
        anti_windup=AntiWindup.PARTIAL_INTEGRATION,
        output_slew=RateLimiterConfig.symmetric(0.5),
    )
    controller.reset(2.0, 0.0)
    assert controller.update(0.0, 1.0) == pytest.approx(0.5)
    controller.target = 0.0
    assert controller.update(0.0, 1.0) == pytest.approx(0.5)
