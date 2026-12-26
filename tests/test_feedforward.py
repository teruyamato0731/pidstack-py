import gc
import math
import weakref

import pytest

from pidstack import (
    AntiWindup, Controller, PidConfig, ProfileReference,
    RateLimiterConfig, TrapezoidalProfiler,
)


def test_direct_callback_is_called_once_and_uses_held_target():
    calls = []

    def ff(target, dt):
        calls.append((target, dt))
        assert isinstance(target, float)
        return 2 * target

    controller = Controller(PidConfig(kp=1), feedforward=ff)
    controller.reset(0, 0)
    assert calls == []
    controller.target = 2
    assert controller.update(1, 0.25) == 5
    assert calls == [(2.0, 0.25)]
    assert controller.reference == 2
    assert calls == [(2.0, 0.25)]


def test_profile_callback_receives_same_reference_as_controller_and_total_is_limited():
    calls = []

    def ff(reference, dt):
        assert isinstance(reference, ProfileReference)
        calls.append((reference, dt))
        return 5.0

    controller = Controller(
        PidConfig(kp=2, ki=1),
        profiler=TrapezoidalProfiler(max_velocity=1, max_acceleration=2),
        feedforward=ff,
        output_limits=(-1, 1),
        output_slew=RateLimiterConfig(rise_rate=1, fall_rate=2),
        anti_windup=AntiWindup.PARTIAL_INTEGRATION,
    )
    controller.reset(0, 0)
    controller.target = 3
    assert controller.update(0, 0.1) == pytest.approx(0.1)
    reference, dt = calls[0]
    current = controller.reference
    assert dt == 0.1
    assert (reference.position, reference.velocity, reference.acceleration) == (
        current.position, current.velocity, current.acceleration,
    )
    assert reference.position > 0
    assert controller.update(0, 0.1) == pytest.approx(0.2)
    assert len(calls) == 2
    assert controller.output_slew_config.rise_rate == 1
    controller.configure_output_slew(RateLimiterConfig.symmetric(0.5))
    assert controller.update(0, 0.1) == pytest.approx(0.25)
    with pytest.raises(AttributeError):
        reference.position = 0


@pytest.mark.parametrize("profiled", [False, True])
@pytest.mark.parametrize("slew_enabled", [False, True])
def test_callback_failure_rolls_back_native_state(profiled, slew_enabled):
    class Failed(RuntimeError):
        pass

    failure = Failed("original exception")
    fail = False
    calls = []

    def ff(reference, dt):
        calls.append(reference)
        if fail:
            raise failure
        return 0.5

    options = dict(
        profiler=TrapezoidalProfiler(max_velocity=1, max_acceleration=2) if profiled else None,
        output_slew=RateLimiterConfig.symmetric(1) if slew_enabled else None,
        anti_windup=AntiWindup.PARTIAL_INTEGRATION,
    )
    config = PidConfig(kp=1, ki=1, kd=0.1, tau_d=0.1)
    actual = Controller(config, feedforward=ff, **options)
    control = Controller(config, feedforward=lambda r, dt: 0.5, **options)
    for c in (actual, control):
        c.reset(0, 0)
        c.target = 2

    def reference(c):
        r = c.reference
        return (r.position, r.velocity, r.acceleration) if profiled else r

    assert actual.update(0.1, 0.1) == control.update(0.1, 0.1)
    previous = reference(actual)
    fail = True
    with pytest.raises(Failed) as raised:
        actual.update(0.4, 0.1)
    assert raised.value is failure
    assert reference(actual) == previous
    assert len(calls) == 2
    fail = False
    for measurement in (0.2, 0.5, -0.2, 0.7):
        assert actual.update(measurement, 0.1) == control.update(measurement, 0.1)
        assert reference(actual) == reference(control)


@pytest.mark.parametrize("value", [math.inf, -math.inf, math.nan])
def test_nonfinite_callback_result_is_rejected_even_when_output_is_bounded(value):
    controller = Controller(output_limits=(-1, 1), feedforward=lambda r, dt: value)
    with pytest.raises(OverflowError, match="feedforward"):
        controller.update(0, 0.1)


def test_noncallable_and_non_numeric_result():
    with pytest.raises(TypeError, match="callable"):
        Controller(feedforward=4)
    controller = Controller(feedforward=lambda r, dt: object())
    with pytest.raises(TypeError):
        controller.update(0, 0.1)


def test_invalid_dt_does_not_call_callback():
    def ff(reference, dt):
        pytest.fail("invalid update invoked callback")

    controller = Controller(feedforward=ff)
    with pytest.raises(ValueError):
        controller.update(0, 0)


def test_reentry_is_rejected_without_advancing_profile():
    controller = None

    def ff(reference, dt):
        return controller.update(0, dt)

    controller = Controller(
        profiler=TrapezoidalProfiler(max_velocity=1, max_acceleration=2),
        feedforward=ff,
    )
    controller.reset(0, 0)
    controller.target = 1
    with pytest.raises(RuntimeError):
        controller.update(0, 0.1)
    assert controller.reference.position == 0


def test_callback_cycle_is_collectible():
    class Callback:
        def __call__(self, reference, dt):
            return 0

    callback = Callback()
    reference = weakref.ref(callback)
    controller = Controller(feedforward=callback)
    callback.controller = controller
    del callback, controller
    gc.collect()
    assert reference() is None
