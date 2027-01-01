import math
import struct

import pytest

from pidstack import (
    AntiWindup, ControlTerms, Controller, Pid, PidConfig,
    RateLimiterConfig, TrapezoidalProfiler,
)


def snapshot(terms):
    return (
        terms.proportional, terms.integral, terms.derivative, terms.feedforward,
        terms.unclamped_output, terms.output, terms.effective_bounds,
    )


def bitwise_equal(a, b):
    return struct.pack("!d", a) == struct.pack("!d", b)


@pytest.mark.parametrize("mode", [AntiWindup.NONE, AntiWindup.PARTIAL_INTEGRATION])
def test_pid_terms_against_independent_recurrence(mode):
    config = PidConfig(kp=2, ki=1, kd=0.5, beta=0.5, gamma=0.25, tau_d=0.25)
    actual = Pid(config, anti_windup=mode)
    scalar = Pid(config, anti_windup=mode)
    for pid in (actual, scalar):
        pid.reset(0, 0)
    previous_target = previous_measurement = integral = derivative = 0.0
    for target, measurement, dt in [(2, 0.25, 0.25), (0.5, 0.4, 0.25),
                                    (-2, -0.2, 0.125), (1, 0, 0.5), (0, 0, 0.2)]:
        p = config.kp * (config.beta * target - measurement)
        derivative = (config.tau_d * derivative + config.gamma * (target - previous_target)
                      - (measurement - previous_measurement)) / (config.tau_d + dt)
        d = config.kd * derivative
        increment = config.ki * (target - measurement) * dt
        before = p + d + integral
        if mode == AntiWindup.PARTIAL_INTEGRATION:
            if increment > 0:
                increment = min(increment, max(0, 1 - before))
            else:
                increment = max(increment, min(0, -1 - before))
        integral += increment
        total = p + d + integral
        terms = actual.update_with_terms(target, measurement, dt, output_limits=(-1, 1))
        output = scalar.update(target, measurement, dt, output_limits=(-1, 1))
        assert isinstance(terms, ControlTerms)
        assert (terms.proportional, terms.integral, terms.derivative, terms.unclamped_output) == pytest.approx(
            (p, integral, d, total)
        )
        assert terms.output == pytest.approx(max(-1, min(total, 1)))
        assert bitwise_equal(output, terms.output)
        assert terms.feedforward is None
        assert terms.effective_bounds == (-1, 1)
        previous_target, previous_measurement = target, measurement


def test_terms_are_immutable_snapshots_and_unbounded_endpoints():
    pid = Pid(PidConfig(kp=2))
    terms = pid.update_with_terms(1, 0, 0.1)
    assert snapshot(terms) == (2, 0, 0, None, 2, 2, (None, None))
    for name in (
        "proportional", "integral", "derivative", "feedforward",
        "unclamped_output", "output", "effective_bounds",
    ):
        with pytest.raises(AttributeError):
            setattr(terms, name, 0)
    with pytest.raises(TypeError):
        ControlTerms()
    later = pid.update_with_terms(-2, 0, 0.1, output_limits=(None, 0.5))
    assert later.effective_bounds == (None, 0.5)
    assert snapshot(terms) == (2, 0, 0, None, 2, 2, (None, None))
    assert "feedforward=None" in repr(terms)


@pytest.mark.parametrize("profiled", [False, True])
@pytest.mark.parametrize("feedforward_enabled", [False, True])
@pytest.mark.parametrize("slew_enabled", [False, True])
@pytest.mark.parametrize("mode", [AntiWindup.NONE, AntiWindup.PARTIAL_INTEGRATION])
def test_controller_scalar_and_terms_paths_have_identical_state(
    profiled, feedforward_enabled, slew_enabled, mode,
):
    actual_calls, scalar_calls = [], []

    def ff(calls):
        def callback(reference, dt):
            sample = (reference.position, reference.velocity, reference.acceleration) if profiled else (reference,)
            calls.append((sample, dt))
            return 0.2 * sample[0]
        return callback

    options = dict(
        profiler=TrapezoidalProfiler(max_velocity=1, max_acceleration=2) if profiled else None,
        output_slew=RateLimiterConfig(rise_rate=1, fall_rate=2) if slew_enabled else None,
        output_limits=(-1, 1),
        anti_windup=mode,
    )
    config = PidConfig(kp=2, ki=0.7, kd=0.1, beta=0.4, gamma=0.3, tau_d=0.08)
    actual = Controller(config, feedforward=ff(actual_calls) if feedforward_enabled else None, **options)
    scalar = Controller(config, feedforward=ff(scalar_calls) if feedforward_enabled else None, **options)
    for c in (actual, scalar):
        c.reset(0, 0, previous_output=0.2)
    previous_output = 0.2
    for i in range(80):
        target = 2 if i < 30 else -1 if i < 65 else 0
        measurement = math.sin(i * 0.2)
        dt = (0.02, 0.13, 0.05)[i % 3]
        for c in (actual, scalar):
            c.target = target
        # Mix both update methods on one state; each is exactly one step.
        expected = scalar.update(measurement, dt)
        if i % 4 == 0:
            output = actual.update(measurement, dt)
        else:
            terms = actual.update_with_terms(measurement, dt)
            output = terms.output
            if feedforward_enabled:
                assert terms.feedforward == 0.2 * actual_calls[-1][0][0]
            else:
                assert terms.feedforward is None
            feedback = (terms.proportional + terms.derivative) + terms.integral
            total = feedback if terms.feedforward is None else feedback + terms.feedforward
            assert bitwise_equal(terms.unclamped_output, total)
            if slew_enabled:
                assert terms.effective_bounds == pytest.approx(
                    (max(-1, previous_output - 2 * dt), min(1, previous_output + dt))
                )
            else:
                assert terms.effective_bounds == (-1, 1)
        assert bitwise_equal(output, expected)
        previous_output = output
        ar, sr = actual.reference, scalar.reference
        if profiled:
            assert (ar.position, ar.velocity, ar.acceleration) == (sr.position, sr.velocity, sr.acceleration)
        else:
            assert ar == sr
        assert actual_calls == scalar_calls
        assert len(actual_calls) == (i + 1 if feedforward_enabled else 0)


def test_zero_feedforward_and_effective_bounds_after_retune():
    controller = Controller(
        PidConfig(kp=1), feedforward=lambda r, dt: 0.0,
        output_limits=(-2, 2), output_slew=RateLimiterConfig.symmetric(1),
    )
    controller.reset(0, 0, previous_output=1.5)
    controller.configure(PidConfig(kp=1), output_limits=(-0.5, 0.5))
    terms = controller.update_with_terms(0, 0.1)
    assert terms.feedforward == 0
    assert terms.effective_bounds == (0.5, 0.5)
    assert terms.unclamped_output == 0
    assert terms.output == 0.5
    assert controller.update_with_terms(0, 0.1).effective_bounds == pytest.approx((0.4, 0.5))


@pytest.mark.parametrize("kind", [Pid, Controller])
def test_terms_overflow_rejected_transactionally_but_scalar_contract_is_unchanged(kind):
    config = PidConfig(kp=1e308, ki=1, kd=1)
    actual, pristine, scalar = (kind(config) if kind is Pid else kind(config, output_limits=(-1, 1))
                                for _ in range(3))

    def run(c, target, method):
        if kind is Pid:
            return getattr(c, method)(target, 0, 0.5, output_limits=(-1, 1))
        c.target = target
        return getattr(c, method)(0, 0.5)

    for c in (actual, pristine, scalar):
        c.reset(0, 0)
    # Finite clipped output does not prove representable intermediates.
    assert run(scalar, 2, "update") == 1
    with pytest.raises(OverflowError, match="control terms"):
        run(actual, 2, "update_with_terms")
    for c in (actual, pristine):
        c.configure(PidConfig(ki=1, kd=1))
    # PID history was not committed, and the held Controller target is not reset by failure.
    if kind is Controller:
        assert actual.target == 2
    assert snapshot(run(actual, 0, "update_with_terms")) == snapshot(run(pristine, 0, "update_with_terms"))


def test_invalid_terms_update_does_not_advance_state_or_call_feedforward():
    calls = []
    controller = Controller(PidConfig(ki=1), feedforward=lambda r, dt: calls.append(r) or 0)
    controller.target = 1
    for measurement, dt in [(0, 0), (math.nan, 0.1), (0, math.inf)]:
        with pytest.raises(ValueError):
            controller.update_with_terms(measurement, dt)
    assert calls == []
    assert controller.update_with_terms(0, 0.1).integral == pytest.approx(0.1)
    pid = Pid(PidConfig(ki=1))
    for args, bounds in [((math.nan, 0, 0.1), (None, None)), ((1, 0, 0), (None, None)),
                         ((1, 0, 0.1), (2, -1))]:
        with pytest.raises(ValueError):
            pid.update_with_terms(*args, output_limits=bounds)
    assert pid.update_with_terms(1, 0, 0.1).integral == pytest.approx(0.1)


@pytest.mark.parametrize("profiled", [False, True])
@pytest.mark.parametrize("slew_enabled", [False, True])
def test_callback_failure_rolls_back_terms_update(profiled, slew_enabled):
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
        output_limits=(-1, 1), anti_windup=AntiWindup.PARTIAL_INTEGRATION,
    )
    config = PidConfig(kp=1, ki=1, kd=0.1, tau_d=0.1)
    actual = Controller(config, feedforward=ff, **options)
    pristine = Controller(config, feedforward=lambda r, dt: 0.5, **options)
    for c in (actual, pristine):
        c.reset(0, 0)
        c.target = 2
    before = actual.update_with_terms(0.1, 0.1)
    assert snapshot(before) == snapshot(pristine.update_with_terms(0.1, 0.1))
    fail = True
    with pytest.raises(Failed) as raised:
        actual.update_with_terms(0.4, 0.1)
    assert raised.value is failure
    assert len(calls) == 2
    fail = False
    assert snapshot(actual.update_with_terms(0.2, 0.1)) == snapshot(pristine.update_with_terms(0.2, 0.1))
    assert len(calls) == 3


@pytest.mark.parametrize("value", [math.inf, -math.inf, math.nan])
def test_nonfinite_terms_feedforward_rejected_even_when_bounded(value):
    controller = Controller(output_limits=(-1, 1), feedforward=lambda r, dt: value)
    with pytest.raises(OverflowError, match="feedforward"):
        controller.update_with_terms(0, 0.1)



def test_terms_callback_non_numeric_result_and_reentry():
    controller = Controller(feedforward=lambda r, dt: object())
    with pytest.raises(TypeError):
        controller.update_with_terms(0, 0.1)

    controller = None

    def ff(reference, dt):
        return controller.update_with_terms(0, dt).output

    controller = Controller(
        profiler=TrapezoidalProfiler(max_velocity=1, max_acceleration=2),
        feedforward=ff,
    )
    controller.reset(0, 0)
    controller.target = 1
    with pytest.raises(RuntimeError):
        controller.update_with_terms(0, 0.1)
    assert controller.reference.position == 0
