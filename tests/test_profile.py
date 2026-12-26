import math

import pytest

from pidstack import Controller, PidConfig, ProfileReference, TrapezoidalProfiler


def values(reference):
    assert isinstance(reference, ProfileReference)
    return reference.position, reference.velocity, reference.acceleration


def test_standalone_analytic_samples():
    p = TrapezoidalProfiler(max_velocity=1.0, max_acceleration=2.0)
    p.reset(0.0)
    assert values(p.update(2.0, 0.25)) == pytest.approx((0.0625, 0.5, 2.0))
    assert values(p.update(2.0, 0.25)) == pytest.approx((0.25, 1.0, 0.0))
    assert values(p.update(2.0, 0.5)) == pytest.approx((0.75, 1.0, 0.0))
    assert values(p.update(2.0, 10.0)) == (2.0, 0.0, 0.0)
    with pytest.raises(AttributeError):
        p.reference.position = 1.0


@pytest.mark.parametrize("target", [3.0, -3.0, 0.125])
def test_controller_owns_profile_and_advances_once_per_update(target):
    p = TrapezoidalProfiler(max_velocity=0.8, max_acceleration=1.5)
    p.reset(9.0)
    c = Controller(PidConfig(kp=1.0), profiler=p)
    c.reset(0.0, 0.0)
    c.target = target
    separate = TrapezoidalProfiler(max_velocity=0.8, max_acceleration=1.5)
    separate.reset(0.0)
    for _ in range(500):
        expected = separate.update(target, 0.02)
        assert c.update(0.0, 0.02) == expected.position
        assert values(c.reference) == values(expected)
        assert abs(expected.velocity) <= 0.8 + 1e-12
        assert abs(expected.acceleration) <= 1.5 + 1e-12
    assert values(c.reference) == (target, 0.0, 0.0)
    assert values(p.reference) == (9.0, 0.0, 0.0)
    assert c.profile_limits == (0.8, 1.5)


def test_direct_reference_and_disabled_profiler():
    c = Controller(PidConfig(kp=1.0))
    c.reset(0.0, 0.0)
    c.target = 2.0
    assert c.reference == 2.0
    assert c.update(1.0, 0.02) == 1.0
    assert c.profile_limits is None
    with pytest.raises(ValueError):
        c.configure_profile(max_velocity=1.0, max_acceleration=1.0)


def test_profile_invalid_calls_preserve_state():
    with pytest.raises(ValueError):
        TrapezoidalProfiler(max_velocity=0.0)
    p = TrapezoidalProfiler()
    p.reset(1.0, 0.5)
    before = values(p.reference)
    with pytest.raises(ValueError):
        p.configure(max_velocity=0.4, max_acceleration=1.0)
    with pytest.raises(ValueError):
        p.reset(7.0, 2.0)
    with pytest.raises(ValueError):
        p.update(math.nan, 0.02)
    assert values(p.reference) == before
    assert p.max_velocity == 1.0
    c = Controller(PidConfig(kp=2.0), profiler=p, output_limits=(-0.25, 0.25))
    c.reset(3.0, 1.0, reference_velocity=0.5)
    before = values(c.reference)
    with pytest.raises(ValueError):
        c.configure_profile(max_velocity=0.4, max_acceleration=1.0)
    with pytest.raises(ValueError):
        c.reset(3.0, 1.0, reference_velocity=2.0)
    with pytest.raises(ValueError):
        c.update(1.0, 0.0)
    assert values(c.reference) == before
    assert c.profile_limits == (1.0, 1.0)
    c.configure_profile(max_velocity=2.0, max_acceleration=1.5)
    assert values(c.reference) == before
    assert c.profile_limits == (2.0, 1.5)
    assert abs(c.update(0.0, 0.02)) <= 0.25
