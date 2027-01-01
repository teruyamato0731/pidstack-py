"""Keep interactive help available for the native public API."""

import inspect

import pidstack
import pytest


@pytest.mark.parametrize("name", pidstack.__all__)
def test_public_class_has_help(name):
    assert inspect.getdoc(getattr(pidstack, name))


@pytest.mark.parametrize(
    ("cls", "member", "expected"),
    [
        (pidstack.Pid, "update", "bounded command"),
        (pidstack.Controller, "update", "adopted output command"),
        (pidstack.Pid, "update_with_terms", "actual terms"),
        (pidstack.Controller, "update_with_terms", "Feedforward is evaluated once"),
        (pidstack.Controller, "configure", "keep the current bounds"),
        (pidstack.Controller, "reset", "reference_velocity"),
        (pidstack.TrapezoidalProfiler, "update", "ProfileReference"),
        (pidstack.RateLimiter, "reachable", "Does not modify"),
        (pidstack.RateLimiterConfig, "symmetric", "both directions"),
    ],
)
def test_public_method_explains_behavior(cls, member, expected):
    assert expected in inspect.getdoc(getattr(cls, member))
