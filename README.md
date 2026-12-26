<h1 align="center">pidstack-py</h1>

<p align="center">
  Python bindings for the <a href="https://github.com/teruyamato0731/pidstack-rs">pidstack</a> PID control library.
</p>

<p align="center">
  <a href="https://github.com/teruyamato0731/pidstack-py/actions/workflows/ci.yml"><img src="https://github.com/teruyamato0731/pidstack-py/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-67ac09.svg" alt="MIT"></a>
</p>

## Usage

```python
from pidstack import AntiWindup, Controller, PidConfig

controller = Controller(
    PidConfig(kp=2.0, ki=1.0, gamma=0.0),
    output_limits=(-1.0, 1.0),
    anti_windup=AntiWindup.PARTIAL_INTEGRATION,
)
controller.reset(target=0.0, measurement=0.0)
controller.target = 1.0
command = controller.update(measurement=0.5, dt=0.01)
```

`Pid` accepts the reference every update; `Controller` holds a target.
Both delegate the control computation to pidstack-rs 0.1.0 using f64.
Choose the anti-windup mode with `AntiWindup.NONE` (default) or
`AntiWindup.PARTIAL_INTEGRATION`; strings and integers are not accepted.
The mode is a native immutable enum value; compare values using `==`.
Config objects are immutable. `configure` retunes gains without clearing
history except where required by the Rust core; `reset` initializes history.
A limit of `None` means unbounded on that side. Time is in seconds.
Finite samples, positive finite periods and representable intermediate
arithmetic are required; invalid values are rejected before stepping.
A nonfinite returned command raises `OverflowError`, but a finite saturated
command is not proof that every intermediate is representable.

This development version supports direct PID feedback, setpoint weights,
derivative filtering, amplitude limits, partial-integration anti-windup,
and trapezoidal/triangular motion profiling. Output slew and feedforward
will be added separately. See [first-order plant example](examples/first_order.py).

### Motion profiling

```python
from pidstack import Controller, PidConfig, TrapezoidalProfiler

controller = Controller(
    PidConfig(kp=2.0, ki=1.0),
    profiler=TrapezoidalProfiler(max_velocity=1.0, max_acceleration=2.0),
)
controller.reset(target=0.0, measurement=0.0)
controller.target = 3.0
command = controller.update(measurement=0.0, dt=0.01)
reference = controller.reference  # position, velocity, acceleration
```

The Controller copies only the supplied profiler's configuration and owns
the profile state. Reset seeds its position from the measurement and its
velocity from optional `reference_velocity` (default zero). Each update
advances it once; reading `reference` does not advance it. Direct mode's
reference is the scalar held target. Retune an active profile with
`configure_profile(max_velocity=..., max_acceleration=...)`.

For standalone profiling, call `TrapezoidalProfiler.reset(position, velocity)`
and `update(goal, dt)` to receive an immutable `ProfileReference`.
Limits must be finite and positive; reset speed must be within the limit.
Invalid calls leave state unchanged. Finite returned samples are checked;
representable intermediate arithmetic remains a caller precondition.
See the [profile tracking example](examples/profile.py).

## Development

Python 3.10+, Rust 1.95, and [uv](https://docs.astral.sh/uv/) are required.
With mise:

```sh
mise trust
mise install
mise run setup
mise run test
uv run --locked python examples/first_order.py
```

Without mise, use rustup with the pinned `rust-toolchain.toml` and
`uv sync --locked --group dev`. The package is not yet published on PyPI.

## License

[MIT](LICENSE).
