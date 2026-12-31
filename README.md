<h1 align="center">pidstack-py</h1>

<p align="center">
  Python bindings for the <a href="https://github.com/teruyamato0731/pidstack-rs">pidstack</a> PID control library.
</p>

<p align="center">
  <a href="https://github.com/teruyamato0731/pidstack-py/actions/workflows/ci.yml"><img src="https://github.com/teruyamato0731/pidstack-py/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI"></a>
  <a href="https://pypi.org/project/pidstack/"><img src="https://img.shields.io/pypi/v/pidstack" alt="PyPI"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-67ac09.svg" alt="MIT"></a>
</p>

## Installation

```sh
pip install pidstack
```

Or, in a project managed with uv:

```sh
uv add pidstack
```

[PyPI](https://pypi.org/project/pidstack/) provides CPython 3.10+ wheels
for Linux and macOS (x86_64 and ARM64) and Windows (x86_64).
Installing a supported wheel does not require Rust.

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
Both delegate the control computation to pidstack-rs 0.2.0 using f64.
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

pidstack supports direct PID feedback, setpoint weights,
derivative filtering, amplitude limits, partial-integration anti-windup,
trapezoidal/triangular motion profiling, output slew limiting, and
user-defined feedforward. See [first-order plant example](examples/first_order.py).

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

### Output slew limiting

```python
from pidstack import Controller, PidConfig, RateLimiterConfig

controller = Controller(
    PidConfig(kp=2.0),
    output_limits=(-2.0, 2.0),
    output_slew=RateLimiterConfig(rise_rate=1.0, fall_rate=2.0),
)
controller.reset(target=0.0, measurement=0.0, previous_output=0.0)
controller.target = 5.0
assert controller.update(measurement=0.0, dt=0.1) == 0.1
```

Rates are nonnegative finite magnitudes in output units per second; zero
prevents motion in that direction. Use `RateLimiterConfig.symmetric(rate)`
for equal rates. The Controller applies slew to the total output together with
amplitude bounds and anti-windup in the Rust core. If the previous output is
outside newly configured amplitude bounds and the reachable interval does
not intersect them, amplitude takes priority. The actual adopted output
seeds the next interval. Use `configure_output_slew(config)` to retune the
enabled component without resetting its history; `output_slew_config` returns
its immutable configuration, or `None` if disabled.

For independent use, `RateLimiter(config)` exposes `reset(value)`,
`reachable(dt)`, `update(target, dt)`, `value`, and `configure(config)`.
See the [output slew example](examples/output_slew.py).

### Feedforward

Direct control accepts a callable `feedforward(target, dt)`:

```python
from pidstack import Controller, PidConfig

controller = Controller(PidConfig(kp=2.0), feedforward=lambda target, dt: target)
controller.target = 1.0
command = controller.update(measurement=0.5, dt=0.01)
```

With a motion profiler, the first argument is the immutable
`ProfileReference` from that update (position, velocity, acceleration).
For example, the nominal inverse of a first-order unit-gain plant:

```python
from pidstack import Controller, PidConfig, ProfileReference, TrapezoidalProfiler

def ff(reference: ProfileReference, dt: float) -> float:
    return reference.position + 0.4 * reference.velocity

controller = Controller(
    PidConfig(kp=2.0, ki=1.0),
    profiler=TrapezoidalProfiler(max_velocity=1.0, max_acceleration=2.0),
    feedforward=ff,
    output_limits=(-3.0, 3.0),
)
```

The actual Rust Controller invokes the callback once per update that reaches
feedforward evaluation, including an attempt that raises. Its finite numeric return value is added to feedback
before the total-output amplitude and slew limits. It is not called by
`reset` or by reading properties. Omitting it keeps the native disabled
feedforward path. Callback exceptions propagate unchanged; on a failed
update the Rust PID, profiler and slew state remain unchanged, but side
effects inside Python code cannot be undone. The callable may hold its own
state, but must not access or update the same Controller during the callback.
See [the feedforward tracking example](examples/feedforward.py).

### Inspecting the actual control terms

Use `update_with_terms` **instead of** `update` to advance the controller
once and return an immutable `ControlTerms` snapshot of the actual Rust
calculation. `Pid.update_with_terms(target, measurement, dt, output_limits=...)`
also supports this API with the same arguments as its scalar counterpart.

```python
from pidstack import AntiWindup, Controller, PidConfig

controller = Controller(
    PidConfig(kp=2.0, ki=1.0, gamma=0.0),
    anti_windup=AntiWindup.PARTIAL_INTEGRATION,
    output_limits=(-1.0, 1.0),
)
controller.target = 2.0
terms = controller.update_with_terms(measurement=0.0, dt=0.01)
command = terms.output  # Actual command to apply to the plant.
print(terms.proportional, terms.integral, terms.unclamped_output)
```

- `proportional`, `integral`, `derivative`: actual weighted P/I/D
  contributions. The integral is the adopted value **after** anti-windup.
- `feedforward`: raw feedforward contribution, or `None` when disabled
  (a callback returning zero produces `0.0`).
- `unclamped_output`: the total command after anti-windup and before the
  final clamp, not a hypothetical command with unrestricted integration.
- `output`: the actual adopted command, also returned by scalar `update`.
- `effective_bounds`: the bounds used for anti-windup and clipping,
  including slew and amplitude priority; `None` represents an unbounded endpoint.

The snapshot does not advance on property reads. Do not call both update
methods for the same cycle. Invalid input is rejected as before; unlike the
scalar API, the diagnostic API also raises `OverflowError` for nonfinite
returned contributions or unclamped output, even when the clipped command
would have been finite. Native state is not committed on failure. This does not
validate every intermediate arithmetic result; the numerical preconditions
still apply. Feedforward is called once and its side effects cannot be undone.

[Control terms experiment](examples/control_terms.py) compares integral
windup with and without partial integration for a step-and-return reference
with saturation. Run with `--csv` to export both experiments:

```sh
uv run --locked python examples/control_terms.py --csv > control_terms.csv
```

For example, in a notebook with pandas and matplotlib installed separately:

```python
import pandas as pd

df = pd.read_csv("control_terms.csv")
ax = df.pivot(index="time", columns="anti_windup", values="integral").plot()
ax.set(xlabel="Time [s]", ylabel="Integral contribution")
```

Neither plotting package is a pidstack dependency.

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
`uv sync --locked --group dev`. See [distribution verification](docs/distribution.md) for wheel and source-archive checks.

## License

[MIT](LICENSE).
