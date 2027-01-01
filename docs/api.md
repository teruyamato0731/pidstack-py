# Python API reference

Import the public classes from `pidstack`. The package includes
[typed signatures](../python/pidstack/_native.pyi) and a `py.typed` marker.
Interactive help is also available, e.g. `help(pidstack.Controller)` or
`help(pidstack.Controller.update_with_terms)`.

A limit pair is `(lower, upper)`; `None` denotes an unbounded endpoint.
All time arguments are in seconds. See [Numerical contract](numerical-contract.md)
for validation and error behavior.

## Feedback

### PidConfig

`PidConfig(*, kp=0.0, ki=0.0, kd=0.0, beta=1.0, gamma=1.0, tau_d=0.0)`

Immutable configuration. All six fields are read-only.

| Field | Meaning |
| --- | --- |
| `kp`, `ki`, `kd` | Proportional, integral and derivative gains |
| `beta` | Proportional setpoint weight |
| `gamma` | Derivative setpoint weight |
| `tau_d` | Derivative filter time constant in seconds; zero disables it |

### AntiWindup

`AntiWindup.NONE` (default) or `AntiWindup.PARTIAL_INTEGRATION`.
These are native immutable enum values, not strings or integers; compare
with `==`.

### Pid

`Pid(config=None, *, anti_windup=AntiWindup.NONE)`

Reference supplied on every update.

| Member | Behavior |
| --- | --- |
| `config`, `anti_windup` | Read-only properties |
| `configure(config)` | Retune without advancing |
| `reset(target, measurement)` | Initialize feedback history |
| `update(target, measurement, dt, *, output_limits=(None, None))` | Return bounded feedback command |
| `update_with_terms(target, measurement, dt, *, output_limits=(None, None))` | Return actual [ControlTerms](#controlterms) |

### Controller

`Controller(config=None, *, output_limits=(None, None), anti_windup=AntiWindup.NONE, profiler=None, output_slew=None, feedforward=None)`

Held target with optional motion profiling, command slew and feedforward.
Pass a `TrapezoidalProfiler` for `profiler`, a `RateLimiterConfig` for
`output_slew`, and a callable for `feedforward`. The callback receives
`(target, dt)` in direct mode or `(ProfileReference, dt)` in profiled mode.

| Member | Behavior |
| --- | --- |
| `target` | Read/write held goal |
| `reference` | Read-only scalar target or latest profile sample |
| `config`, `output_limits`, `anti_windup` | Read-only configuration |
| `profile_limits` | Read-only velocity/acceleration pair or `None` |
| `output_slew_config` | Read-only rate configuration or `None` |
| `configure(config, *, output_limits=None)` | Retune PID; `None` keeps limits, `(None, None)` removes them |
| `configure_profile(*, max_velocity, max_acceleration)` | Retune enabled profiler |
| `configure_output_slew(config)` | Retune enabled slew limiter |
| `reset(target, measurement, previous_output=0.0, *, reference_velocity=0.0)` | Initialize history, goal and optional component state |
| `update(measurement, dt)` | Return adopted output |
| `update_with_terms(measurement, dt)` | Return actual [ControlTerms](#controlterms) |

A supplied profiler is copied by configuration; the Controller owns its own
profile state. Retuning an absent component raises `ValueError`.
See [Usage](usage.md) for examples of each optional component.

### ControlTerms

Immutable result of one diagnostic update (introduced in v0.2.0).
Do not call both update methods for one control cycle.

| Read-only property | Meaning |
| --- | --- |
| `proportional` | Weighted P contribution |
| `integral` | Adopted I contribution after anti-windup |
| `derivative` | Weighted, filtered D contribution |
| `feedforward` | Raw optional FF contribution; `None` if disabled |
| `unclamped_output` | Total after anti-windup, before clipping |
| `output` | Adopted command |
| `effective_bounds` | Amplitude/slew bounds used in this update |

## Motion profiling

### TrapezoidalProfiler

`TrapezoidalProfiler(*, max_velocity=1.0, max_acceleration=1.0)`

| Member | Behavior |
| --- | --- |
| `max_velocity`, `max_acceleration` | Read-only positive finite limits |
| `reference` | Read-only latest ProfileReference |
| `configure(*, max_velocity, max_acceleration)` | Retune limits |
| `reset(position, velocity=0.0)` | Seed profile state |
| `update(goal, dt)` | Advance and return ProfileReference |

### ProfileReference

Immutable position, velocity and acceleration sample; the fields
`position`, `velocity`, `acceleration` are read-only.

## Rate limiting

### RateLimiterConfig

`RateLimiterConfig(*, rise_rate, fall_rate)`

Immutable nonnegative finite rate magnitudes. Use
`RateLimiterConfig.symmetric(rate)` for equal positive/negative rates.
Read-only fields: `rise_rate`, `fall_rate`.

### RateLimiter

`RateLimiter(config)`

| Member | Behavior |
| --- | --- |
| `config`, `value` | Read-only configuration and last adopted output |
| `configure(config)` | Change rates without stepping |
| `reset(value)` | Seed the last output |
| `reachable(dt)` | Return reachable bounds without changing state |
| `update(target, dt)` | Move toward target and store the adopted output |
