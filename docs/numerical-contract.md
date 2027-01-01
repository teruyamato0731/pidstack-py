# Numerical contract

The Python bindings delegate all control calculations to the published
pidstack-rs 0.2.0 core using double precision (`f64`). The Rust core's
[numerical contract](https://github.com/teruyamato0731/pidstack-rs/blob/v0.2.0/docs/numerical-contract.md)
describes the algorithm, discretization, anti-windup, filtering and component
composition. This page documents the additional Python boundary contract.

## Inputs and state

- Gains and configuration are validated by the Rust core. The configuration
  objects are immutable; create a new one to retune.
- Samples and initial values must be finite, periods must be positive and finite,
  and intermediate arithmetic must be representable. Invalid values raise
  `ValueError`; inappropriate argument types are rejected by the Python API.
- `reset` initializes history without advancing time. `configure` changes
  configuration without a control step, preserving history except where the
  core contract requires reinitialization.
- `None` in a limit pair means unbounded on that side. Amplitude bounds and
  slew limits constrain the combined feedback and feedforward command; amplitude
  takes precedence if its interval and the reachable slew interval do not
  intersect. The adopted output seeds the next slew interval.
- Profiling requires positive finite velocity/acceleration limits and a
  finite reset speed within the configured limit. Rate magnitudes are
  nonnegative and finite.

## Returned values and failure

Scalar `update` advances the state once and returns the adopted finite command.
`update_with_terms` performs the same native update and returns actual control
contributions, including the integral after anti-windup and the total before
the final clamp. Reading a snapshot never advances state. The two methods
must not be called for the same control cycle.

A nonfinite returned command raises `OverflowError`. The diagnostic API also
rejects nonfinite returned terms or invalid effective bounds, even when the
clipped command would have been finite. Returned profile samples are checked
for finiteness. A finite saturated command is **not** proof that every
intermediate computation was representable; the numerical preconditions
still apply.

Failed updates do not commit speculative native PID, profile or slew state.
Python feedforward callback exceptions propagate unchanged; a nonfinite
callback result is rejected. The callback is invoked once per update that
reaches feedforward evaluation, including an attempt that fails. Python
callback side effects cannot be rolled back and the callback must not access
or update the same Controller while running.
