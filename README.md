<h1 align="center">pidstack-py</h1>

<p align="center">
  Python bindings for the <a href="https://github.com/teruyamato0731/pidstack-rs">pidstack</a> PID control library.
</p>

<p align="center">
  <a href="https://github.com/teruyamato0731/pidstack-py/actions/workflows/ci.yml"><img src="https://github.com/teruyamato0731/pidstack-py/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI"></a>
  <a href="https://pypi.org/project/pidstack/"><img src="https://img.shields.io/pypi/v/pidstack" alt="PyPI"></a>
  <a href="https://github.com/teruyamato0731/pidstack-py/blob/main/LICENSE"><img src="https://img.shields.io/badge/license-MIT-67ac09.svg" alt="MIT"></a>
</p>

<p align="center">
  <a href="https://github.com/teruyamato0731/pidstack-py/tree/main/docs">Documentation</a> |
  <a href="https://github.com/teruyamato0731/pidstack-py/tree/main/examples">Examples</a> |
  <a href="https://github.com/teruyamato0731/pidstack-py/releases">Releases</a>
</p>

## Features

- Native Rust PID control with Python-friendly configuration and typed APIs.
- Two-degree-of-freedom PID, derivative filtering and anti-windup.
- Trapezoidal/triangular motion profiles, amplitude and output slew limits.
- Optional Python feedforward callbacks.
- Actual P/I/D/FF contributions and effective output bounds for analysis.
- No additional Python runtime dependencies.

## Requirements

Regular CPython 3.10 or newer. Wheels are available for Linux and macOS
(x86_64 and ARM64) and Windows (x86_64). Rust is not required when installing
a supported wheel.

## Installation

```sh
pip install pidstack
```

Or use `uv add pidstack`. See [Installation](https://github.com/teruyamato0731/pidstack-py/blob/main/docs/installation.md)
for platform and source-build details.

## Quick Start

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

`Controller` holds the target; `Pid` accepts the target on each update.
The caller supplies the measurement and sampling period in seconds.

## Documentation

- [Usage](https://github.com/teruyamato0731/pidstack-py/blob/main/docs/usage.md): feedback, optional components and control-term analysis.
- [API reference](https://github.com/teruyamato0731/pidstack-py/blob/main/docs/api.md): Python classes, signatures and parameters.
- [Numerical contract](https://github.com/teruyamato0731/pidstack-py/blob/main/docs/numerical-contract.md): validation, limits and update behavior.
- [Examples](https://github.com/teruyamato0731/pidstack-py/blob/main/examples/README.md): runnable experiments.
- [All documentation](https://github.com/teruyamato0731/pidstack-py/tree/main/docs): installation and development guides.

The documentation describes the main branch; see the corresponding
[release tag](https://github.com/teruyamato0731/pidstack-py/releases) when using an older version.

## License

This project is licensed under the [MIT License](https://github.com/teruyamato0731/pidstack-py/blob/main/LICENSE).
