# Installation

The distribution and import name are both `pidstack`.

## From PyPI

```sh
pip install pidstack
```

With uv:

```sh
uv add pidstack
```

Supported binary wheels use the regular CPython stable ABI (abi3), starting
with CPython 3.10. Free-threaded CPython and PyPy are not included in the
tested distribution. The platform matrix is:

| Platform | Architectures |
| --- | --- |
| Linux (glibc 2.28+) | x86_64, aarch64 |
| macOS 12+ | x86_64, arm64 |
| Windows | x86_64 |

Installing a supported wheel requires neither Rust nor a C/C++ toolchain.
There are no additional Python runtime dependencies.

## From source

When a matching wheel is unavailable, installation may fall back to the
source distribution. Building it requires Rust 1.95 and the platform's normal
Python extension build toolchain (including a native linker).

To build or test a particular repository revision, see [Development](development.md).
For the exact distribution matrix and archive verification, see
[Distribution verification](distribution.md).
