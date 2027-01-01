# Development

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
`uv sync --locked --group dev`. See [distribution verification](distribution.md) for wheel and source-archive checks.

Use the [example index](../examples/README.md) for the runnable programs.
