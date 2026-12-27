# Distribution verification

The Python distribution is named `pidstack`. It wraps the published Rust core
and requires ordinary CPython 3.10 or later. Binary wheels use the CPython
stable ABI (abi3); Python users installing a supported wheel do not need Rust.
Free-threaded CPython and PyPy are not included in this initial distribution.

The [Distribution check](https://github.com/teruyamato0731/pidstack-py/actions)
workflow builds and tests these targets:

| Platform | Architecture |
| --- | --- |
| Linux (manylinux_2_28) | x86_64, aarch64 |
| macOS 12+ | x86_64, arm64 |
| Windows | x86_64 |

It also installs from the source distribution and tests the Linux x86_64 wheel
with CPython 3.10, 3.12 and 3.15. All other platform wheels are tested on 3.12.
The workflow checks package metadata, type stub, py.typed marker and license,
checks all six artifact names and ABI/platform coverage, and records SHA256.

No workflow publishes to PyPI or creates a tag. Before publishing, confirm the
third-party notices match the locked dependencies and Rust toolchain, confirm
the name on PyPI, review the distribution metadata, and obtain release approval. Use only
the successful push workflow for the approved main commit (not a PR run).
Download its `pidstack-distribution` artifact, verify `source-commit` and
`SHA256SUMS`, and keep the verified archive files unchanged for the release.

```sh
gh run download <APPROVED_RUN_ID> -n pidstack-distribution -D dist
(cd dist && sha256sum -c SHA256SUMS)
```

## Third-party notices

The wheels and source distribution include the [MIT license](../LICENSE),
[notices for the exact locked Rust crates](../THIRD_PARTY_NOTICES.txt) and the
[Rust 1.95.0 standard library license report](../third-party/rust-1.95.0/COPYRIGHT-library.html).
The crate archive checksums, grouped upstream notices and Rust report provenance
are recorded in the notices. The distribution check validates the license files,
metadata and native extension contents of all wheels, and verifies the source
archive notices. Update the notices when the Rust dependency lock or toolchain
changes. No additional native libraries are intentionally bundled.

The source distribution requires Rust 1.95 and the normal Python extension build
toolchain. The binary package does not install Cargo or Python dependencies.
