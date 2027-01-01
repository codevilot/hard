# Development

Use stable Rust with rustfmt and Clippy. Install a C11 compiler named cc on Linux and macOS or gcc on Windows. Run from the repository root.

```sh
cargo fmt --all --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked
RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps
```

The contract tests compile a temporary shared library. They compare both sample providers and exercise malformed input, missing symbols, incompatible versions, partial writes and denied loads. No physical device is required.

For a format change, include a minimal example, an invalid case, a compatibility note and an update to the [specification](docs/spec.md). Keep fixtures synthetic and reproducible. Do not commit binaries, machine-specific paths, credentials or private device configurations.
