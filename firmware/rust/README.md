# XDrive control in Rust

Hardware-independent motor control and an Embassy bench application for the
XDrive Mini V1.0. Keep updates out of the dashboard. The
[USB installer](../../src/robot/xdrive.md#rust-bench-over-usb)
targets only the current Rust application and the STM32 ROM bootloader.

Every limit the firmware enforces is in [limits.toml](limits.toml), which
build.rs compiles in and the dashboard reads. [limits.md](limits.md) lists
the few that stay in code. Never write a numeric threshold in Rust: add a
key to limits.toml, or mark the line `// fixed:` with the reason and run
`mise run limits-audit`. Tests reject anything else.

Use `mise run firmware-rust` for the release ELF and
`mise run firmware-rust-check` for cross-build, lint and native tests.
See [Operation and validation](rehearsal.md) for the instrumentation,
reference data and remaining hardware work.
