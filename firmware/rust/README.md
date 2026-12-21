# XDrive control in Rust

Hardware-independent motor control and an Embassy bench application for the
XDrive Mini V1.0. Keep updates out of the dashboard. The
[USB installer](../../src/robot/xdrive.md#rust-bench-over-usb)
targets only the current Rust application and the STM32 ROM bootloader.

Use `mise run firmware-rust` for the release ELF and
`mise run firmware-rust-check` for cross-build, lint and native tests.
See [Operation and validation](rehearsal.md) for the instrumentation,
reference data and remaining hardware work.
