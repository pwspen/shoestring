# XDrive control in Rust

Hardware-independent motor control and an Embassy rehearsal for the
XDrive Mini V1.0. Keep updates out of the dashboard. The
[USB installer](../../src/robot/xdrive.md#rust-rehearsal-over-usb)
targets only the current Rust rehearsal and the STM32 ROM bootloader.

Use `mise run firmware-rust` for the release ELF and
`mise run firmware-rust-check` for cross-build, lint and native tests.
See [Rehearsal and validation](rehearsal.md) for the instrumentation,
reference data and remaining hardware work.
