# XDrive control in Rust

Hardware-independent motor control and an Embassy rehearsal for the
XDrive Mini V1.0. Keep SERVO7 as the motor-driving bench firmware.
Keep the rehearsal image out of the dashboard and legacy installers.
Use only the [dedicated USB workflow](../../src/robot/xdrive.md#rust-rehearsal-over-usb)
for transitions to and from the disabled rehearsal.

Use `mise run firmware-rust` for the release ELF and
`mise run firmware-rust-check` for cross-build, lint and native tests.
See [Rehearsal and validation](rehearsal.md) for the instrumentation,
reference data and remaining hardware work.
