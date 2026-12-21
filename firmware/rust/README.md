# XDrive control in Rust

Hardware-independent motor control and an Embassy rehearsal for the
XDrive Mini V1.0. Keep SERVO7 as the paired bench firmware. Never pass
the rehearsal image to the dashboard, updater or recovery tools.

Use `mise run firmware-rust` for the release ELF and
`mise run firmware-rust-check` for cross-build, lint and native tests.
See [Rehearsal and validation](rehearsal.md) for the instrumentation,
reference data and remaining hardware work.
