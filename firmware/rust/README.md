# XDrive control in Rust

Hardware-independent motor control and an Embassy bench application for the
XDrive Mini V1.0. Flash only with a person at the unloaded bench, through
`mise run flash`. The dashboard never writes firmware. The
[USB installer](../../src/robot/xdrive.md#rust-bench-over-usb)
targets only the current Rust application and the STM32 ROM bootloader.

The firmware's hardware protections are in [limits.toml](limits.toml), which
build.rs compiles in and the dashboard reads. [limits.md](limits.md) lists
the few that stay in code. Everything else a run sends is the operator's to
set and only needs to be positive. Add a limit only if its absence could
damage hardware. Never write a numeric threshold in Rust: add a key to
limits.toml, or mark the line `// fixed:` with the reason and run
`mise run limits-audit`. Tests reject anything else.

USB command fields are defined once in [protocol.toml](protocol.toml):
their order, compiled into the parser as positions, and their wire scale,
which the dashboard uses to build packets. Index parsed fields with the
generated `protocol` constants, never by counting. The board reports one
CRC of both tables.

Use `mise run firmware-rust` for the release ELF and
`mise run firmware-rust-check` for cross-build, lint and native tests.
See [Operation and validation](rehearsal.md) for the instrumentation,
reference data and remaining hardware work.
