# Bench firmware

[XDrive](xdrive/README.md) targets the paired motor bench. Keep board
builds separate from the web service. A build must never open a USB
connection, enable a driver or start an upload.

The [Rust controller](rust/README.md) is an independent, disabled
rehearsal target. Keep its installation command separate from the SERVO7 shortcut.
