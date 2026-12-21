# Bench firmware

The [Rust controller](rust/README.md) targets the paired XDrive Mini.
It must boot with the bridge disabled. Keep board builds separate from
the web service. A build must never open a USB connection, enable a
driver or start an upload.
