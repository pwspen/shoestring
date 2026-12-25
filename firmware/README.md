# Bench firmware

The [Rust controller](rust/README.md) targets the paired XDrive Mini.
It must boot with the bridge disabled. Keep dashboard builds in private temporary directories. A build must never open a USB connection, enable a
driver or start an upload.

[physics.rs](rust/src/physics.rs) is the only copy of the load and drag
equations. The [Python module](python/README.md) compiles the same file.

The [KB2040 force bench](kb2040/README.md) is independent of XDrive.
Only explicit USB commands may request motion.
