# Motor control

Shared no_std control and model code for the bench and native tests.
Keep this crate free of hardware access, allocation and unsafe code.
Use SI units and gearbox output coordinates unless marked as rotor
or electrical. Keep independent measured limits outside the observer.
Read every threshold from `limits` (see [limits.md](../limits.md)).
Put every load or drag equation in `physics.rs`, which the PC compiles too.
