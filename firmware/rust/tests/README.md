# Native firmware tests

Exercise the same Rust controller that runs on the MCU. The Rust USB
fixture also runs through the dashboard reader. Keep numerical references
independent of the controller under test. Keep their units
and stimulus documented in the [validation notes](../rehearsal.md).
Change references only after checking the source of a numerical change.
