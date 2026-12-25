# Physics for Python

Compiles [physics.rs](../rust/src/physics.rs), the only copy of the motor
drag and load equations, into the `robot_physics` module. `uv` builds it on
install and again whenever that file changes, which takes about 10 s and
needs the Rust toolchain from `mise.toml`.

- Add no equation here. This crate only converts values and loops over arrays.
- Python calls these functions instead of repeating them. The PC uses f64
  and the firmware f32. Native tests compare the two.
- Keep `physics.rs` free of state and allocation, so that a batch can run one
  call per lane. A CUDA copy, if one comes, needs a test against this one.
