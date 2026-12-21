# Motor control

[limits.toml](limits.toml) defines dashboard modes and operator limits in
display units. The server checks these against the Rust controller's
independent command limits. Keep machine settings in `config.json`, run
history in `runs.sqlite3` and their sidecars out of Git. Only the dashboard
writes these local files. Neither settings nor history may open a USB
session or authorize motion. See [motor operation](../src/robot/dashboard/motor.md).
