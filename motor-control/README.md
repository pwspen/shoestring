# Motor control

[motor.toml](motor.toml) is the shared configuration for bench motion,
operator limits, supervision, telemetry, analysis and display. The server
checks commands against the Rust controller's independent limits.
Keep machine settings in `config.json` and `learning.toml`, run
history in `runs.sqlite3` and their sidecars out of Git. Only the dashboard
writes these local files. Neither settings nor history may open a USB
session or authorize motion. See [motor operation](../src/robot/dashboard/motor.md).
