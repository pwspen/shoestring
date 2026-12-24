# Motor control

[motor.toml](motor.toml) is the shared configuration for bench motion,
operator limits, supervision, telemetry, analysis and display. The
firmware's own ceilings are in
[firmware/rust/limits.toml](../firmware/rust/limits.toml), which the
server reads too. Raising one needs an edit there, a rebuild and a flash.
Keep machine settings in `config.json` and `learning.toml`, run
history in `runs.sqlite3` and their sidecars out of Git. Only the dashboard
writes these local files. Neither settings nor history may open a USB
session or authorize motion. See [motor operation](../src/robot/dashboard/motor.md).
