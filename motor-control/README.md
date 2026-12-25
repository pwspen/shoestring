# Motor control

[motor.toml](motor.toml) holds starting values and analysis settings for
bench motion. Settings and modes are declared in
[motor_fields.py](../src/robot/dashboard/motor_fields.py), one name each. [session.toml](session.toml) holds session
supervision, telemetry, history and display tuning. The
firmware's hardware protections are in
[firmware/rust/limits.toml](../firmware/rust/limits.toml), which the
server reads too. Changing one needs an edit there, a rebuild and a flash.
Keep machine settings in `config.json`, `hardware.json`, `swing-*.json` and `learning.toml`, run
history in `runs.sqlite3` and their sidecars out of Git. Only the dashboard
writes these local files. Neither settings nor history may open a USB
session or authorize motion. See [motor operation](../src/robot/dashboard/motor.md).
