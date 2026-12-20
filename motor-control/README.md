# Motor control

This server-local folder holds shared motor settings and run history. Keep
`config.json`, `runs.sqlite3` and its sidecars out of Git. Only the dashboard
writes them. Neither settings nor history may
open a USB session or authorize motion. See [motor operation](../src/robot/dashboard/motor.md).
