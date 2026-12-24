# dashboard

The robot site and dashboard API. Register each tool in `page.py`'s `TOOLS`
so its URL and homepage link stay together. The service hosts the site
and rerun's web viewer. It relays dashboard controls to the run's API,
which the supervisor serves.

- May import from `control/` and `depth/`, never the other way round.
- Read XDrive limits through `robot.firmware_limits`. Never restate a firmware
  number in Python or JS. `robot.limits_audit` and its test enforce this.
- The JS file is served straight from this folder and re-read on each request, so
  it has no build step.

See [dashboard.md](dashboard.md), [motor control and run history](motor.md)
the [KB2040 force bench](force.md) and the [rerun viewer](../viewer.md).
