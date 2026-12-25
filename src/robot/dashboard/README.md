# dashboard

The robot site and dashboard API. Register each tool in `page.py`'s `TOOLS`
so its URL and homepage link stay together. The service hosts the site
and rerun's web viewer. It relays dashboard controls to the run's API,
which the supervisor serves.

- May import from `control/` and `depth/`, never the other way round.
- Read XDrive limits through `robot.firmware_limits` and command fields
  through `robot.protocol`. Never restate a firmware number in Python or JS.
  `robot.limits_audit` and its test enforce this.
- Take load and drag torques from `hardware.load` and `hardware.drag`, which
  wrap the [shared physics](../../../firmware/python/README.md). Never write
  one of its equations in Python or JS.
- Declare motor settings and modes once in `motor_fields.py`. One name per
  setting, used by the TOML files, the page, the wire and every error.
  `motor-form.js` builds the form from the schema.
- The JS file is served straight from this folder and re-read on each request, so
  it has no build step.

See [dashboard.md](dashboard.md), [motor control and run history](motor.md),
its [hardware configurations](hardware.md), [parameter fitting](fitting.md), the [disturbance split](disturbance.md), the [KB2040 force bench](force.md) and the [rerun viewer](../viewer.md).
