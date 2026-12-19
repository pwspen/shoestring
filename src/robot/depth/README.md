# depth

Depth cameras: the serial protocol and reader of each, with no web or rerun
code. `a010.py` is the Sipeed MaixSense A010, see [a010.md](a010.md). The
dashboard shows its feed, see [../dashboard/dashboard.md](../dashboard/dashboard.md).

- One module per camera, with a pure parser the tests can drive from bytes.
- Talk to the hardware through an injectable `open` so tests never need a port.
- Datasheets go in `hardware/datasheets/`, not here.
