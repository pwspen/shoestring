# XDrive Mini V1.0 with an external MT6701

The Rust bench firmware targets the Mini's STM32F405RG and the
GIM8108-8 with a rotor-mounted encoder.

These builds are experimental. Sensor tests do not validate motor control.
Secure the motor with no tube, saddle, weights or other load attached. Disconnect power
before handling connectors. Provide an independent motor power cutoff.

## XDrive Mini mechanical reference

`mise run xdrive-cad` writes `build/xdrive-mini.json`. Run this native
SolidCraft batch in an empty design. All geometry is local to the script.
The measured part is in [catalog.toml](../src/robot/arm/catalog.toml)
under `xdrive_mini` in metres and kg. SolidCraft uses mm. The measured
65 g assembly mass includes the heatsink and hardware. Use that value
for mass budgets since package envelopes omit internal detail.

The encoder axis passes through XY zero. With the terminal row along
+Y, Z increases from the motor toward the PCB. Hide the heat spreader
and fastener components to inspect the underside.

| Measured feature | mm |
|---|---:|
| PCB, X × Y | 55 × 50 |
| Overall height including fasteners | 23 |
| Motor-facing plate surface Z | 0 |
| Plate thickness | 1.5 |
| Plate to PCB spacer | 3 |
| PCB underside Z | 4.5 |
| Centered encoder thickness | 1 |
| Encoder face Z | 3.5 |

Six holes form two columns with the middle pair on Y = 0. The photo
estimates are 49 × 44 mm between outer centers and Ø3.2 mm bores.
Confirm `pitchX`, `pitchY`, `bore` and the Ø8.5 mm `window` before making
an adapter. The [community drawing](https://github.com/Smurf/xdrive-mini-docs/blob/main/img/XDrive-mini-drawing.png)
shows 63 × 58 mm with a 56.6 mm column pitch. It cannot locate holes
on this sample. The separate estimates table also covers the 1.6 mm
PCB thickness, 2.9 mm screw projection, corner rounds, vents, thermal
pads and component packages. The terminal height follows the measured
stack height minus screw projection. Connector interiors and pin counts
are illustrative. Use the schematic for wiring.

With the plate bottom level with the brass post tops, the reported
2.2 mm magnet recess plus 3.5 mm sensor setback gives a nominal **5.7 mm
face gap**. This ignores interference and the sensor die depth. The
estimated window is smaller than the Ø17.98 mm rotating boss. Check
mechanical clearance and magnetic field before designing a direct mount.
This reference leaves the external sensor and firmware unchanged.

## Wiring and mechanical fit

Check the board revision and connector orientation against the
[MKS schematic](https://github.com/makerbase-motor/MKS-ODrive/tree/master/Hardware/MKS%20ODrive%20MINI).
Use an SSI-capable MT6701 breakout with 3.3 V supply and logic. Confirm its
interface strapping and pin labels. Use short wires away from the phase leads.

| J4 pin | XDrive | MT6701 |
|---|---|---|
| 1 | 3V3 | VDD |
| 2 | GPIO6 / PB2 | CSN |
| 3 | PC10 | CLK |
| 4 | PC11 | DO |
| 5 | PC12 | Leave disconnected |
| 6 | GND | GND |

J4 shares SPI3 with the onboard AS5047 (PA15 select) and DRV8301 (PC13 select).
The firmware deselects both before polling the MT6701.
Check that DO releases MISO with CSN high before
enabling the driver. If it stays driven, stop and isolate DO electrically or
change interfaces. A valid angle alone cannot establish this.

Centre the sensor on the input rotor magnet. Measured from the rear housing
plane, the Ø17.98 mm boss rises 1.50 mm and the magnet face is recessed
0.44 mm into it, at +1.06 mm. Check clearance to the entire rotating boss
through a full turn. Keep the driver and its heatsink separate from this sensor.

## Commissioning

Follow the [USB installer procedure](../src/robot/xdrive.md#rust-bench-over-usb)
for pairing, updates and recovery. PB2 also selects BOOT1. Remove USB and
24 V and verify discharge before changing any wiring. Disconnect and
individually insulate all three phases for initial checks and recovery.
Leave J4 pin 5 open because PC12 drives MOSI during driver configuration.

Use a fused supply and verify each SH_X is below 8.5 V relative to DC
negative before enabling the driver, per the [DRV8301 power-up erratum,
§8.1.1](https://www.ti.com/lit/ds/symlink/drv8301.pdf). Follow the
[commissioning checks](../firmware/rust/rehearsal.md#commissioning).
Changing phase order, motor, magnet or sensor mounting invalidates the
bench alignment.

## Printed sensor bracket

Run `mise run encoder-mount` for the MT6701 plate in `build/encoder`.
Use the combined STL on a 180 mm bed, flat faces down. It places two
alternatives side by side, with the shorter feet on the left. The separate
STLs and SolidCraft script use the same geometry. PETG, 0.2 mm layers,
six walls, six top and bottom layers and 45% gyroid need no supports.

With power disconnected, leave the four stationary brass posts installed.
The outer mounting square is 31 mm and the inner PCB square is 17 mm.
The design assumes the chip is centred on that square, the board fits
within 25 × 25 mm and the hardware accepts M2. All bores are Ø2.4 mm.
Check threads and available depth before fitting screws. Do not force them.

1. Start with the taller right-hand part (6.2 mm total). Put the **back**
   of the PCB against the four small pads, chip facing the magnet. Use four
   low-profile M2 screws from the chip side into nuts on the flat back.
   M2 × 8 is a starting point for a 1.6 mm PCB. Insulate exposed pads and
   secure the new CSN wire to the board. Route wires out a scallop, away
   from the rotor, without tension on pin 8.
2. Seat the four taller feet on the brass posts. Check that the feet seat
   evenly and the chip is concentric. If the threads are M2, M2 × 8 projects
   1.8 mm from this carrier or 2.6 mm from the shorter one before washers.
3. Check that the board, chip, screw heads and wires clear moving parts
   through a full hand rotation before power. Measure the actual gap.
   With the reported 2.2 mm from post tops to magnet, an assumed 1.6 mm
   PCB and 1.75 mm chip height, estimated face gaps are 2.05 mm on the
   taller part and 1.25 mm on the shorter part (5.4 mm total).
   If the encoder reports weak field after centring, power down and try
   the shorter part only if it still clears. Never stack the brackets.

## Rust bench control

Use the [motor dashboard](../src/robot/dashboard/motor.md) and the
[paired firmware procedure](../firmware/rust/rehearsal.md). Validate PWM
timing, tracking and decay before increasing settings. Every start
requires a gate-off check, a stationary shaft, offset calibration and
fresh hold signals. Reset never starts motion.

At 60 output rpm, 8:1 gearing gives 480 rotor rpm, 131.072 encoder counts
per millisecond and 13.11 counts per 100 µs current update. Reading
the encoder on alternate PWM carriers leaves time for the PI calculation
while retaining 20 kHz current protection. The jump check allows 12
counts on the first 50 µs interval and 24 counts per 100 µs thereafter. One invalid frame after acquisition
trips ENCODER. The raw and filtered speed trips
are both 100 rpm, 219 counts in 1 ms. That is close to the jump check, which
equals 110 rpm. All use the rotor encoder.
Relative position accumulates through the move in position mode. These limits
do not establish achievable speed or stability at 24 V.

The 7 A ceiling applies to the q current request and sampled current
protection. The two 0.5 mΩ shunts at 80× give about 40 mV/A. At 7 A
the expected change is 280 mV, about 347 ADC counts at 3.3 V. Verify
the actual scale, direction, tracking and decay at low current first.
Sampled limits cannot guarantee instantaneous peaks or physical speed.
The firmware does not measure winding temperature. Verify heating, supply
and cutoff independently before sustained operation on the bare fixture.
