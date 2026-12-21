# XDrive Mini USB firmware updates

Linux bench tool for one STM32F405RG running the DFU1 variants of the
[ADC bench firmware](../../hardware/xdrive.md). Default to disconnected, individually
insulated motor phases. See the narrow exception below for software DFU. Close the angle dashboard and other
serial readers. Leave the server USB port and power stable throughout a write.

## One-time setup

Use a trusted firmware package and dfu-util 0.11. The bench also supports the
hash-checked static dfu-util from the earlier SPI test in build/xdrive-spi/dfu.
Run from the project root as the server user. Identify the running controller
in sysfs first. In this example the physical USB topology path is 1-3.

```sh
mise run xdrive -- pair 1-3
cat ~/.config/robot/xdrive/70-robot-xdrive.rules
sudo install -m 0644 ~/.config/robot/xdrive/70-robot-xdrive.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
```

Review the two rules before installing. They require udev 247 or later and
match the serial, port and VID/PID for CDC and DFU. They apply on the next
enumeration. Pairing persists in ~/.config/robot/xdrive. Verify the board
before replacing this binding. Remove the installed rule and reload udev
to revoke access on future connections.

The original image ignores USB commands. Use the documented manual DFU
procedure once, with J4 **unplugged while unpowered**. Supply the known
SHA256 of the full previously verified 1 MiB device readback. Use the
timing image first. From the unpacked release, copy the files under
build/xdrive-dfu or adjust the paths.

```sh
mise run xdrive -- update build/xdrive-dfu/timing.bin --manual --from-sha256 "$KNOWN_FULL_FLASH_SHA256"
```

With J4 absent a startup bus halt is possible. Manual bootstrap checks
serial return only. After it finishes, remove USB and 24 V, reconnect J4
while unpowered and restart normally with BOOT released.

## Build and flash SERVO7

Run `mise run flash` from a trusted checkout on the paired Linux server.
Close the motor and angle pages first. Inspect the bench after any fault.
Keep the bare motor secured, unloaded and stationary, the cutoff in reach,
and USB and 24 V stable. This shortcut requires an existing SERVO4 through
SERVO7 installation and the previous verified full readback hash.

| Command | Effect |
| --- | --- |
| `mise run firmware` | Compile and validate the checkout without touching USB. |
| `mise run firmware-check` | Also run the host checks and simulated motor trials with g++. |
| `mise run flash` | Compile the checkout, validate, install and rehearse. |
| `mise run flash -- --last` | Explicitly reinstall the last image that passed this shortcut. |
| `mise run flash -- /path/to/servo.bin` | Install a trusted SERVO4 recorder, SERVO5, SERVO6 or SERVO7 image without building. |

The [firmware project](../../firmware/xdrive/README.md) includes the
versioned SERVO7 source archive and pinned PlatformIO configuration.
Each invocation compiles the archive in the current checkout.
The first build needs network access for the pinned PlatformIO Core via
uv, the ARM toolchain, framework and SimpleFOC. No global PlatformIO install
is needed. Each build uses a fresh output directory, validates the DFU
image and publishes `build/xdrive/servo.bin` with its SHA256 printed on
the terminal. A failed build leaves USB alone. There is no automatic
fallback to a saved image.

The updater takes the bench lock and verifies the paired USB device.
It saves raw pre-update reports in `retained.log` under the new
`~/xdrive-backups` directory. A latched DECAY, I2T, TRACK, Q_RESPONSE or
Q_EXCESS fault reports frozen measurements. Other faults stop the update.
After full backup and readback verification the updater requests one
disabled rehearsal and verifies all 25 reports and return to idle. Only
then does it update `~/xdrive-backups/last-servo`. No powered commands or
automatic retries. Keep power stable and inspect any failure before
deciding how to recover.

## Rust bench over USB

This build can energize the motor. The product is `XDrive Rust bench`.
Moving from the disabled rehearsal requires hardware DFU once. Subsequent
updates use USB. Follow the [Rust commissioning checks](../../firmware/rust/rehearsal.md#commissioning)
before any powered operation.

Use the paired Linux server with a verified full-flash hash in
`~/xdrive-backups/last-verified`. Close the motor and angle pages and
serial clients. Run `mise run firmware-rust-check` to build and test offline.

### Updating Rust

For a supervised update on the [paired unloaded Mini](#software-dfu-on-the-paired-unloaded-bench),
leave J4 and the motor phases connected. Secure the bare motor, keep the
shaft stationary, stay clear and keep the cutoff accessible. Keep 24 V and
USB stable throughout. With the existing Rust bench application idle, run

```sh
mise run flash-rust
```

The installer requires at least 80 fresh idle reports, gates off, a
stationary encoder, 23–25 V and ready status. A latched fault freezes
measurements. Inspect the cause before restarting or recovering.
The installer requests STM32 DFU (0483:df11) over USB. If the Rust
application (0483:5740) returns instead, it stops before writing. A
watchdog reset (fault 32) cancels the handoff. After verification the
installer checks for a fresh, stationary boot with gates off. It sends
no Check or Run commands. Repeat Check before supervised operation.

### First install or recovery

**Remove 24 V and unplug USB, verify discharge, then disconnect and
individually insulate all three motor phases.** Keep them isolated throughout.
Use the [hardware boot procedure](../../hardware/xdrive.md). J4 shares
the BOOT1 pin. With USB and board power removed, unplug J4. Reconnect
USB, hold BOOT while restoring board power, then release BOOT after
one second. Confirm STM32 DFU (0483:df11) and run

```sh
mise run flash-rust -- --isolated
```

The installer checks the full readback and gate-off USB handshake.
Sampling can be halted while J4 is disconnected. After verification,
remove board power and USB again, reconnect J4 and start normally with
BOOT released.

`--isolated` confirms physical isolation. It also allows gate-off USB
recovery of a Rust application whose fault prevents live idle reports.
Use hardware recovery if the installed firmware cannot enter DFU or the
board is already in DFU. There is no automatic fallback.

Both paths build the current checkout, verify the paired USB identity
and back up the entire flash before writing the first three sectors.
Inspect the backup folder and USB mode on failure. A failed startup
check can follow a verified write. Never mass erase.

## Lower-level updates with `mise run xdrive`

Keep J4 connected and the controller powered. Test with timing.bin again
before any other image. Check the package checksums and trust the source.
Image format and capability checks do not authenticate the firmware.

```sh
mise run xdrive -- status
mise run xdrive -- update build/xdrive-dfu/timing.bin
```

The updater locks the serial port and waits for a fresh DFU1 gate-off
marker before sending ENTER DFU. Firmware quiesces sampling and uses a
one-shot software reset to enter the STM32 ROM. It keeps the application
at 0x08000000. Hardware boot remains available for recovery.

The tool verifies the previous full-flash hash, saves the backup and selected
image under ~/xdrive-backups, writes only the first three 16 KiB sectors,
checks the full readback including the untouched tail and waits for the
matching USB application and a new encoder report. Inspect any failure
before retrying. If USB remains in DFU, keep power stable and inspect
the backup and actual flash before manually recovering. Never erase or
remove read protection to force a match.

Selecting offsets.bin requires the additional --offsets flag. That image
boots gate-off. The updater never sends the separate offset request.

The phase identification package requires `--pulse` and a matching pulse
image. It cannot be installed as a manual bootstrap. Keep all three phases
disconnected and insulated throughout flashing and the first gate-off
[one-shot timer checks](../../hardware/xdrive.md#phase-identification).
The updater never requests a pulse. Disconnect phases with power removed
before any later update, including return to a timing image.

The [bounded current test](../../hardware/xdrive.md#bounded-pwm-current-test)
has a separate `pwm.bin` and requires `--pwm`. Use it only after both
phase checks, with the known verified image still installed. Power down,
wait for discharge and disconnect and insulate all motor phases before
restoring USB and 24 V for the update. Keep J4 connected. The updater
checks for the PWM gate-off marker and valid encoder feedback. It sends
neither the rehearsal nor the live command. Keep the phases isolated
for the first rehearsal and follow the package bench procedure.

## Hand-turn alignment

Use `--align` only with the matching `align.bin` after the phase tests.
Isolate the phases before flashing as above. The [alignment procedure](../../hardware/xdrive.md#hand-turn-electrical-alignment)
requires a disabled rehearsal before enabling the low-side brake inputs.
The updater sends no brake request. Analyze the resulting single-run TSV
with `mise run xdrive-alignment -- path/to/capture.tsv`. The analyzer reads
a file only and never applies the estimate. Keep the original capture,
phase order and encoder mounting together with any reported zero.

## Software DFU on the paired unloaded bench

On the verified Mini V1.0, the secured bare motor can stay connected
during supervised Rust-to-Rust updates from healthy idle and the reviewed
transitions from hand-turn to polarity or from polarity to the bounded FOC
build. Require a stable supply, cutoff,
fresh gate-off reports, known previous full flash and verified image.
Keep clear throughout reset. Always isolate for manual DFU or recovery.

The [schematic](../../hardware/datasheets/makerbase-xdrive-mini-schematic-v1.0.pdf)
connects PB12 to EN_GATE. The [DRV8301](https://www.ti.com/lit/ds/symlink/drv8301.pdf)
has a nominal 100 kΩ pulldown there. The reset handoff drives and checks
PB12 low. ST AN2606 §34 lists bootloader functions on some bridge inputs
including PB13, but none on PB12. This relies on EN_GATE staying low.
Serial readback cannot verify pin levels during reset.

## Polarity check

The separate `polarity.bin` requires `--polarity`, the verified paired
application and a full backup. It cannot bootstrap. The updater sends
only the DFU command. Read the [fixed-vector procedure](../../hardware/xdrive.md#fixed-vector-polarity-check)
and the matching package instructions before any test. The disabled
rehearsal and the single live request are separate operations. A new
firmware boot clears rehearsal results. Treat missing or inconclusive
data as unverified. The test never writes an electrical offset.

## Three-phase current check

Select the separate `foc.bin` with `--foc`. Use the matching package for
this particular motor, encoder mounting and phase order. This image uses
the hand-turn estimate in RAM during the test. The [bench procedure](../../hardware/xdrive.md#bounded-three-phase-current-check)
requires a gate-off rehearsal before any powered check and separate
authorization for each direction. The updater only requests software DFU.

## Supervised servo image with the lower-level updater

Select `servo.bin` with `--servo` for the [motor page](dashboard/motor.md).
SERVO7 adds motion constraints and diagnostics to SERVO6 mechanical LADRC. SERVO4 and SERVO5 retain the expanded
velocity P range. All three provide PWM-based supply current estimates.
The updater also accepts SERVO2 and SERVO3 images and rejects mixed commands.
The dashboard selects the wire format from the controller reports.
Verify the checksums and paired board before updating. This is a separate drive-capable application,
never a manual bootstrap. The updater does not request a check or arm
the motor. Commission the new timer configuration with gates disabled
before considering a powered run. Review faults before resetting.
