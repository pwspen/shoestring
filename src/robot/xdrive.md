# XDrive Mini USB firmware updates

Linux installer for the paired [XDrive Mini](../../hardware/xdrive.md)
running the Rust bench firmware. Default to disconnected, individually
insulated motor phases. See the narrow exception below for software DFU.
Keep the USB port and power stable throughout a write.

## One-time setup

Install dfu-util 0.11 on PATH or place the approved hash-checked static
binary at `~/.config/robot/xdrive/dfu-util-static`. Run from the project
root as the server user. Identify the board in sysfs while running the
Rust application or in STM32 DFU after [physical isolation](#first-install-or-recovery).
In this example the physical USB topology path is 1-3.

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

## Optional full backup

Keep one trusted factory backup off the bench machine. If the board still
has its original firmware, capture it before the first write. Follow the
[isolation and hardware DFU procedure](#first-install-or-recovery) up to
the point where the paired board appears in DFU, then run

```sh
mise run xdrive -- backup
```

This reads the current 1 MiB into a new `~/xdrive-backups/backup-…/flash.bin`
with `SHA256SUMS` and leaves the board in DFU. The digest checks file
integrity only. A later backup cannot recover overwritten factory bytes.
Keep the phases isolated for any subsequent hardware DFU install.

## Rust bench over USB

This build can energize the motor. The product is `XDrive Rust bench`.
Follow the [Rust commissioning checks](../../firmware/rust/rehearsal.md#commissioning)
before any powered operation.

Use the paired Linux server. Close the motor page and
serial clients. Run `mise run firmware-rust-check` to build and test offline.

### Updating Rust

For a supervised update on the [paired unloaded Mini](#software-dfu-on-the-paired-unloaded-bench),
leave J4 and the motor phases connected. Secure the bare motor, keep the
shaft stationary, stay clear and keep the cutoff accessible. Keep 24 V and
USB stable throughout. With the existing Rust bench application idle, run

```sh
mise run flash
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
J4 shares the BOOT1 pin. With USB and board power removed, unplug J4. Reconnect
USB, hold BOOT while restoring board power, then release BOOT after
one second. Confirm STM32 DFU (0483:df11) and run

```sh
mise run flash -- --isolated
```

The installer checks the programmed sectors and gate-off USB handshake.
Sampling can be halted while J4 is disconnected. After verification,
remove board power and USB again, reconnect J4 and start normally with
BOOT released.

`--isolated` confirms physical isolation. It also allows gate-off USB
recovery of a Rust application whose fault prevents live idle reports.
Use hardware recovery if the installed firmware cannot enter DFU or the
board is already in DFU. There is no automatic fallback.

Both paths build the current checkout and verify the paired USB identity.
They overwrite the first three or four 16 KiB sectors without reading the
old firmware. Before reboot, the installer compares those sectors with the
payload and erased padding. A mismatch leaves the board in DFU. No check
covers changes outside those sectors or the identity of the previous
image. Existing backups and `last-verified` are left alone.

Only logs survive a routine flash in its new `~/xdrive-backups/` subfolder.
`verified.log` records the package digest and the verified span and digest.

The build runs in `~/.cache/robot/xdrive-flash-target`, a directory only
the installer uses, so routine flashes rebuild just what changed. Delete
it to force a cold build; the image is validated and its digest logged either way.
Inspect the log folder and USB mode on failure. A failed startup
check can follow a verified write. Never mass erase.

## Software DFU on the paired unloaded bench

On the verified Mini V1.0, the secured bare motor can stay connected
during supervised Rust-to-Rust updates from healthy idle. Require a stable supply, cutoff,
fresh gate-off reports and a verified new image.
The [dashboard](dashboard/motor.md#double-pendulum) can request this procedure
for a locally prepared controller. It cannot request isolated recovery or
supply arbitrary firmware. It also checks the installed design ID at boot.
Keep clear throughout reset. Always isolate for manual DFU or recovery.

The [schematic](../../hardware/datasheets/makerbase-xdrive-mini-schematic-v1.0.pdf)
connects PB12 to EN_GATE. The [DRV8301](https://www.ti.com/lit/ds/symlink/drv8301.pdf)
has a nominal 100 kΩ pulldown there. The reset handoff drives and checks
PB12 low. ST AN2606 §34 lists bootloader functions on some bridge inputs
including PB13, but none on PB12. This relies on EN_GATE staying low.
Serial readback cannot verify pin levels during reset.
