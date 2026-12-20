# XDrive Mini SERVO6

This PlatformIO project is specific to the paired GIM8108-8 and XDrive
Mini V1.0 with the measured phase order and MT6701 alignment. The
application must boot with the bridge disabled. Keep MCU builds
independent of board pairing, backups and the running dashboard.

The [source distribution](servo6-source.zip) carries the SERVO6 release's
original controller sources, host checks and license notices. The robot
project supports Python tooling but does not enable a C++ toolchain for
individual files. Version the release as one build input. Keep compiled
images and PlatformIO caches out of Git.

Build with `mise run firmware`. Use the [server updater](../../src/robot/xdrive.md)
for installation. Never run PlatformIO upload or mass erase.
See the [USB protocol](protocol.md) and [motor operation](../../src/robot/dashboard/motor.md)
for the control contract and bench limits.
