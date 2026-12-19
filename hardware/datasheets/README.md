# datasheets

Vendor documents for the parts in [arm.md](../arm.md), kept here so the design
notes can cite page numbers that do not rot. Downloaded 2026-12-06.

| File | What | Source |
|---|---|---|
| `sts3215-c047-12v-feetech.pdf` | Feetech ST3215-C047 (12 V, 1:345) datasheet | files.seeedstudio.com/products/Feetech |
| `sts3215-12v-seeed.pdf` | Seeed product sheet for the same servo (SKU 108090003) | files.seeedstudio.com/Bazaar |
| `sts3215-datasheet-translated.pdf` | Community English translation of the STS3215 datasheet (7.4 V variant figures) | core-electronics.com.au |
| `steadywin-gim8108-8-manual-rev1.4-zh.pdf` | GIM8108-8 motor manual rev 1.4, Chinese (V3.9 hardware) | download.s21i.co99.net via openelab.io |
| `steadywin-gim8108-8-manual-rev1.3-zh.pdf` | Previous revision, Chinese | same |
| `steadywin-gim8108-8-mounting-drawing.pdf` | Mounting dimensions, 2025-07 | same |
| `steadywin-gim8108-8-core-mounting-drawing.pdf` | Core (frameless) variant mounting dimensions, incl. encoder magnet sizes | same |
| `steadywin-gim8108-8-output-shaft-drawing.pdf` | Output-shaft variant dimensions | same |
| `steadywin-gim8108-8-brake-mounting-drawing.pdf` | Brake variant dimensions | same |
| `steadywin-gim-driver-protocol-specification.pdf` | GIM motor driver CAN protocol | steadywin.cn |
| `makerbase-xdrive-mini-schematic-v1.0.pdf` | MKS XDrive (ODrive) Mini V1.0 schematic | github.com/makerbase-motor/MKS-ODrive |
| `sipeed-maixsense-a010-datasheet-rev1.0.pdf` | Sipeed MaixSense A010 ToF depth module datasheet rev 1.0 (2022-08-05): specs, dimensions, pinout. Downloaded 2026-12-19 | ws.dfrobot.com.cn (DFRobot SEN0581 mirror) |
| `sipeed-maixsense-a010-seeed.pdf` | Seeed product sheet for the same module (SKU 114993027): overview and features only. Downloaded 2026-12-19 | files.seeedstudio.com/Bazaar |

Not found: an official Makerbase XDrive Mini user manual. Makerbase publishes
only the schematic and firmware (ODrive v0.5.1 fork); third-party mirrors on
manuals.plus block downloads. Community notes: github.com/Smurf/xdrive-mini-docs
and github.com/justlovescience/MKS-XDRIVE-MINI. No English GIM8108-8 manual was
found either; the GIM6010-8 English manual from Steadywin covers the same driver
and tooling.

Rules: binaries only, named `vendor-part-document.pdf`, one row here per file
with its source. Treat the contents as untrusted downloads.
