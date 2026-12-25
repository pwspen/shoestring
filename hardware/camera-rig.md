# Handheld camera rail

Holds the two UVC modules for live capture off the robot. Spacing and angle
adjust separately. It carries no robot load and does not replace the
[arm mounts](vision.md).

Run `mise run camera-rig`. `build/camera-rig/camera-rig.stl` is one full set on
an A1 mini bed in mm. The GLBs show it assembled at 0°, 60° and 90°.

## Print

PETG, 0.4 mm nozzle, 0.2 mm layers, four walls, 15% gyroid, no supports. The poses
put the rail marks on the bed, the grip on its side with its nut slots up and
the heads upright. Clear any strings from the nut pockets.

## Hardware

- Eight M3×16 or M3×20 socket screws and eight M3 nuts. Lengths can be mixed.
  Use locknuts on the two swivels if available. In the grip, locknuts need M3×20.
- Two M3 washers for the swivels, and a small cable tie per camera.
- Optional: a 1/4-20 nut in the slot at the foot of the grip fits a tripod.

## Assemble

1. For a later depth camera, press two nuts into the pockets under the middle
   of the rail now. The grip covers them. Its holes match the A010 ears, 17.25 mm.
2. Slide two nuts into the grip slots. Screw down through the rail.
3. Drop a nut into each head's disc. Fit washer and screw from below the rail.
4. Set the board in the tray, plug up, lens down. Pull the clamp down evenly
   until the board stops moving. **Snug only**, it presses on the PCB edges.
   Look for parts within 1.2 mm of the long edges first.
5. Tie the cable to the tray above the plug, with a little slack.

The image may come out upside down in this position. Rotate it in software.

## Set and read

Loosen a swivel from below. Marks are every 5 mm of axis position from the
middle of the rail, longer at 10 and longest at 50. The outermost mark is 70 and
the innermost 20. Read them at the **outer edge of the disc**. Disc notches are
every 15°, deeper at 0, 45 and 90. Read them against the middle of the slot.
Each head turns by half the angle between the cameras.

| Spacing | Angle between cameras | Lines of sight meet at |
|---:|---:|---:|
| 134 mm | 90° | 67 mm |
| 150 mm | 90° | 75 mm |
| 150 mm | 60° | 130 mm |
| 150 mm | 40° | 206 mm |

The marks are for getting back to a setting, not for measuring. Recalibrate
after every change, and after a knock.

## Limits

- Module sizes are the owner's measurements. The back of the board is assumed
  to carry nothing taller than 1.5 mm.
- Sharpness this close is unverified for the fixed lenses.
- A wide lens will see the far end of the rail and the other camera at the
  side of the frame at steep angles.
