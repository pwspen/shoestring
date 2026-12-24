# Split-arm README video

Run `mise run showcase` from the repository root. The result is
`build/showcase.mp4`, a silent 17-second H.264 clip at 1920 × 1080 and 30 fps.
The task runs headless Rerun viewers on loopback and gets FFmpeg from
the pinned imageio-ffmpeg wheel. Rerun needs a graphics driver.
On headless Debian, `libvulkan1` and `mesa-vulkan-drivers` supply the Vulkan
loader and a software renderer. The export works without CUDA.
The first run also caches the [SO-101 leader](../robots/leader.md) meshes.
Leave `ROBOT_SPLIT` unset. No USB connection or display is needed.

The robot site serves the finished clip at `/showcase.mp4` and offers it
as a download at `/showcase.mp4?download`. The render replaces the previous
clip only after encoding succeeds and the file is under 9,500,000 bytes.

After reviewing the render, run `mise run showcase-media` and commit both
files in [media/](../../../media/README.md). The README shows the full
loop as an animated WebP. Each frame is encoded in full to avoid
trails from the previous pose. Clicking it opens the original MP4.
Both links are relative to the repository, so no separate upload is needed.

## Changing the shot

Run `uv run main sim --showcase` to preview the joint motion in Rerun.
The simulator defaults to kinematic playback for this routine. The offline
renderer always uses kinematics, including the simulator's wrist limits and
hand linkage. Both arms are at true scale with their bases 42 cm apart.
The simulated SO-101 mirrors the joints it can follow. In this routine its
inward pan stops at 25° to keep the handle clear of the split arm's base.
The video illustrates commanded motion. It doesn't establish physical
clearances, speed under load or hardware performance.

[The motion profile](motion.py) samples the shoulder, elbow and roll from
a periodic spline in degrees. The first three seconds bring the open hand
forward. The [dashboard hand routine](../robots/hand_demo.py) gets a complete
cycle from 3 to 8 seconds while the forearm rolls back and forth twice.
The shoulder then turns to show the rear springs. They shorten as the arm
rises from 11.5 to 13.2 seconds and stretch as it lowers by 14.9 seconds.
The turn back leads into the next reach. Frame 510 would repeat frame 0,
so the encoder stops at 509.

The [recording](scene.py) uses the same Rerun meshes and lines as the
simulator. A single transform moves both arms relative to a fixed eye.
The [capture](capture.py) starts a fresh viewer every three seconds of
footage to release screenshot buffers. It seeks by absolute frame number
and feeds the cropped 3D views into one continuous encode. Check the full
wrist arc and the gap between the leader handle and the springs after changes.
