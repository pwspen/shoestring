# Split-arm README video

Run `mise run showcase` from the repository root. The result is
`build/showcase.mp4`, a silent 12-second H.264 clip at 1920 × 1080 and 30 fps.
The task launches a private headless Rerun viewer on loopback and gets
FFmpeg from the pinned imageio-ffmpeg wheel. Rerun needs a graphics driver.
On headless Debian, `libvulkan1` and `mesa-vulkan-drivers` supply the Vulkan
loader and a software renderer. The export works without CUDA.
The first run also caches the [SO-101 leader](../robots/leader.md) meshes.
Leave `ROBOT_SPLIT` unset. No USB connection or display is needed.

The robot site serves the finished clip at `/showcase.mp4` and offers it
as a download at `/showcase.mp4?download`. The render replaces the previous
clip only after encoding succeeds and the file is under 9,500,000 bytes.

After reviewing the render, run `mise run showcase-media` and commit both
files in [media/](../../../media/README.md). The README shows the full
12-second loop as an animated WebP. Each frame is encoded in full to avoid
trails from the previous pose. Clicking it opens the original MP4.
Both links are relative to the repository, so no separate upload is needed.

## Changing the shot

Run `uv run main sim --showcase` to preview the joint motion in Rerun.
The simulator defaults to kinematic playback for this routine. The offline
renderer always uses kinematics, including the simulator's wrist limits and
hand linkage. The SO-101 mirrors the joints it can follow at true scale.
The video illustrates commanded motion. It doesn't establish physical
clearances, speed under load or hardware performance.

[The motion profile](motion.py) samples the shoulder, elbow and roll from
a periodic spline in degrees. The first three seconds bring the open hand
forward. The [dashboard hand routine](../robots/hand_demo.py) gets a complete
cycle from 3 to 8 seconds. The arm then rolls and sweeps back through profile.
Frame 360 would repeat frame 0, so the encoder stops at 359.

The [recording](scene.py) uses the same Rerun meshes and lines as the
simulator. A single transform moves both arms relative to a fixed eye.
The [capture](capture.py) seeks to each frame, takes a screenshot of the
3D view alone and crops it to the moving lens. Check the full wrist arc
and the leader handle after changes.
