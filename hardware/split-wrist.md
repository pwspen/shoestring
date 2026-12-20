# External wrist study · HOLD

Run `mise run split-wrist` from the root.
Under `build/split`, `wrist.csv` records the grid, first rejection and
capacity, `wrist-grid.plot.json` shows the initial screen and
`wrist.plot.json` compares the finalists through pitch. Run
`mise run split` for the installed clearance
report, load plot, inspection models and trial prints.

## Selection

The objective is the smallest joint torque disk over the tapered ±80°
pitch and ±30° deviation range with pose-dependent preload. The two
alternatives use the same motor and sensor limits and inlet friction.
The 37-pose screen is a subset of the 197-pose check, so its minimum is
an upper bound. Recheck in descending order per mechanism until no
remaining row can improve the best dense result. Empty dense fields mean
the row was skipped. Dimensions and stroke are mm, fleet is degrees and
disk is N m. The grid spans paired X/Z offsets for the upper axle and
equal rearward and downward offsets for the two lower axles.

The keep-outs include the Cardan joint, hubs, reader, anchor, mounts and
curved finger housings. Screen the full sliding wheel travel as a cylinder
and a freely steering wheel as a sphere enclosing its rim. Check the
flared liners, circular seat exit angle, travel and preload. Mesh the
cords against the joint and housings for finalists. The installed report
also checks the support structure and the other cables. The swivel is an
ideal wheel at fixed Y under its throat, with its plane through both
free spans. No swivel fork or pivot hardware has been sized.

## Installed trial

Across 10,368 trials the best sliding layout reached 0.554 N m and
the best ideal swivel reached 0.437 N m on the dense check. The previous
sleeve layout reached 0.351 N m. The sliding winner sees up to 21.3°
fleet at contact and leaves 3.13 mm of wheel travel at its tightest.
These are sample minima and maxima under nominal geometry.

The common plate sits 46 mm behind the pitch centre on six spacers.
The upper throat is 24 mm above centre. The other two are at Y ±50 mm
and Z −2 mm. Moving them sideways keeps the lines clear of the anchor
at full tilt. The three Bowden seats stay on the original cap.

The PETG wheels have a 90° V, 6 mm pitch radius and 7 mm width on
4 mm steel pins. Larger wheels compete for space with the moving hub.
When loaded, the groove slides to equalise axial tension components.
The cord lifts free at some poses. The inspection models park unloaded
wheels at their neutral positions. Newton treats wheel mass as fixed
on the forearm and uses the moving cord directions for the torque map.

Both options assume ideal rolling. Verify sliding friction, recapture
after lift-off, groove wear at high fleet, cheek attachment, liner and
pin retention, cantilever bending and loaded clearance on a bench.
Sampled nominal gaps are close to the 0.5 mm target. Keep all fabrication,
purchasing and powered motion on hold.
