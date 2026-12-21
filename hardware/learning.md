# Continual learning for the arm and tendon hand

The goal is a robot that improves its mechanical predictions during ordinary
work, remembers what it learned across sessions and can choose an informative
movement when observations leave several explanations open. Start with
physical models and explicit uncertainty. Judge progress by predictions on
later movements and by performance on the task.

## Starting point

The [motor dashboard](../src/robot/dashboard/motor.md#continuous-rod-model)
already estimates acceleration per amp, sliding and viscous friction, gravity
amplitude and direction, and constant bias from encoder motion and measured
q current. The server refits a rolling 30 seconds every 500 ms by default.
Each enable resets the angle reference. The estimates expire with the run.

[Shadow Auto-identify](../src/robot/dashboard/motor.md#uncertainty-and-auto-identify)
reports approximate intervals and covariance and ranks hypothetical motions
by D-optimal information gain. It cannot command motion. The XDrive current
loop and LADRC remain independent. Everything below is planned work.

**The [hand](fingers.md) and [isolated finger](finger-fixture.md) remain on
fabrication and powered-closure hold.** The [split design](split.md#limits-of-the-checks)
predicts that full closure exceeds both the paired drive's continuous rating
and the slide sensing range. Resolve those margins before powered closure.

## 1. Remember mechanics across runs

Keep separate estimates and uncertainty for quantities that change at
different rates. Store the hardware identity, configuration, units, reference
frame, calibration version and evidence behind each estimate.

| Scope | Learn | When to revisit |
|---|---|---|
| Actuator and transmission | Reflected inertia, friction, backlash, compliance | Warm-up, wear, retensioning or repair |
| Arm and hand | Link dynamics, spring preload and stiffness, routing losses | Pose changes, tool swaps or rebuilds |
| Object and interaction | Payload, contact, effective stiffness and slip | Grasp, release or external disturbance |

Start with the rod. Carry forward only quantities in a common frame. Refit
gravity phase after enable unless a measured reference aligns the runs.
Avoid counting overlapping windows repeatedly when updating persistent
information. Keep earlier validated models available for rollback and reuse.

Update the parameter combinations that a movement actually measures. Forward
motion can constrain the sum of sliding friction and bias. Reverse motion
separates them. In an initial replay, 36 of 50 runs lacked both directions.
Use those runs to test whether partial updates improve later predictions
without making the unresolved difference appear more certain.

**Check** by replaying an A → B → A load change in time order. Compare
prediction error, interval coverage, change detection and recovery of A
against the current fresh fit. Quarantine surprising observations until a
payload change, contact, sensor drift or a mechanical fault can be separated.

## 2. Instrument one tendon, then one finger

Keep the hand servos in position control. Measure effort independently with
the spring and Hall sensor at the bank. Log synchronized timestamps, target
and actual drum position, raw sensor readings, calibrated tension, wrist pose
and available finger angles. Record slack, stops, direction changes and gaps.

1. Characterize the [standalone tension rig](tendon.md) with known loads,
   then calibrate each [installed slide](split.md#tube-guided-hand-servos)
   separately under side load. Measure both directions, hysteresis, drift,
   repeatability, usable range and latency. The split design estimates up to
   13.8 N of slide drag at 98.1 N pull. Check that estimate directly.
2. Measure tool-side tension temporarily against a reference at several wrist
   angles. Identify transmission loss during winding, unwinding and reversal.
   Static friction can support a range of tool tensions for one bank reading.
3. Prioritize measurements of root and distal angles on the isolated finger.
   Account for drum take-up through finger motion, sensor displacement, line
   stretch, housing compression and slack. Fit only aggregate compliance
   where the observations cannot separate these terms.

**Check** on withheld loads, reversals and wrist poses. Report errors in
newtons and millimetres. Keep bank tension, estimated tool tension and
fingertip force distinct. The paired fingers share a floating pulley. One
upstream measurement cannot resolve the two contact forces.

## 3. Learn which movement is worth making

First compare predicted information gain with realized uncertainty reduction
and held-out prediction error on the bench. Compare motions with equal time
and travel. Test whether changing speed separates the two friction terms
and whether repeating a pull at different wrist angles exposes housing loss.

For the full arm, use the coupled rigid-body and tendon geometry to predict
the effort needed along each feasible path. Among paths that accomplish the
same task, favor those that reduce uncertainty in the effort that matters for
that task. Stop seeking extra excitation when the expected benefit is small.
Keep proposed motions in shadow mode until tracking, force, travel, thermal
and clearance limits have been independently verified.

## 4. Introduce feedback in stages

- **Arm** — compare predicted feedforward current with measured demand.
  Validate repeatable residuals on new trajectories before compensating them.
  Leave fast disturbance rejection to LADRC. A residual alone cannot identify
  human contact.
- **Hand** — measure the position servo's response, bus delay and effective
  stiffness. After the hardware holds clear, test a bounded outer tension loop
  on one line. Use tension error divided by local stiffness as an initial
  estimate of the winding correction. Verify stability, slack recovery,
  release, stale feedback and overload behavior before extending to grasping.
  Tendon tension alone cannot protect a stalled servo against overheating.

Keep independent limits and a known fallback controller. Compare tracking,
peak force and release behavior with learning disabled before enabling any
learned compensation.

## 5. Learn about grasped objects

Validate free-space predictions first. Use known fixtures to separate finger
and pad compliance from object deformation. Estimate effective stiffness from
small force changes, relaxation during a hold and hysteresis on unloading.
Combine arm effort and pose across supported lifts to estimate payload and
center of mass. Require independent evidence of slip before inferring friction.
Test on previously unseen objects and verify that releasing an object restores
the unloaded predictions without rewriting the hand model.

## Research references

- [Swevers et al.](https://doi.org/10.1109/70.631234) compared excitation designs on an industrial arm using motor current and encoder measurements.
- [Camoriano et al.](https://arxiv.org/abs/1601.04549) combined rigid-body dynamics and incremental regression on an iCub arm.
- [RATTLE](https://arxiv.org/abs/2203.01547) combined task motion and information gathering. The published on-orbit estimates used offline replay.
- [Haninger and Tomizuka](https://arxiv.org/abs/1901.03872) studied changing mechanical configurations and external perturbations during interaction.
