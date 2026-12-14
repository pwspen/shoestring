# Readouts in rerun

What the dashboard's servo table used to draw, logged by `readouts.py` from
each snapshot at 20 Hz, live and simulated alike:

- `usage`: how hard each servo pushes, % of its torque limit (the lower of
  `Torque_Limit` and `Max_Torque_Limit`), and `load_limit`, the limiter's
  limit for it (the grip limit for the gripper). Plotted together as "Load,
  % of torque limit"; a joint keeps one colour in every plot.
- `readings/<key>`: current, temperature, voltage, speed, position, goal and
  the leader's target, one tab each.
- `events`: when the limiter starts holding a joint short of the leader, a
  servo raises an alarm, and when it's back to normal.

Each quantity is one entity with a series per joint. The viewer pays per
logged entity: 54 of them 20 times a second left the page minutes behind,
nine keep it live. Show or hide a joint from a plot's legend.

`blueprint()` is the layout a run sends: the arm, then those plots, with
anything else the run logs (the sim's torques and deflections, teleop's raw
load) under Other. Rearranged views last until the next run sends its own.
