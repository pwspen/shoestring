# tests/robots

Tests for `robot.robots`: each robot's unit mapping, its Newton model's layout,
and its simulator holding and moving it, with the real physics on the CPU, so
keep each to a couple of simulated seconds. The SO-100 tests download its
model on first run and skip when they can't. See [../README.md](../README.md)
for how to run them.
