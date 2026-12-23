"""Time steady-state batched LOX, excluding compilation and command uploads."""

import argparse
import gc
import time

import numpy as np
import warp as wp

from robot.robots.batch.simulation import DT, Batch
from robot.sim import KP


def benchmark(worlds, steps, device):
    gc.collect()
    wp.synchronize_device(device)
    before = wp.get_mempool_used_mem_current(device) if device.is_cuda else 0
    sim = Batch(worlds, device)
    phase = np.linspace(-1, 1, worlds) if worlds > 1 else np.zeros(1)
    targets = np.tile([6.0, 42, 96, 15, 10, 4, 12, 12, 12], (worlds, 1))
    targets[:, 0] += 12 * phase
    sim.send(targets, kp=KP + 10 * phase)
    sim.advance(20)
    wp.synchronize_device(device)
    start = time.perf_counter()
    sim.advance(steps)
    wp.synchronize_device(device)
    elapsed = time.perf_counter() - start
    memory = "n/a"
    if device.is_cuda:
        memory = f"{(wp.get_mempool_used_mem_current(device) - before) / 2**20:.2f}"
    if not all(np.isfinite(x.numpy()).all() for x in (sim.q, sim.v, sim.forces)):
        raise RuntimeError(f"non-finite state at {worlds} worlds")
    rate = steps / elapsed
    print(
        f"{worlds:6} {1000 / rate:10.3f} {worlds * rate:14,.0f} {rate * DT:10.2f} {worlds * rate * DT:11.2f} {memory:>10}",
        flush=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worlds", nargs="+", type=int, default=[16])
    parser.add_argument("--steps", type=int, default=1000)
    parser.add_argument("--device", default="cuda")
    args = parser.parse_args()
    if min(args.worlds) < 1 or args.steps < 1:
        parser.error("worlds and steps must be positive")
    device = wp.get_device(args.device)
    print(f"{device.name}, {args.steps} steps at {DT * 1000:g} ms")
    print(
        "worlds    ms/step    arm-steps/s    x/world     x/total   pool MiB", flush=True
    )
    for count in args.worlds:
        benchmark(count, args.steps, device)


if __name__ == "__main__":
    main()
