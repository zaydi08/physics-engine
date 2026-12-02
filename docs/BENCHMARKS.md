# Benchmarks

Step time of `World::step` at 120 Hz, measured with Google Benchmark on an Apple M5 Pro
(10 performance + 5 efficiency cores), `release` preset, float precision.

```bash
cmake --preset release && cmake --build --preset release
./build/release/bench/phys_bench --benchmark_min_time=0.5s
```

`threads:0` means one thread per core; `threads:1` is single-threaded. Results are
bit-identical for every thread count (see `tests/test_world.cpp`).

## Scenes

- **RestingGrid**: N unit boxes resting in a grid on a static floor, each touching only
  the floor. That means many tiny islands, the best case for threading. `sleep:0` simulates every
  body every step (worst case); `sleep:1` lets them fall asleep (a real scene at rest).
- **Pile**: N boxes dropped as a column 8x8 wide, timed during the first second of the
  collapse. One big moving island: sleeping can't help, and threading only helps detection.

## History: RestingGrid, 2048 bodies

| Change | PR | 1 thread | All cores | Sleeping, 1 thread |
|---|---|---|---|---|
| Baseline: O(n^2) pairs, solver allocating per step | #4 | 27.5 ms | n/a | n/a |
| Hot/cold SolverBody, workspace reuse, AABBs once per step | #6 | 7.9 ms | n/a | n/a |
| Sort-and-sweep broad phase | #6 | 5.9 ms | n/a | n/a |
| Warm starting (10 to 8 iterations) | #6 | 5.0 ms | n/a | n/a |
| Thread pool, island-parallel solver | #6 | 5.0 ms | 1.16 ms | n/a |
| Solver early-out on convergence, threading work thresholds | #8 | 1.33 ms | 0.76 ms | n/a |
| Sleeping islands | #8 | 1.33 ms | 0.76 ms | 0.29 ms |
| Broad phase skips sleepers, AABB cache | #9 | 1.24 ms | 0.61 ms | 0.031 ms |

Intermediate rows from #6 were measured single-threaded before threading existed. Warm
starting first shipped at 6 iterations (3.9 ms) and was raised to 8 after x86 CI showed
4-box stacks jittering.

## Current results (PR #9)

| Scene | Bodies | 1 thread | All cores |
|---|---|---|---|
| RestingGrid, awake | 64 | 34 µs | 35 µs |
| RestingGrid, awake | 1024 | 0.58 ms | 0.36 ms |
| RestingGrid, awake | 2048 | 1.24 ms | 0.61 ms |
| RestingGrid, awake | 8192 | 6.5 ms | 3.1 ms |
| RestingGrid, sleeping | 2048 | 31 µs | 32 µs |
| RestingGrid, sleeping | 8192 | 130 µs | 132 µs |
| Pile | 256 | 0.67 ms | 0.68 ms |
| Pile | 1024 | 2.06 ms | 1.87 ms |

Below roughly 1000 broad-phase pairs or 2048 contact points, steps stay single-threaded
on purpose: handing work to the pool costs ~10-50 µs (`World::Settings::parallel`).

## Explosions (PR #10)

`explode()` is called once per click, not per step. Measured on a sleeping RestingGrid,
single-threaded, one blast of the default radius (6 m) hitting ~60 boxes:

| Bodies | Step while asleep | `explode()` | First step after | Avg step over the next 1 s |
|---|---|---|---|---|
| 2048 | 31 µs | 14 µs | 0.25 ms | 0.70 ms |
| 8192 | 130 µs | 52 µs | 0.52 ms | 0.30 ms |

`explode()` scans every body's AABB (O(n)). At under 1% of a 120 Hz frame that's fine for
clicks. If it ever runs every frame, a bounding-sphere distance check before `aabb_of` would
skip the rotation-matrix work for bodies far from the blast.

## Known limits

- One big island (Pile) solves on a single thread; only detection is parallel.
- Stacks taller than ~4 boxes still jitter slightly at any iteration count.
- No SIMD yet.
