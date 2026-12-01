# Physics Engine

[![CI](https://github.com/zaydi08/physics-engine/actions/workflows/ci.yml/badge.svg)](https://github.com/zaydi08/physics-engine/actions/workflows/ci.yml)

A real-time 3D rigid-body physics engine written from scratch in modern C++ (C++23),
with an interactive 3D visualizer.

<!-- TODO: replace with a GIF of the sandbox once collisions work -->

## Status

Early development — see [docs/ROADMAP.md](docs/ROADMAP.md).

- [x] Build system, CI on Linux/macOS/Windows, sanitizers, tests, benchmarks
- [x] Fixed-timestep simulation loop + 3D visualizer
- [ ] Math library (quaternions, matrices, transforms)
- [ ] Rigid-body dynamics (rotation, inertia tensors)
- [ ] GJK/EPA collision detection, contact manifolds
- [ ] Sequential-impulse solver with friction & warm starting
- [ ] Dynamic AABB tree broad phase
- [ ] Joints, multithreading, SIMD

## Project layout

```
engine/    the physics library (no rendering code — usable by any app)
sandbox/   3D visualizer app built on raylib
tests/     unit tests (Catch2)
bench/     micro-benchmarks (Google Benchmark)
cmake/     build helpers: warnings, sanitizers, dependencies
```

## Building

Requirements: CMake ≥ 3.25, Ninja, and a C++23 compiler (Clang 17+, GCC 13+, MSVC 2022).
Dependencies (raylib, Catch2, Google Benchmark) are downloaded automatically.

```bash
cmake --preset debug          # configure (Debug + AddressSanitizer + UBSan)
cmake --build --preset debug  # compile
ctest --preset debug          # run tests
./build/debug/sandbox/sandbox # launch the visualizer
```

Use the `release` preset for benchmarks and `profile` for profiling:

```bash
cmake --preset release && cmake --build --preset release
./build/release/bench/phys_bench
```

### Sandbox controls

| Key   | Action             |
|-------|--------------------|
| Space | Spawn 25 bodies    |
| R     | Reset              |
| P     | Pause              |
| O     | Toggle orbit camera|
