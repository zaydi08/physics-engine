# Physics Engine

[![CI](https://github.com/zaydi08/physics-engine/actions/workflows/ci.yml/badge.svg)](https://github.com/zaydi08/physics-engine/actions/workflows/ci.yml)

A real-time 3D rigid-body physics engine written from scratch in modern C++ (C++23), with an
interactive sandbox for building scenes, launching objects and knocking things over.

![Sandbox: an explosion scatters a pyramid and knocks a tower; resting dominoes are asleep (darker)](docs/images/sandbox.png)

## Features

- **Rigid-body dynamics**: quaternion orientation, inertia tensors, gyroscopic torque
  (asymmetric boxes tumble correctly; tests check angular momentum and energy conservation)
- **Collision detection**: spheres and boxes; box-box via the Separating Axis Theorem with
  Sutherland-Hodgman face clipping for full contact patches; AABB pre-test
- **Contact solver**: sequential impulses with accumulated clamping, Coulomb friction,
  restitution and Baumgarte stabilization; warm starting from a contact cache, and an
  early exit once an island converges; stacks, pyramids and domino runs stay stable
- **Broad phase**: sort and sweep with temporal coherence (insertion sort), split into
  active and sleeping/static lists so resting bodies cost almost nothing
- **Sleeping islands**: groups of touching bodies that have come to rest stop being
  simulated, and wake as a group when something touches them
- **Multithreading**: a custom thread pool solves independent islands in parallel;
  results are bit-identical for any thread count (tested), and ThreadSanitizer-clean
- **Ray casting** against spheres and rotated boxes (slab method)
- **Explosions and impulses**: radial blasts with (1 - d/r)^2 falloff, applied at each body's
  nearest surface so side blasts also make objects tumble; mass-correct (impulse / mass)
- **Float or double precision**, chosen at configure time (`-DPHYS_DOUBLE_PRECISION=ON`);
  the math library is templated and tested in both
- **Interactive sandbox** with a Dear ImGui panel: object presets, materials, live solver
  tuning, and three mouse tools (place, slingshot with predicted trajectory, grab and drag)
- **GPU-instanced rendering** with a custom lighting shader: one draw call per shape type.
  At 2,000 bodies a frame takes 3.6 ms instead of 27.7 ms (7.8x), measured with
  `sandbox --stress 2000` vs `sandbox --stress 2000 --legacy-render` (release, Apple M5 Pro)

## Performance

`World::step` for 2,048 boxes resting on a floor (Apple M5 Pro, release build):

| | Step time |
|---|---|
| Before optimization (O(n²) pairs) | 27.5 ms |
| Now, 1 thread | 1.24 ms |
| Now, all cores | 0.61 ms (45x faster) |
| Now, bodies asleep | 0.031 ms |

Main techniques: hot/cold data split (a 64-byte, cache-line-sized solver body), zero
allocations per step, sort-and-sweep broad phase, warm starting, island-parallel solving,
and sleeping. Threading only kicks in for large scenes, because handing work to the pool
costs 10-50 µs. Full history, scenes and how to reproduce: [docs/BENCHMARKS.md](docs/BENCHMARKS.md).

## Project layout

```
engine/    the physics library (no rendering code; usable by any app)
sandbox/   interactive 3D app: raylib rendering + Dear ImGui panel
tests/     unit tests (Catch2), run in float, double and under ASan/UBSan in CI
bench/     micro-benchmarks (Google Benchmark)
cmake/     build helpers: warnings, sanitizers, dependencies
docs/      roadmap, benchmark history and images
```

## Building

Requirements: CMake 3.25+, Ninja, and a C++23 compiler (Clang 17+, GCC 13+, MSVC 2022).
Dependencies (raylib, Dear ImGui, rlImGui, Catch2, Google Benchmark) are downloaded
automatically at pinned versions.

```bash
cmake --preset debug          # configure (Debug + AddressSanitizer + UBSan)
cmake --build --preset debug  # compile
ctest --preset debug          # run tests
./build/debug/sandbox/sandbox # launch the sandbox
```

For a smooth frame rate, use the optimized build; `release` is also the one for benchmarks:

```bash
cmake --preset release && cmake --build --preset release
./build/release/sandbox/sandbox
./build/release/bench/phys_bench
```

`sandbox --screenshot out.png [--blast]` renders two seconds, saves a screenshot and exits
(`--blast` sets off an explosion just before the picture).
`sandbox --stress N [--legacy-render]` times rendering N bodies (vsync off) and prints the result.

## Sandbox controls

| Input | Action |
|---|---|
| Left click | Use the current tool (place / slingshot / grab / explode) |
| 1 / 2 / 3 / 4 | Place / Slingshot / Grab / Explode |
| Right-drag | Orbit the camera |
| Scroll | Zoom, or move a grabbed object nearer/farther |
| Middle-drag | Pan |
| P / N | Pause / step one physics step |
| C | Show contact points and normals |
| R | Reset the scene |

## Status

Version 1.0: the project is complete. See [docs/ROADMAP.md](docs/ROADMAP.md) for what
was built in each milestone and what was left out.

- [x] Build system, CI on Linux/macOS/Windows, sanitizers, tests, benchmarks
- [x] Math library (vectors, quaternions, matrices), float/double switch
- [x] Rigid-body dynamics (rotation, inertia tensors, gyroscopic term)
- [x] Collision detection (SAT, face clipping, contact manifolds), ray casting
- [x] Sequential-impulse solver with friction, restitution and warm starting
- [x] Broad phase (sort and sweep), sleeping islands
- [x] Multithreading (island-parallel solver, parallel narrow phase)
- [x] Interactive sandbox (ImGui panel, presets, place / slingshot / grab / explode)
- [ ] Not built: capsules and convex hulls (GJK/EPA), joints, SIMD, continuous collision

Known limitations: stacks taller than about four boxes jitter slightly; one large
connected pile solves on a single thread.
