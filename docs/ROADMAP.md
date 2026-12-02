# Roadmap

Each milestone ends with something you can demo, test and benchmark. For every
milestone: write the tests first, keep the `debug` preset (sanitizers) as your
daily driver, and commit on a feature branch with a PR so CI runs.

"Realistic" here means what serious real-time engines (Box2D/Box3D, Jolt, PhysX,
Bullet) aim for: stable stacking, believable friction, no tunneling, no jitter,
energy that doesn't blow up — at 60+ FPS with thousands of bodies.

## Status at v1.0 (project complete)

| Milestone | Status | What was built |
|---|---|---|
| M1 Math library | Done | `Vec3`/`Quat`/`Mat3` templates with a float/double switch; `AABB` in M3 |
| M2 Rigid-body dynamics | Done | Inertia tensors, gyroscopic term, world-space inverse inertia; sleeping added later |
| M3 Narrow phase | Partly | Sphere-sphere, sphere-box, box-box (SAT + Sutherland-Hodgman clipping), ray casting. No capsules, convex hulls or GJK/EPA |
| M4 Solver | Done | Sequential impulses, friction, restitution, Baumgarte, warm starting with a sorted contact cache, convergence early-out |
| M5 Broad phase | Done, differently | Sort and sweep with temporal coherence and active/sleeping lists instead of a dynamic AABB tree |
| M6 Joints | Not built | |
| M7 Performance | Mostly | Hot/cold data split, island detection, thread pool with island-parallel solving (deterministic), work thresholds. No SIMD, PGO or LTO |
| M8 Stretch goals | Not built | Explosions and an interactive sandbox with GPU-instanced rendering were built instead |

Measured results for every step: [BENCHMARKS.md](BENCHMARKS.md). The rest of this file is
the original plan, kept for reference.

---

## M1 — Math library
`Vec3` (started), `Quat`, `Mat3`, `Transform`, `AABB`.
- Quaternion multiply, normalize, rotate vector, integrate by angular velocity
- `Mat3` multiply, transpose, inverse; build from quaternion
- Property-based tests (e.g. rotating then inverse-rotating returns the input)

**C++ you'll learn:** value semantics, `constexpr`, operator overloading,
`[[nodiscard]]`, `noexcept`, templates (`Vec3<T>`?) vs. concrete types, header-only code.

## M2 — Rigid-body dynamics
Orientation, angular velocity, mass & inertia tensor (box, sphere, capsule),
forces/torques, world-space inverse inertia, sleeping.
- Demo: a spinning box tumbling in zero gravity (watch the Dzhanibekov effect!)

**C++:** class invariants, encapsulation, strong types (`BodyId`), `std::span`.

## M3 — Shapes & narrow-phase collision
Sphere, box, capsule, convex hull. Sphere-sphere and sphere-box analytically,
then general convex vs. convex with **GJK** (overlap) + **EPA** (penetration
depth/normal). Contact manifolds via face clipping (Sutherland–Hodgman).
- Demo: debug-draw contact points and normals

**C++:** `std::variant` + `std::visit` vs. virtual dispatch — benchmark both;
concepts (`template <Shape S>`), `std::array`, `std::optional`.

## M4 — Constraint solver (the hard, impressive part)
Sequential impulses with accumulated impulses, **warm starting**, Coulomb
friction (two tangent directions), restitution, Baumgarte or soft-constraint
(“soft step”) position correction, contact caching across frames.
- Demo: a stable 20-box tower and a pyramid that doesn't jitter

**C++:** hash maps for contact caching, cache-friendly loops, numerical
stability, `float` vs `double` trade-offs.

## M5 — Broad phase
Start with O(n²), then a **dynamic AABB tree (BVH)** with fat AABBs and tree
rotations; compare with sweep-and-prune or a spatial hash.
- Benchmark: pairs/second and step time at 1k / 10k / 100k bodies

**C++:** custom node pools / free lists, indices instead of pointers,
`std::pmr` allocators, profiling with Tracy.

## M6 — Joints
Ball-socket, hinge (with limits and motor), slider, fixed.
- Demo: ragdoll, chain bridge, a car with hinge-joint wheels

**C++:** polymorphism done carefully, `std::unique_ptr`, interface design.

## M7 — Performance
Data-oriented redesign (structure-of-arrays), SIMD (NEON on Apple Silicon /
SSE/AVX on x86), **island detection** + a job system to solve islands in
parallel with `std::jthread`, lock-free queues, `[[likely]]`, PGO/LTO.
- Resume numbers come from here

**C++:** memory model & atomics, false sharing, alignment (`alignas`),
move semantics, measuring before optimizing.

## M8 — Realism stretch goals
- **Continuous collision detection** (no bullets through walls)
- **XPBD** soft bodies and cloth
- SPH fluids
- WebAssembly build (Emscripten) so anyone can try it from a link
