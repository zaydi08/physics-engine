#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "phys/body.hpp"
#include "phys/config.hpp"
#include "phys/contact.hpp"
#include "phys/math/mat3.hpp"
#include "phys/math/vec3.hpp"
#include "phys/thread_pool.hpp"

namespace phys {

/// Knobs for the contact solver. The defaults are typical values used by real engines.
struct SolverSettings {
    /// How many passes over all contacts per step. Each pass fixes one contact at a time,
    /// which slightly disturbs its neighbours; more passes = more accurate stacks, more cost.
    /// 8 with warm starting: the lowest count where stacks of up to 4 boxes come fully to
    /// rest on both ARM (fused multiply-add) and x86 rounding (measured; at 6 a 4-box stack
    /// keeps jittering on x86). Taller stacks still jitter slightly at any count.
    int iterations{8};

    /// Baumgarte factor: the fraction of any overlap removed per step (0.1-0.3 is typical).
    /// Higher fixes sinking faster but adds energy (bouncy, jittery stacks).
    Real baumgarte{Real(0.2)};

    /// Overlap we tolerate without correcting (metres). A little slop stops resting bodies
    /// from being pushed in and out every step, which is the main source of jitter.
    Real slop{Real(0.005)};

    /// Approach speed (m/s) below which bodies don't bounce. Without it, a box resting on
    /// the floor would bounce on every tiny gravity-induced approach and never settle.
    Real restitution_threshold{Real(1)};

    /// Start each step from the impulses found last step instead of from zero. Resting
    /// contacts need nearly the same impulse every step, so the solver begins close to the
    /// answer and converges in far fewer iterations. This is what makes stacks stable.
    bool warm_starting{true};

    /// Stop iterating an island early once a full pass changes no contact's velocity by
    /// more than this (m/s). Resting piles, already close thanks to warm starting, often
    /// converge in a pass or two (measured: 2048 resting boxes 2.39 -> 1.33 ms per step).
    /// Looser values make stacks jitter again (1e-3: a 4-box stack never settles on x86).
    /// 0 = always run all `iterations` passes.
    Real convergence_tolerance{Real(3e-4)};
};

namespace detail {

/// The ONLY things the solver's inner loop touches for a body, packed into 64 bytes (one
/// cache line on most CPUs). A full Body is ~200 bytes, and most of it (shape, force,
/// position, local inertia...) is never read while iterating. Copying the hot fields into a
/// small, tightly packed array means each body costs one cache-line load instead of several.
/// This "split hot from cold data" idea is the core of data-oriented design.
struct alignas(64) SolverBody {
    Vec3 velocity{};
    Vec3 angular_velocity{};
    Mat3 inverse_inertia_world{};  // world-space, computed once per step
    Real inverse_mass{0};
};

/// Everything precomputed for one contact point, so the inner loop only does cheap math.
struct ContactConstraint {
    std::uint32_t a{};
    std::uint32_t b{};
    Vec3 normal{};    // from A toward B
    Vec3 tangent1{};  // two directions in the contact plane, for friction
    Vec3 tangent2{};
    Vec3 ra{};  // from A's center to the contact point
    Vec3 rb{};  // from B's center to the contact point

    // "Effective mass" along each direction: how much the relative velocity at the contact
    // changes per unit of impulse, inverted. Includes how easily each body spins there.
    Real normal_mass{};
    Real tangent_mass1{};
    Real tangent_mass2{};

    Real target_speed{};  // separating speed the normal impulse aims for (bounce/overlap fix)
    Real friction{};      // combined friction coefficient

    // Running totals of impulse applied during this step. Clamping the TOTAL (rather than
    // each individual kick) lets later passes undo an earlier over-correction. This is the
    // key trick that makes sequential impulses converge.
    Real normal_impulse{0};
    Real tangent_impulse1{0};
    Real tangent_impulse2{0};
};

/// Impulses remembered from last step for one contact point, for warm starting.
struct CachedImpulse {
    std::uint64_t pair_key{};  // (a << 32) | b, so entries sort and search by body pair
    Vec3 local_point{};        // contact point in body A's own frame: stays put as A moves
    Real normal_impulse{};
    Vec3 friction_impulse{};  // world space, so it survives the tangent basis changing
};

}  // namespace detail

/// Scratch memory the solver reuses from step to step. std::vector::clear() keeps the
/// capacity, so after the first few steps solve_contacts does no heap allocation at all
/// (malloc/free inside a 120 Hz loop is slow and makes frame times uneven). World owns one.
struct SolverWorkspace {
    std::vector<detail::SolverBody> bodies;
    std::vector<detail::ContactConstraint> constraints;
    /// Last step's impulses, sorted by pair_key (warm starting). `next_cache` is filled
    /// during a step and then swapped in; swapping two vectors just swaps their pointers.
    std::vector<detail::CachedImpulse> cache;
    std::vector<detail::CachedImpulse> next_cache;
    // Island bookkeeping (see solver.cpp).
    std::vector<std::uint32_t> manifold_offset;
    std::vector<std::uint32_t> parent;
    std::vector<std::uint32_t> island_of_root;
    std::vector<std::uint32_t> island_start;
    std::vector<std::uint32_t> island_fill;
    std::vector<std::uint32_t> constraint_island;
    std::vector<std::uint32_t> island_order;
};

/// Same as below, but reuses `workspace` instead of allocating fresh buffers every call, and
/// solves independent islands on `pool`'s threads (nullptr = single-threaded). The result
/// is identical either way.
void solve_contacts(std::span<Body> bodies, std::span<const Manifold> manifolds, Real dt,
                    const SolverSettings& settings, SolverWorkspace& workspace, ThreadPool* pool,
                    const ParallelThresholds& parallel = {});

/// Changes the velocities of `bodies` so that the contacts in `manifolds` are respected:
/// no sinking into each other, bouncing according to restitution, and friction resisting
/// sliding. Positions are NOT changed here; World::step integrates them afterwards.
///
/// `manifolds[i].a` and `.b` are indices into `bodies`.
void solve_contacts(std::span<Body> bodies, std::span<const Manifold> manifolds, Real dt,
                    const SolverSettings& settings);

}  // namespace phys
