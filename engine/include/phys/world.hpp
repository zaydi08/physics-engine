#pragma once

#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "phys/aabb.hpp"
#include "phys/body.hpp"
#include "phys/broad_phase.hpp"
#include "phys/config.hpp"
#include "phys/contact.hpp"
#include "phys/math/vec3.hpp"
#include "phys/raycast.hpp"
#include "phys/solver.hpp"
#include "phys/thread_pool.hpp"

namespace phys {

class World {
public:
    struct Settings {
        Vec3 gravity{Real(0), Real(-9.81), Real(0)};
        SolverSettings solver{};
        /// Threads used by step(), counting the caller. 0 = one per CPU core, 1 = no
        /// threading. The simulation result is the same for every value (see solver.cpp).
        unsigned threads{0};
    };

    World() = default;
    explicit World(const Settings& settings) : settings_{settings} {}

    BodyId add_body(const Body& body);
    void clear() noexcept {
        bodies_.clear();
        contacts_.clear();
        // Body ids get reused after a clear, so last step's warm-start impulses would be
        // matched to the wrong bodies.
        solver_workspace_.cache.clear();
    }

    /// Advances the simulation by `dt` seconds. Call with a fixed timestep.
    ///
    /// One step, in order:
    ///   1. forces and gravity change velocities (and spin)
    ///   2. detect_contacts() finds every touching pair
    ///   3. the solver adjusts velocities so contacts push apart, bounce and grip
    ///   4. velocities move the bodies (and turn them)
    /// Solving BEFORE moving is what keeps bodies from sinking into each other.
    void step(Real dt);

    /// Finds every touching pair of bodies and stores their contacts (see contacts()).
    /// Broad phase (sort and sweep, see broad_phase.hpp) finds the pairs whose bounding
    /// boxes overlap; only those get the exact narrow-phase test. step() calls this itself.
    void detect_contacts();

    /// The contacts found during the most recent step().
    [[nodiscard]] std::span<const Manifold> contacts() const noexcept { return contacts_; }

    /// The closest body hit by the ray `origin + t * direction` (unit direction) within
    /// max_distance, or std::nullopt. Tests every body: fine for interactive use (a few
    /// rays per frame); the Milestone 5 broad phase can speed it up later.
    [[nodiscard]] std::optional<RayHit> raycast(const Vec3& origin, const Vec3& direction,
                                                Real max_distance) const;

    [[nodiscard]] std::span<const Body> bodies() const noexcept { return bodies_; }
    [[nodiscard]] Body& body(BodyId id) { return bodies_.at(id); }
    [[nodiscard]] const Settings& settings() const noexcept { return settings_; }
    /// Mutable access, e.g. to toggle gravity from the sandbox.
    [[nodiscard]] Settings& settings() noexcept { return settings_; }

private:
    Settings settings_{};
    std::vector<Body> bodies_;
    std::vector<Manifold> contacts_;

    // Scratch buffers reused every step (they keep their capacity, so no per-step mallocs).
    std::vector<AABB> aabbs_;
    std::vector<BodyPair> pairs_;
    SweepAndPrune broad_phase_;
    SolverWorkspace solver_workspace_;
    std::vector<std::optional<Manifold>> narrow_results_;  // one slot per broad-phase pair

    /// Created on the first step (and again if settings().threads changes). Held by
    /// unique_ptr because ThreadPool can't be moved, and World should still be movable.
    std::unique_ptr<ThreadPool> pool_;
    ThreadPool* pool();  // returns nullptr when running single-threaded
};

}  // namespace phys
