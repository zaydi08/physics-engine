#pragma once

#include <cstdint>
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
        /// How much work a phase needs before it is split across threads. Below these,
        /// waking the worker threads costs more than it saves.
        ParallelThresholds parallel{};

        /// SLEEPING: a pile of boxes at rest still costs full price every step (collision
        /// tests, solver passes) to compute "nothing moves". So when every body in an island
        /// (a group of touching bodies) has been nearly still for `time_to_sleep` seconds,
        /// the whole island goes to sleep and is skipped until something touches it.
        struct Sleep {
            bool enabled{true};
            Real linear_threshold{Real(0.05)};   ///< m/s: slower than this counts as still
            Real angular_threshold{Real(0.05)};  ///< rad/s
            Real time_to_sleep{Real(0.5)};       ///< seconds of stillness before sleeping
        };
        Sleep sleep{};
    };

    World() = default;
    explicit World(const Settings& settings) : settings_{settings} {}

    BodyId add_body(const Body& body);
    void clear() noexcept {
        bodies_.clear();
        contacts_.clear();
        sleep_group_.clear();
        aabbs_.clear();
        aabb_dirty_.clear();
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
    /// Mutable access WAKES the body: whoever asks for a writable body is about to move,
    /// push or teleport it, and a sleeping body would ignore that. (Read-only access through
    /// bodies() never wakes anything.)
    [[nodiscard]] Body& body(BodyId id) {
        Body& b = bodies_.at(id);
        wake(b);
        aabb_dirty_[id] = 1;  // it may be moved: recompute its bounding box next step
        return b;
    }
    /// Wakes every body, e.g. after changing gravity: sleepers would otherwise ignore it.
    void wake_all() noexcept;
    [[nodiscard]] const Settings& settings() const noexcept { return settings_; }
    /// Mutable access, e.g. to toggle gravity from the sandbox.
    [[nodiscard]] Settings& settings() noexcept { return settings_; }

private:
    Settings settings_{};
    std::vector<Body> bodies_;
    std::vector<Manifold> contacts_;

    // Scratch buffers reused every step (they keep their capacity, so no per-step mallocs).
    // Bounding boxes are CACHED between steps: a static or sleeping body's box can't change,
    // so only awake bodies and "dirty" ones (new, accessed through body(id), or just put to
    // sleep) are recomputed.
    std::vector<AABB> aabbs_;
    std::vector<std::uint8_t> aabb_dirty_;  // uint8_t, not vector<bool>: see world.cpp
    std::vector<std::uint8_t> active_;      // 1 = dynamic and awake, for the broad phase
    std::vector<BodyPair> pairs_;
    SweepAndPrune broad_phase_;
    SolverWorkspace solver_workspace_;
    std::vector<std::optional<Manifold>> narrow_results_;  // one slot per broad-phase pair

    /// Created on the first step (and again if settings().threads changes). Held by
    /// unique_ptr because ThreadPool can't be moved, and World should still be movable.
    std::unique_ptr<ThreadPool> pool_;

    // Sleeping (see world.cpp). Bodies that fell asleep together share a group id, so
    // touching one of them wakes the whole group (half a stack must not stay frozen).
    std::vector<std::uint32_t> sleep_group_;  // per body, valid while asleep
    std::uint32_t next_sleep_group_{0};
    std::vector<Real> island_min_sleep_;  // scratch, per island root
    std::vector<std::uint32_t> group_of_root_;
    std::vector<std::uint32_t> groups_to_wake_;
    void update_sleep(Real dt);
    bool wake_touched_sleepers();                     // returns true if anything woke
    void wake_sleepers_overlapping(const AABB& box);  // adds their groups to groups_to_wake_
    void wake_listed_groups();                        // wakes groups_to_wake_
    ThreadPool* pool();  // returns nullptr when running single-threaded
};

}  // namespace phys
