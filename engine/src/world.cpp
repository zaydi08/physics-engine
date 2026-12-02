#include "phys/world.hpp"

#include <algorithm>
#include <thread>

#include "phys/aabb.hpp"
#include "phys/collision.hpp"
#include "phys/dynamics.hpp"
#include "phys/solver.hpp"

namespace phys {

BodyId World::add_body(const Body& body) {
    const auto id = static_cast<BodyId>(bodies_.size());
    bodies_.push_back(body);
    return id;
}

ThreadPool* World::pool() {
    unsigned wanted = settings_.threads;
    if (wanted == 0) {
        wanted = std::max(1U, std::thread::hardware_concurrency());  // may report 0: unknown
    }
    if (wanted <= 1) {
        pool_.reset();
        return nullptr;
    }
    if (!pool_ || pool_->size() != wanted) {
        pool_ = std::make_unique<ThreadPool>(wanted);
    }
    return pool_.get();
}

namespace {

// Work per chunk for the per-body loops. Big enough that the cost of handing out a chunk is
// negligible, small enough to split a few thousand bodies across cores.
constexpr std::size_t kBodyGrain = 256;

/// fn(begin, end) over [0, count) on the pool, or inline without one.
template <class Fn>
void for_range(ThreadPool* pool, std::size_t count, std::size_t grain, Fn&& fn) {
    if (pool != nullptr) {
        pool->parallel_for(count, grain, fn);
    } else if (count > 0) {
        fn(std::size_t{0}, count);
    }
}

}  // namespace

void World::step(Real dt) {
    ThreadPool* const threads = pool();

    // --- 1. Forces change velocities (static bodies never move) ---
    // Every body is independent here, so the loop splits across threads with no locking.
    for_range(threads, bodies_.size(), kBodyGrain, [&](std::size_t begin, std::size_t end) {
        for (std::size_t i = begin; i < end; ++i) {
            Body& b = bodies_[i];
            if (b.inverse_mass <= Real(0)) {
                continue;
            }
            // a = gravity + F/m  (gravity is already an acceleration, so no mass needed).
            b.velocity += (settings_.gravity + b.force * b.inverse_mass) * dt;
            integrate_angular_velocity(b, dt);
        }
    });

    // --- 2. Find contacts at the current positions ---
    detect_contacts();

    // --- 3. Fix the velocities so contacts are respected ---
    solve_contacts(bodies_, contacts_, dt, settings_.solver, solver_workspace_, threads);

    // --- 4. Move: semi-implicit Euler uses the NEW (solved) velocities ---
    for_range(threads, bodies_.size(), kBodyGrain, [&](std::size_t begin, std::size_t end) {
        for (std::size_t i = begin; i < end; ++i) {
            Body& b = bodies_[i];
            if (b.inverse_mass <= Real(0)) {
                continue;
            }
            b.position += b.velocity * dt;
            integrate_orientation(b, dt);

            // Forces and torques only last one step: clear them so callers re-apply each frame.
            b.force = {};
            b.torque = {};
        }
    });
}

std::optional<RayHit> World::raycast(const Vec3& origin, const Vec3& direction,
                                     Real max_distance) const {
    std::optional<RayHit> closest;
    const auto count = static_cast<BodyId>(bodies_.size());
    for (BodyId i = 0; i < count; ++i) {
        // Shrinking max_distance to the best hit so far lets later bodies reject early.
        const Real limit = closest ? closest->distance : max_distance;
        if (std::optional<RayHit> hit = raycast_body(bodies_[i], origin, direction, limit)) {
            hit->body = i;
            closest = hit;
        }
    }
    return closest;
}

void World::detect_contacts() {
    contacts_.clear();

    // Bounding boxes ONCE per body, up front: O(n) work. The old version called aabb_of
    // inside the pair loop, rebuilding each box's rotation matrix for every pair it was in,
    // i.e. n^2 times. Profiling showed that was most of the step time at 2048 bodies.
    ThreadPool* const threads = pool();
    aabbs_.resize(bodies_.size());
    for_range(threads, bodies_.size(), kBodyGrain, [&](std::size_t begin, std::size_t end) {
        for (std::size_t i = begin; i < end; ++i) {
            aabbs_[i] = aabb_of(bodies_[i]);
        }
    });

    // Broad phase: only pairs whose boxes overlap, sorted by (a, b) so the contact order
    // matches the old all-pairs loop exactly.
    broad_phase_.find_pairs(aabbs_, bodies_, pairs_);

    // Narrow phase: the exact (expensive) shape test, only for those candidates. Each pair
    // writes into ITS OWN slot, so threads never touch the same memory; then one pass keeps
    // the hits in pair order. Same contacts, same order, whatever the thread count.
    narrow_results_.resize(pairs_.size());
    for_range(threads, pairs_.size(), 64, [&](std::size_t begin, std::size_t end) {
        for (std::size_t k = begin; k < end; ++k) {
            const auto [i, j] = pairs_[k];  // structured binding unpacks BodyPair{a, b}
            narrow_results_[k] = collide(bodies_[i], bodies_[j]);
        }
    });
    for (std::size_t k = 0; k < pairs_.size(); ++k) {
        if (std::optional<Manifold>& m = narrow_results_[k]) {
            m->a = pairs_[k].a;
            m->b = pairs_[k].b;
            contacts_.push_back(*m);
        }
    }
}

}  // namespace phys
