#include "phys/world.hpp"

#include <algorithm>
#include <limits>
#include <thread>

#include "phys/aabb.hpp"
#include "phys/collision.hpp"
#include "phys/dynamics.hpp"
#include "phys/solver.hpp"

namespace phys {

BodyId World::add_body(const Body& body) {
    const auto id = static_cast<BodyId>(bodies_.size());
    bodies_.push_back(body);
    wake(bodies_.back());  // new bodies start awake
    sleep_group_.push_back(0);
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

// Work per chunk for the per-body loops, once there are enough bodies to go parallel.
constexpr std::size_t kBodyGrain = 1024;

}  // namespace

void World::step(Real dt) {
    ThreadPool* const threads = pool();

    // --- 1. Forces change velocities (static bodies never move) ---
    // Every body is independent here, so the loop splits across threads with no locking.
    parallel_for_if(threads, bodies_.size(), settings_.parallel.bodies, kBodyGrain,
                    [&](std::size_t begin, std::size_t end) {
                        for (std::size_t i = begin; i < end; ++i) {
                            Body& b = bodies_[i];
                            if (b.inverse_mass <= Real(0) || !b.awake) {
                                continue;  // static, or asleep: skipped entirely
                            }
                            // a = gravity + F/m  (gravity is already an acceleration, so no mass
                            // needed).
                            b.velocity += (settings_.gravity + b.force * b.inverse_mass) * dt;
                            integrate_angular_velocity(b, dt);
                        }
                    });

    // --- 2. Find contacts at the current positions ---
    detect_contacts();

    // --- 3. Fix the velocities so contacts are respected ---
    solve_contacts(bodies_, contacts_, dt, settings_.solver, solver_workspace_, threads,
                   settings_.parallel);

    // --- 4. Move: semi-implicit Euler uses the NEW (solved) velocities ---
    parallel_for_if(threads, bodies_.size(), settings_.parallel.bodies, kBodyGrain,
                    [&](std::size_t begin, std::size_t end) {
                        for (std::size_t i = begin; i < end; ++i) {
                            Body& b = bodies_[i];
                            if (b.inverse_mass <= Real(0) || !b.awake) {
                                continue;
                            }
                            b.position += b.velocity * dt;
                            integrate_orientation(b, dt);

                            // Forces and torques only last one step: clear them so callers re-apply
                            // each frame.
                            b.force = {};
                            b.torque = {};
                        }
                    });

    // --- 5. Put islands that have been still long enough to sleep ---
    update_sleep(dt);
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

namespace {

/// Union-find root (same as in solver.cpp): the island a body belongs to this step.
std::uint32_t island_root(std::vector<std::uint32_t>& parent, std::uint32_t i) noexcept {
    while (parent[i] != i) {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    return i;
}

constexpr std::uint32_t kNoGroup = 0xFFFFFFFF;

}  // namespace

void World::wake_all() noexcept {
    for (Body& b : bodies_) {
        wake(b);
    }
}

void World::update_sleep(Real dt) {
    const Settings::Sleep& s = settings_.sleep;
    if (!s.enabled) {
        wake_all();  // switching sleeping off must not leave bodies frozen
        return;
    }
    // The solver just grouped the bodies into islands (union-find over contacts between
    // dynamic bodies); its parent[] array is still in the workspace, so reuse it.
    std::vector<std::uint32_t>& parent = solver_workspace_.parent;
    const std::size_t n = bodies_.size();
    if (parent.size() != n) {
        return;  // no solve ran this step
    }
    const Real lin2 = s.linear_threshold * s.linear_threshold;
    const Real ang2 = s.angular_threshold * s.angular_threshold;

    // 1. Each awake body updates its "still for how long" timer. An island may only sleep
    //    when its LEAST rested body is ready, so track the minimum per island.
    island_min_sleep_.assign(n, std::numeric_limits<Real>::max());
    for (std::uint32_t i = 0; i < n; ++i) {
        Body& b = bodies_[i];
        if (b.inverse_mass <= Real(0) || !b.awake) continue;
        const bool still =
            length_squared(b.velocity) < lin2 && length_squared(b.angular_velocity) < ang2;
        b.sleep_time = still ? b.sleep_time + dt : Real(0);
        Real& m = island_min_sleep_[island_root(parent, i)];
        m = std::min(m, b.sleep_time);
    }

    // 2. Put ready islands to sleep, giving each a fresh group id.
    group_of_root_.assign(n, kNoGroup);
    for (std::uint32_t i = 0; i < n; ++i) {
        Body& b = bodies_[i];
        if (b.inverse_mass <= Real(0) || !b.awake) continue;
        const std::uint32_t root = island_root(parent, i);
        if (island_min_sleep_[root] < s.time_to_sleep) continue;
        if (group_of_root_[root] == kNoGroup) group_of_root_[root] = next_sleep_group_++;
        b.awake = false;
        b.velocity = {};  // a sleeper is exactly still, so waking starts from rest
        b.angular_velocity = {};
        sleep_group_[i] = group_of_root_[root];
    }
}

bool World::wake_touched_sleepers() {
    groups_to_wake_.clear();
    for (const auto [i, j] : pairs_) {
        const Body& a = bodies_[i];
        const Body& b = bodies_[j];
        const bool a_dyn = a.inverse_mass > Real(0);
        const bool b_dyn = b.inverse_mass > Real(0);
        if (a_dyn && b_dyn && a.awake != b.awake) {
            groups_to_wake_.push_back(sleep_group_[a.awake ? j : i]);
        }
    }
    if (groups_to_wake_.empty()) return false;

    // Rare event, so a simple O(n) pass is fine: wake every body in any listed group.
    std::ranges::sort(groups_to_wake_);
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        Body& b = bodies_[i];
        if (!b.awake && std::ranges::binary_search(groups_to_wake_, sleep_group_[i])) {
            wake(b);
        }
    }
    return true;
}

void World::detect_contacts() {
    contacts_.clear();

    // Bounding boxes ONCE per body, up front: O(n) work. The old version called aabb_of
    // inside the pair loop, rebuilding each box's rotation matrix for every pair it was in,
    // i.e. n^2 times. Profiling showed that was most of the step time at 2048 bodies.
    ThreadPool* const threads = pool();
    aabbs_.resize(bodies_.size());
    parallel_for_if(threads, bodies_.size(), settings_.parallel.bodies, kBodyGrain,
                    [&](std::size_t begin, std::size_t end) {
                        for (std::size_t i = begin; i < end; ++i) {
                            aabbs_[i] = aabb_of(bodies_[i]);
                        }
                    });

    // Broad phase: only pairs whose boxes overlap, sorted by (a, b) so the contact order
    // matches the old all-pairs loop exactly.
    broad_phase_.find_pairs(aabbs_, bodies_, pairs_);

    // Sleeping: anything awake whose box overlaps a sleeper wakes the sleeper's whole group
    // (before the exact tests, so the woken bodies get their contacts THIS step). Then drop
    // every pair with no awake dynamic body: sleeper-sleeper and sleeper-static pairs are
    // what sleeping saves us from testing.
    while (wake_touched_sleepers()) {
        // repeat: a woken group may overlap another sleeping group
    }
    const auto active = [this](BodyId id) {
        return bodies_[id].inverse_mass > Real(0) && bodies_[id].awake;
    };
    std::erase_if(pairs_, [&](const BodyPair& p) { return !active(p.a) && !active(p.b); });

    // Narrow phase: the exact (expensive) shape test, only for those candidates. Each pair
    // writes into ITS OWN slot, so threads never touch the same memory; then one pass keeps
    // the hits in pair order. Same contacts, same order, whatever the thread count.
    narrow_results_.resize(pairs_.size());
    parallel_for_if(threads, pairs_.size(), settings_.parallel.pairs, 64,
                    [&](std::size_t begin, std::size_t end) {
                        for (std::size_t k = begin; k < end; ++k) {
                            const auto [i, j] =
                                pairs_[k];  // structured binding unpacks BodyPair{a, b}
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
