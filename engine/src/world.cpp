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
    aabbs_.emplace_back();
    aabb_dirty_.push_back(1);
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
        aabb_dirty_[i] = 1;  // it moved after its box was last computed: refresh it once
    }
}

void World::wake_listed_groups() {
    if (groups_to_wake_.empty()) return;
    // Rare event, so a simple O(n) pass is fine: wake every body in any listed group.
    std::ranges::sort(groups_to_wake_);
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        Body& b = bodies_[i];
        if (!b.awake && std::ranges::binary_search(groups_to_wake_, sleep_group_[i])) {
            wake(b);
        }
    }
    groups_to_wake_.clear();
}

void World::wake_sleepers_overlapping(const AABB& box) {
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        const Body& b = bodies_[i];
        if (b.inverse_mass > Real(0) && !b.awake && overlaps(box, aabbs_[i])) {
            groups_to_wake_.push_back(sleep_group_[i]);
        }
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
    wake_listed_groups();
    return true;
}

void World::detect_contacts() {
    contacts_.clear();
    ThreadPool* const threads = pool();
    const std::size_t n = bodies_.size();

    // --- Bounding boxes: recompute only the ones that can have changed ---
    // A static body that was moved through body(id) is special: sleepers resting on it (or
    // that it was moved into) would never notice, since sleepers only wake when an AWAKE
    // body touches them. So wake whatever overlaps its old box, and its new box below.
    bool inactive_moved = false;
    groups_to_wake_.clear();
    for (std::size_t i = 0; i < n; ++i) {
        if (aabb_dirty_[i] != 0 && bodies_[i].inverse_mass <= Real(0)) {
            wake_sleepers_overlapping(aabbs_[i]);  // old box (zero-size if new: harmless)
            inactive_moved = true;
        }
    }
    // WHY std::vector<std::uint8_t> and not std::vector<bool>: vector<bool> packs 8 flags
    // into each byte, so two threads writing neighbouring flags would write the SAME byte,
    // a data race. Separate bytes are safe to write from different threads.
    parallel_for_if(threads, n, settings_.parallel.bodies, kBodyGrain,
                    [&](std::size_t begin, std::size_t end) {
                        for (std::size_t i = begin; i < end; ++i) {
                            const Body& b = bodies_[i];
                            if (aabb_dirty_[i] != 0 || (b.inverse_mass > Real(0) && b.awake)) {
                                aabbs_[i] = aabb_of(b);
                            }
                        }
                    });
    for (std::size_t i = 0; i < n; ++i) {
        if (aabb_dirty_[i] != 0 && bodies_[i].inverse_mass <= Real(0)) {
            wake_sleepers_overlapping(aabbs_[i]);  // new box
        }
    }
    wake_listed_groups();
    std::ranges::fill(aabb_dirty_, std::uint8_t{0});

    // --- Broad phase (+ waking) ---
    // Anything awake whose box overlaps a sleeper wakes the sleeper's whole group BEFORE the
    // exact tests, so the woken bodies get their contacts this step. A woken group may
    // overlap more sleepers, so repeat until nothing new wakes (usually 0 or 1 extra pass).
    for (;;) {
        active_.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            active_[i] = bodies_[i].inverse_mass > Real(0) && bodies_[i].awake ? 1 : 0;
        }
        broad_phase_.find_pairs(aabbs_, active_, inactive_moved, pairs_);
        inactive_moved = false;
        if (!wake_touched_sleepers()) break;
    }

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
