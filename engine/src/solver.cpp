#include "phys/solver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "phys/inertia.hpp"
#include "phys/math/mat3.hpp"
#include "phys/math/quat.hpp"
#include "phys/thread_pool.hpp"

namespace phys {

// ============================================================================
//  THE IDEA: sequential impulses.
//
//  An IMPULSE is an instant kick: it changes velocity immediately (impulse = mass * change
//  in velocity). For every contact point we ask "what kick, applied equally and oppositely
//  to the two bodies at that point, makes them stop moving into each other?" We apply it,
//  then move on to the next contact. Fixing one contact disturbs its neighbours (a box in a
//  stack touches the box above AND below), so we sweep over all contacts several times;
//  each sweep gets closer to an answer that satisfies all of them at once.
//
//  For one contact we track the velocity of the two touching POINTS, not the bodies'
//  centers. A point on a spinning body moves faster than its center:
//        velocity of point = v + omega x r          (r = from the center to the point)
//
//  Three kinds of impulse per contact point:
//    * NORMAL   along the contact normal. Can only PUSH (never pull bodies together), so
//               its running total is clamped to be >= 0.
//    * FRICTION along two directions in the contact plane. Coulomb's law: friction can be
//               at most mu times the normal force, so it is clamped to [-mu*N, +mu*N].
//    * bias     the normal impulse aims for a small separating speed instead of 0, to
//               (1) bounce (restitution) and (2) push out any overlap (Baumgarte).
// ============================================================================

namespace {

using detail::CachedImpulse;
using detail::ContactConstraint;
using detail::SolverBody;

#ifndef PHYS_DOUBLE_PRECISION
static_assert(sizeof(SolverBody) == 64, "SolverBody should fill exactly one cache line");
#endif

/// Two unit vectors perpendicular to `n` and to each other. Any such pair works for
/// friction; this picks one that is numerically safe whichever way `n` points.
void tangent_basis(const Vec3& n, Vec3& t1, Vec3& t2) {
    // Cross n with whichever world axis is least parallel to it, to avoid a near-zero vector.
    t1 = std::abs(n.x) >= Real(0.57735) ? normalized(Vec3{n.y, -n.x, 0})
                                        : normalized(Vec3{0, n.z, -n.y});
    t2 = cross(n, t1);
}

/// 1 / (how much the relative speed along `dir` changes per unit impulse along `dir`).
///
///   k = 1/mA + 1/mB + dir . [ (IA^-1 (rA x dir)) x rA ] + dir . [ (IB^-1 (rB x dir)) x rB ]
///
/// The first two terms are "pushing the bodies"; the last two are "spinning them": an
/// impulse away from the center also turns the body, which uses up some of the kick.
Real effective_mass(const SolverBody& a, const SolverBody& b, const Vec3& ra, const Vec3& rb,
                    const Vec3& dir) noexcept {
    const Vec3 ang_a = cross(a.inverse_inertia_world * cross(ra, dir), ra);
    const Vec3 ang_b = cross(b.inverse_inertia_world * cross(rb, dir), rb);
    const Real k = a.inverse_mass + b.inverse_mass + dot(ang_a + ang_b, dir);
    return k > Real(0) ? Real(1) / k : Real(0);
}

/// Velocity of B's contact point relative to A's contact point.
Vec3 relative_velocity(const SolverBody& a, const SolverBody& b, const Vec3& ra,
                       const Vec3& rb) noexcept {
    return (b.velocity + cross(b.angular_velocity, rb)) -
           (a.velocity + cross(a.angular_velocity, ra));
}

/// Apply impulse `p` at the contact: +p to B, -p to A (Newton's third law).
///
/// PERFORMANCE: a static body (inverse_mass 0, inverse inertia all zeros) would only ever
/// receive "+= 0", so we skip writing to it. That matters more than it looks: in a scene
/// where hundreds of boxes rest on ONE floor, every constraint would otherwise store into
/// the floor's velocity, and the next constraint must wait for that store before it can read
/// it back. Skipping the useless write breaks that chain, so the CPU can overlap work from
/// consecutive constraints instead of doing them strictly one after another.
void apply_impulse(SolverBody& a, SolverBody& b, const Vec3& ra, const Vec3& rb,
                   const Vec3& p) noexcept {
    if (a.inverse_mass > Real(0)) {
        a.velocity -= p * a.inverse_mass;
        a.angular_velocity -= a.inverse_inertia_world * cross(ra, p);
    }
    if (b.inverse_mass > Real(0)) {
        b.velocity += p * b.inverse_mass;
        b.angular_velocity += b.inverse_inertia_world * cross(rb, p);
    }
}

/// How far (metres, in body A's frame) a contact may drift between steps and still count as
/// "the same contact" for warm starting.
constexpr Real kMatchDistance = Real(0.02);

constexpr std::uint64_t pair_key(BodyId a, BodyId b) noexcept {
    return (std::uint64_t{a} << 32) | std::uint64_t{b};
}

/// Last step's entry for this pair closest to `local_point`, or nullptr if none is close.
const CachedImpulse* find_cached(std::span<const CachedImpulse> same_pair,
                                 const Vec3& local_point) noexcept {
    const CachedImpulse* best = nullptr;
    Real best_d2 = kMatchDistance * kMatchDistance;
    for (const CachedImpulse& e : same_pair) {
        const Real d2 = length_squared(e.local_point - local_point);
        if (d2 < best_d2) {
            best_d2 = d2;
            best = &e;
        }
    }
    return best;
}

/// One constraint's friction + normal update (one Gauss-Seidel step for one contact point).
///
/// Returns true if any of its three impulses changed by more than `tolerance` expressed as
/// a VELOCITY change (m/s). An impulse change dP alters the contact's relative speed by
/// dP / mass, so "|dP| > tolerance * mass" asks that without a division. Comparing speeds
/// instead of raw impulses keeps one tolerance meaningful for a pebble and a crate alike.
bool solve_constraint(ContactConstraint& c, SolverBody& a, SolverBody& b, Real tolerance) noexcept {
    bool changed = false;
    // Friction first, then the normal: the normal constraint (no sinking) matters most, so it
    // gets the last word in each pass.
    const Real max_friction = c.friction * c.normal_impulse;
    const auto solve_friction = [&](const Vec3& t, Real mass, Real& total) {
        const Real speed = dot(relative_velocity(a, b, c.ra, c.rb), t);
        const Real old_total = total;
        // Kick that would stop all sliding along t, then clamp the running total to the
        // Coulomb limit.
        total = std::clamp(old_total - speed * mass, -max_friction, max_friction);
        const Real delta = total - old_total;
        changed = changed || std::abs(delta) > tolerance * mass;
        apply_impulse(a, b, c.ra, c.rb, t * delta);
    };
    solve_friction(c.tangent1, c.tangent_mass1, c.tangent_impulse1);
    solve_friction(c.tangent2, c.tangent_mass2, c.tangent_impulse2);

    // Normal: kick so the separating speed reaches target_speed, but the running total may
    // never go negative (contacts push, they never pull).
    const Real speed = dot(relative_velocity(a, b, c.ra, c.rb), c.normal);
    const Real old_total = c.normal_impulse;
    c.normal_impulse = std::max(old_total + (c.target_speed - speed) * c.normal_mass, Real(0));
    const Real delta = c.normal_impulse - old_total;
    changed = changed || std::abs(delta) > tolerance * c.normal_mass;
    apply_impulse(a, b, c.ra, c.rb, c.normal * delta);
    return changed;
}

/// Union-find ("disjoint set") root of body i, with path halving: every lookup also makes
/// the path shorter, so repeated lookups are nearly O(1).
std::uint32_t find_root(std::vector<std::uint32_t>& parent, std::uint32_t i) noexcept {
    while (parent[i] != i) {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    return i;
}

}  // namespace

// ============================================================================
//  ISLANDS: why the solver can run on several threads and still give the SAME answer.
//
//  Sequential impulses must run in order: each contact sees the velocities left by the one
//  before it. Two threads updating the same body at once would be a data race (and
//  nondeterministic). But a pile of boxes on the left of the floor and a pile on the right
//  share NO dynamic body; static bodies are never written, so they don't link anything.
//  Each such group, an ISLAND, can be solved on its own thread. Inside an island the
//  contacts stay in their original order, so every body receives exactly the same impulses
//  in exactly the same order as in the single-threaded version: identical results,
//  regardless of the thread count.
//
//  Islands are found with union-find: start with every body alone, and for every contact
//  between two dynamic bodies, merge their groups.
// ============================================================================

void solve_contacts(std::span<Body> bodies, std::span<const Manifold> manifolds, Real dt,
                    const SolverSettings& settings, SolverWorkspace& workspace, ThreadPool* pool,
                    const ParallelThresholds& parallel) {
    constexpr std::size_t kBodyGrain = 1024;
    constexpr std::size_t kManifoldGrain = 64;

    // ---- 0. Gather: copy the hot fields of every body into the compact array ----
    // World-space inverse inertia is computed once per step here (a static body's is all
    // zeros, so it never spins).
    std::vector<SolverBody>& sb = workspace.bodies;
    sb.resize(bodies.size());
    parallel_for_if(pool, bodies.size(), parallel.bodies, kBodyGrain,
                    [&](std::size_t begin, std::size_t end) {
                        for (std::size_t i = begin; i < end; ++i) {
                            const Body& body = bodies[i];
                            sb[i].velocity = body.velocity;
                            sb[i].angular_velocity = body.angular_velocity;
                            sb[i].inverse_mass = body.inverse_mass;
                            sb[i].inverse_inertia_world =
                                rotate_inertia(body.inverse_inertia, body.orientation);
                        }
                    });

    // ---- 1. Prepare: turn every contact point into a constraint ----
    // Each manifold writes its points into its own slots [offset, offset + count), found
    // with a prefix sum, so manifolds can be prepared in parallel without any locking.
    std::vector<std::uint32_t>& offset = workspace.manifold_offset;
    offset.resize(manifolds.size() + 1);
    offset[0] = 0;
    for (std::size_t m = 0; m < manifolds.size(); ++m) {
        offset[m + 1] = offset[m] + static_cast<std::uint32_t>(manifolds[m].count);
    }
    const std::size_t constraint_count = offset.back();

    std::vector<ContactConstraint>& constraints = workspace.constraints;
    std::vector<CachedImpulse>& next_cache = workspace.next_cache;
    // resize keeps the capacity, so no reallocation once warm. Every slot is overwritten below.
    constraints.resize(constraint_count);
    next_cache.resize(constraint_count);
    const std::span<const CachedImpulse> cache =
        settings.warm_starting ? std::span<const CachedImpulse>{workspace.cache}
                               : std::span<const CachedImpulse>{};

    const auto by_key = [](const CachedImpulse& e) { return e.pair_key; };

    parallel_for_if(
        pool, manifolds.size(), parallel.contacts / 4, kManifoldGrain,
        [&](std::size_t begin, std::size_t end) {
            for (std::size_t mi = begin; mi < end; ++mi) {
                const Manifold& m = manifolds[mi];
                const Body& a = bodies[m.a];
                const Body& b = bodies[m.b];
                const SolverBody& sa = sb[m.a];
                const SolverBody& sbb = sb[m.b];
                // Combined material properties. sqrt for friction (so a frictionless surface
                // makes the pair frictionless); max for restitution (a bouncy ball bounces off
                // anything).
                const Real friction = std::sqrt(a.friction * b.friction);
                const Real restitution = std::max(a.restitution, b.restitution);

                // Last step's entries for this pair: binary search in the sorted cache.
                const std::uint64_t key = pair_key(m.a, m.b);
                const auto [first, last] = std::ranges::equal_range(cache, key, {}, by_key);
                const std::span<const CachedImpulse> same_pair{first, last};
                const Quat to_local_a = conjugate(a.orientation);  // rotates world -> A's frame

                // The tangent basis depends only on the normal, which every point shares.
                Vec3 t1;
                Vec3 t2;
                tangent_basis(m.normal, t1, t2);

                std::size_t slot = offset[mi];
                for (const Contact& contact : m.points()) {
                    ContactConstraint& c = constraints[slot];
                    c = ContactConstraint{};  // reset the slot (it holds last step's data)
                    c.a = m.a;
                    c.b = m.b;
                    c.normal = m.normal;
                    c.tangent1 = t1;
                    c.tangent2 = t2;
                    c.ra = contact.point - a.position;
                    c.rb = contact.point - b.position;
                    c.friction = friction;

                    c.normal_mass = effective_mass(sa, sbb, c.ra, c.rb, c.normal);
                    c.tangent_mass1 = effective_mass(sa, sbb, c.ra, c.rb, c.tangent1);
                    c.tangent_mass2 = effective_mass(sa, sbb, c.ra, c.rb, c.tangent2);

                    // Target separating speed. Restitution: if they hit fast enough, aim to
                    // leave at e times the approach speed. Baumgarte: aim to remove a fraction
                    // of the overlap (beyond the slop) this step. Use whichever is larger.
                    // Adding them would let a bouncing body pick up extra energy from its overlap.
                    const Real approach = dot(relative_velocity(sa, sbb, c.ra, c.rb), c.normal);
                    const Real bounce = approach < -settings.restitution_threshold
                                            ? -restitution * approach
                                            : Real(0);
                    const Real push_out =
                        settings.baumgarte / dt * std::max(contact.depth - settings.slop, Real(0));
                    c.target_speed = std::max(bounce, push_out);

                    // Warm start: reuse last step's impulse for the matching point, if any.
                    const Vec3 local = rotate(to_local_a, c.ra);
                    if (const CachedImpulse* old = find_cached(same_pair, local)) {
                        c.normal_impulse = old->normal_impulse;
                        // Re-express last step's friction in this step's tangent directions,
                        // and respect this step's Coulomb limit.
                        const Real limit = c.friction * c.normal_impulse;
                        c.tangent_impulse1 =
                            std::clamp(dot(old->friction_impulse, t1), -limit, limit);
                        c.tangent_impulse2 =
                            std::clamp(dot(old->friction_impulse, t2), -limit, limit);
                    }
                    next_cache[slot] = CachedImpulse{key, local, 0, {}};
                    ++slot;
                }
            }
        });

    // ---- 2. Islands (union-find over contacts between two DYNAMIC bodies) ----
    std::vector<std::uint32_t>& parent = workspace.parent;
    parent.resize(bodies.size());
    for (std::uint32_t i = 0; i < parent.size(); ++i) parent[i] = i;
    for (const Manifold& m : manifolds) {
        if (sb[m.a].inverse_mass > Real(0) && sb[m.b].inverse_mass > Real(0)) {
            parent[find_root(parent, m.a)] = find_root(parent, m.b);
        }
    }

    // Number the islands 0, 1, 2... in order of first appearance, then COUNTING SORT the
    // constraints by island: one pass counts, a prefix sum gives each island's start, a
    // second pass places them. O(n), and stable (each island keeps the original order),
    // which is what makes the result identical to the single-threaded solve.
    constexpr std::uint32_t kNone = 0xFFFFFFFF;
    std::vector<std::uint32_t>& island_of_root = workspace.island_of_root;
    island_of_root.assign(bodies.size(), kNone);
    std::vector<std::uint32_t>& island_start = workspace.island_start;
    island_start.clear();
    std::vector<std::uint32_t>& constraint_island = workspace.constraint_island;
    constraint_island.resize(constraint_count);
    for (std::size_t mi = 0; mi < manifolds.size(); ++mi) {
        const Manifold& m = manifolds[mi];
        // Any dynamic body of the pair identifies the island (static ones belong to none).
        const BodyId dyn = sb[m.a].inverse_mass > Real(0) ? m.a : m.b;
        const std::uint32_t root = find_root(parent, dyn);
        if (island_of_root[root] == kNone) {
            island_of_root[root] = static_cast<std::uint32_t>(island_start.size());
            island_start.push_back(0);  // used as a counter for now
        }
        const std::uint32_t island = island_of_root[root];
        island_start[island] += static_cast<std::uint32_t>(m.count);
        for (std::uint32_t k = offset[mi]; k < offset[mi + 1]; ++k) constraint_island[k] = island;
    }
    // Counts -> start positions (exclusive prefix sum), plus one end marker.
    std::uint32_t running = 0;
    for (std::uint32_t& s : island_start) {
        const std::uint32_t count = s;
        s = running;
        running += count;
    }
    island_start.push_back(running);

    std::vector<std::uint32_t>& order = workspace.island_order;
    order.resize(constraint_count);
    {
        std::vector<std::uint32_t>& fill = workspace.island_fill;
        fill.assign(island_start.begin(), island_start.end() - 1);
        for (std::uint32_t k = 0; k < constraint_count; ++k) {
            order[fill[constraint_island[k]]++] = k;
        }
    }

    // ---- 3. Solve every island: warm start, then iterate (islands run in parallel) ----
    const std::size_t island_count = island_start.size() - 1;
    // Go parallel only with enough contacts in total; the islands themselves can be tiny.
    ThreadPool* const island_pool = constraint_count >= parallel.contacts ? pool : nullptr;
    parallel_for_if(island_pool, island_count, 2, 8, [&](std::size_t begin, std::size_t end) {
        for (std::size_t isl = begin; isl < end; ++isl) {
            const std::span<const std::uint32_t> ids{order.data() + island_start[isl],
                                                     order.data() + island_start[isl + 1]};
            // Apply the warm-start impulses once, before iterating.
            for (const std::uint32_t k : ids) {
                const ContactConstraint& c = constraints[k];
                const Vec3 p = c.normal * c.normal_impulse + c.tangent1 * c.tangent_impulse1 +
                               c.tangent2 * c.tangent_impulse2;
                apply_impulse(sb[c.a], sb[c.b], c.ra, c.rb, p);
            }
            for (int iteration = 0; iteration < settings.iterations; ++iteration) {
                bool changed = false;
                for (const std::uint32_t k : ids) {
                    ContactConstraint& c = constraints[k];
                    // Not `changed = changed || solve(...)`: || would SKIP the solve once
                    // changed is true (short-circuit evaluation). Every contact must run.
                    changed |=
                        solve_constraint(c, sb[c.a], sb[c.b], settings.convergence_tolerance);
                }
                // EARLY OUT: a whole pass where no contact's impulse moved any velocity by
                // more than the tolerance means another pass would change ~nothing.
                if (!changed) {
                    break;
                }
            }
        }
    });

    // ---- 4. Remember this step's impulses for the next step's warm start ----
    for (std::size_t i = 0; i < constraint_count; ++i) {
        const ContactConstraint& c = constraints[i];
        next_cache[i].normal_impulse = c.normal_impulse;
        next_cache[i].friction_impulse =
            c.tangent1 * c.tangent_impulse1 + c.tangent2 * c.tangent_impulse2;
    }
    // World's manifolds already arrive sorted by pair, so this is usually a cheap check.
    if (!std::ranges::is_sorted(next_cache, {}, by_key)) {
        std::ranges::stable_sort(next_cache, {}, by_key);
    }
    std::swap(workspace.cache, next_cache);  // O(1): swaps the vectors' internal pointers

    // ---- 5. Scatter: write the solved velocities back (static bodies never changed) ----
    parallel_for_if(pool, bodies.size(), parallel.bodies, kBodyGrain,
                    [&](std::size_t begin, std::size_t end) {
                        for (std::size_t i = begin; i < end; ++i) {
                            if (sb[i].inverse_mass > Real(0)) {
                                bodies[i].velocity = sb[i].velocity;
                                bodies[i].angular_velocity = sb[i].angular_velocity;
                            }
                        }
                    });
}

void solve_contacts(std::span<Body> bodies, std::span<const Manifold> manifolds, Real dt,
                    const SolverSettings& settings) {
    SolverWorkspace workspace;
    solve_contacts(bodies, manifolds, dt, settings, workspace, nullptr);
}

}  // namespace phys
