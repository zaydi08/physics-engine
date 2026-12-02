#include "phys/solver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "phys/inertia.hpp"
#include "phys/math/mat3.hpp"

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

/// Everything precomputed for one contact point, so the inner loop only does cheap math.
struct ContactConstraint {
    std::size_t a{};
    std::size_t b{};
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
Real effective_mass(const Body& a, const Body& b, const Mat3& inv_ia, const Mat3& inv_ib,
                    const Vec3& ra, const Vec3& rb, const Vec3& dir) {
    const Vec3 ang_a = cross(inv_ia * cross(ra, dir), ra);
    const Vec3 ang_b = cross(inv_ib * cross(rb, dir), rb);
    const Real k = a.inverse_mass + b.inverse_mass + dot(ang_a + ang_b, dir);
    return k > Real(0) ? Real(1) / k : Real(0);
}

/// Velocity of B's contact point relative to A's contact point.
Vec3 relative_velocity(const Body& a, const Body& b, const Vec3& ra, const Vec3& rb) {
    return (b.velocity + cross(b.angular_velocity, rb)) -
           (a.velocity + cross(a.angular_velocity, ra));
}

/// Apply impulse `p` at the contact: +p to B, -p to A (Newton's third law).
void apply_impulse(Body& a, Body& b, const Mat3& inv_ia, const Mat3& inv_ib, const Vec3& ra,
                   const Vec3& rb, const Vec3& p) {
    a.velocity -= p * a.inverse_mass;
    a.angular_velocity -= inv_ia * cross(ra, p);
    b.velocity += p * b.inverse_mass;
    b.angular_velocity += inv_ib * cross(rb, p);
}

}  // namespace

void solve_contacts(std::span<Body> bodies, std::span<const Manifold> manifolds, Real dt,
                    const SolverSettings& settings) {
    // World-space inverse inertia for every body, computed once per step (a static body's
    // is all zeros, so it never spins).
    std::vector<Mat3> inv_inertia(bodies.size());
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        inv_inertia[i] = rotate_inertia(bodies[i].inverse_inertia, bodies[i].orientation);
    }

    // ---- 1. Prepare: turn every contact point into a constraint ----
    std::vector<ContactConstraint> constraints;
    constraints.reserve(manifolds.size() * 4);

    for (const Manifold& m : manifolds) {
        const Body& a = bodies[m.a];
        const Body& b = bodies[m.b];
        // Combined material properties. sqrt for friction (so a frictionless surface makes
        // the pair frictionless); max for restitution (a bouncy ball bounces off anything).
        const Real friction = std::sqrt(a.friction * b.friction);
        const Real restitution = std::max(a.restitution, b.restitution);

        for (const Contact& contact : m.points()) {
            ContactConstraint c;
            c.a = m.a;
            c.b = m.b;
            c.normal = m.normal;
            tangent_basis(m.normal, c.tangent1, c.tangent2);
            c.ra = contact.point - a.position;
            c.rb = contact.point - b.position;
            c.friction = friction;

            const Mat3& ia = inv_inertia[c.a];
            const Mat3& ib = inv_inertia[c.b];
            c.normal_mass = effective_mass(a, b, ia, ib, c.ra, c.rb, c.normal);
            c.tangent_mass1 = effective_mass(a, b, ia, ib, c.ra, c.rb, c.tangent1);
            c.tangent_mass2 = effective_mass(a, b, ia, ib, c.ra, c.rb, c.tangent2);

            // Target separating speed. Restitution: if they hit fast enough, aim to leave
            // at e times the approach speed. Baumgarte: aim to remove a fraction of the
            // overlap (beyond the slop) this step. Use whichever is larger. Adding them
            // would let a bouncing body pick up extra energy from its overlap.
            const Real approach = dot(relative_velocity(a, b, c.ra, c.rb), c.normal);
            const Real bounce =
                approach < -settings.restitution_threshold ? -restitution * approach : Real(0);
            const Real push_out =
                settings.baumgarte / dt * std::max(contact.depth - settings.slop, Real(0));
            c.target_speed = std::max(bounce, push_out);

            constraints.push_back(c);
        }
    }

    // ---- 2. Iterate: sweep over all constraints several times ----
    for (int iteration = 0; iteration < settings.iterations; ++iteration) {
        for (ContactConstraint& c : constraints) {
            Body& a = bodies[c.a];
            Body& b = bodies[c.b];
            const Mat3& ia = inv_inertia[c.a];
            const Mat3& ib = inv_inertia[c.b];

            // Friction first, then the normal: the normal constraint (no sinking) matters
            // most, so it gets the last word in each pass.
            const Real max_friction = c.friction * c.normal_impulse;
            const auto solve_friction = [&](const Vec3& t, Real mass, Real& total) {
                const Real speed = dot(relative_velocity(a, b, c.ra, c.rb), t);
                const Real old_total = total;
                // Kick that would stop all sliding along t, then clamp the running total
                // to the Coulomb limit.
                total = std::clamp(old_total - speed * mass, -max_friction, max_friction);
                apply_impulse(a, b, ia, ib, c.ra, c.rb, t * (total - old_total));
            };
            solve_friction(c.tangent1, c.tangent_mass1, c.tangent_impulse1);
            solve_friction(c.tangent2, c.tangent_mass2, c.tangent_impulse2);

            // Normal: kick so the separating speed reaches target_speed, but the running
            // total may never go negative (contacts push, they never pull).
            const Real speed = dot(relative_velocity(a, b, c.ra, c.rb), c.normal);
            const Real old_total = c.normal_impulse;
            c.normal_impulse =
                std::max(old_total + (c.target_speed - speed) * c.normal_mass, Real(0));
            apply_impulse(a, b, ia, ib, c.ra, c.rb, c.normal * (c.normal_impulse - old_total));
        }
    }
}

}  // namespace phys
