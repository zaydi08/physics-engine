#include "phys/world.hpp"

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

void World::step(Real dt) {
    // --- 1. Forces change velocities (static bodies never move) ---
    for (Body& b : bodies_) {
        if (b.inverse_mass <= Real(0)) {
            continue;
        }
        // a = gravity + F/m  (gravity is already an acceleration, so no mass needed).
        b.velocity += (settings_.gravity + b.force * b.inverse_mass) * dt;
        integrate_angular_velocity(b, dt);
    }

    // --- 2. Find contacts at the current positions ---
    detect_contacts();

    // --- 3. Fix the velocities so contacts are respected ---
    solve_contacts(bodies_, contacts_, dt, settings_.solver);

    // --- 4. Move: semi-implicit Euler uses the NEW (solved) velocities ---
    for (Body& b : bodies_) {
        if (b.inverse_mass <= Real(0)) {
            continue;
        }
        b.position += b.velocity * dt;
        integrate_orientation(b, dt);

        // Forces and torques only last one step: clear them so callers re-apply each frame.
        b.force = {};
        b.torque = {};
    }
}

void World::detect_contacts() {
    contacts_.clear();
    const auto count = static_cast<BodyId>(bodies_.size());
    for (BodyId i = 0; i < count; ++i) {
        for (BodyId j = i + 1; j < count; ++j) {
            const Body& a = bodies_[i];
            const Body& b = bodies_[j];
            if (a.inverse_mass <= Real(0) && b.inverse_mass <= Real(0)) {
                continue;  // two static bodies never need to be resolved
            }
            // Cheap test first: if the bounding boxes don't even overlap, skip the real test.
            if (!overlaps(aabb_of(a), aabb_of(b))) {
                continue;
            }
            if (std::optional<Manifold> m = collide(a, b)) {
                m->a = i;
                m->b = j;
                contacts_.push_back(*m);
            }
        }
    }
}

}  // namespace phys
