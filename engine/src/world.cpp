#include "phys/world.hpp"

namespace phys {

BodyId World::add_body(const Body& body) {
    const auto id = static_cast<BodyId>(bodies_.size());
    bodies_.push_back(body);
    return id;
}

void World::step(Real dt) {
    for (Body& b : bodies_) {
        if (b.inverse_mass <= Real(0)) {
            continue;  // static body
        }

        // Semi-implicit (symplectic) Euler: update velocity first, then position
        // using the *new* velocity. Far more stable than explicit Euler.
        b.velocity += settings_.gravity * dt;
        b.position += b.velocity * dt;

        // Placeholder collision: an infinite ground plane. Replaced in milestones 3-4
        // by real narrow-phase collision detection and an impulse solver.
        const Real penetration = settings_.ground_height + b.radius - b.position.y;
        if (penetration > Real(0)) {
            b.position.y += penetration;
            if (b.velocity.y < Real(0)) {
                b.velocity.y = -b.velocity.y * b.restitution;
            }
        }
    }
}

}  // namespace phys
