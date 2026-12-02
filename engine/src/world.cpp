#include "phys/world.hpp"

#include <algorithm>

#include "phys/aabb.hpp"
#include "phys/collision.hpp"
#include "phys/dynamics.hpp"

namespace phys {

namespace {

/// How far below the body's position its LOWEST point reaches (a positive number).
/// Placeholder for ground contact until real collision detection exists (Milestone 3):
///   * a sphere reaches down by its radius
///   * a box reaches down to its lowest corner, which depends on how it is rotated
Real lowest_extent(const Body& b) {
    return std::visit(Overloaded{
                          [](const Sphere& s) { return s.radius; },
                          [&b](const Box& box) {
                              const Vec3& h = box.half_extents;
                              Real lowest = 0;
                              // Check all 8 corners: (+-hx, +-hy, +-hz), rotated into world space.
                              for (const Real sx : {-h.x, h.x}) {
                                  for (const Real sy : {-h.y, h.y}) {
                                      for (const Real sz : {-h.z, h.z}) {
                                          const Vec3 corner =
                                              rotate(b.orientation, Vec3{sx, sy, sz});
                                          lowest = std::max(lowest, -corner.y);
                                      }
                                  }
                              }
                              return lowest;
                          },
                      },
                      b.shape);
}

}  // namespace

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

        // --- Linear motion ---
        // Semi-implicit (symplectic) Euler: update velocity first, then position
        // using the *new* velocity. Far more stable than explicit Euler.
        // a = gravity + F/m  (gravity is already an acceleration, so no mass needed).
        b.velocity += (settings_.gravity + b.force * b.inverse_mass) * dt;
        b.position += b.velocity * dt;

        // --- Angular motion (your function #4) ---
        integrate_angular(b, dt);

        // Forces and torques only last one step: clear them so callers re-apply each frame.
        b.force = {};
        b.torque = {};

        // --- Placeholder ground collision (replaced in milestones 3-4) ---
        // Pushes the body up and bounces its linear velocity. It does NOT yet spin the body
        // on impact; that arrives with real contact handling.
        const Real penetration = settings_.ground_height + lowest_extent(b) - b.position.y;
        if (penetration > Real(0)) {
            b.position.y += penetration;
            if (b.velocity.y < Real(0)) {
                b.velocity.y = -b.velocity.y * b.restitution;
            }
        }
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
