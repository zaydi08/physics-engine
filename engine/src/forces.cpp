#include "phys/forces.hpp"

#include <algorithm>

#include "phys/aabb.hpp"
#include "phys/inertia.hpp"
#include "phys/world.hpp"

namespace phys {

void apply_impulse_at_point(Body& body, const Vec3& impulse, const Vec3& world_point) noexcept {
    if (body.inverse_mass <= Real(0)) return;  // static bodies can't be pushed
    body.velocity += impulse * body.inverse_mass;
    // The inverse inertia is stored in the body's own frame; rotate it into world space.
    const Mat3 inverse_inertia_world = rotate_inertia(body.inverse_inertia, body.orientation);
    body.angular_velocity += inverse_inertia_world * cross(world_point - body.position, impulse);
    wake(body);
}

std::size_t explode(World& world, const Explosion& e) {
    if (e.radius <= Real(0)) return 0;
    std::size_t hit = 0;
    const auto count = static_cast<BodyId>(world.bodies().size());
    for (BodyId id = 0; id < count; ++id) {
        // Read-only checks first: mutable World::body() wakes the body, so only touch the
        // ones the blast actually reaches.
        const Body& candidate = world.bodies()[id];
        if (candidate.inverse_mass <= Real(0)) continue;

        // Nearest point of the body's bounding box to the blast: clamp the center into it.
        const AABB box = aabb_of(candidate);
        const Vec3 nearest{std::clamp(e.center.x, box.min.x, box.max.x),
                           std::clamp(e.center.y, box.min.y, box.max.y),
                           std::clamp(e.center.z, box.min.z, box.max.z)};
        const Real distance = length(nearest - e.center);
        if (distance >= e.radius) continue;

        // Push away from the blast. If the blast is inside the box, nearest == center gives
        // no direction, so use the direction to the body's center instead (or straight up).
        Vec3 away = candidate.position - e.center;
        if (distance > Real(1e-4)) away = nearest - e.center;
        Vec3 direction = length_squared(away) > Real(1e-8) ? normalized(away) : Vec3{0, 1, 0};
        direction = normalized(direction + Vec3{0, e.lift, 0});

        const Real falloff = (Real(1) - distance / e.radius) * (Real(1) - distance / e.radius);
        apply_impulse_at_point(world.body(id), direction * (e.impulse * falloff), nearest);
        ++hit;
    }
    return hit;
}

}  // namespace phys
