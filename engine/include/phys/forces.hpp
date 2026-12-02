#pragma once

#include <cstddef>

#include "phys/body.hpp"
#include "phys/config.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

class World;

/// An instant kick applied at a world-space point: changes velocity AND spin at once.
///
/// IMPULSE vs FORCE: a force acts over time (it is integrated over a step), an impulse is
/// the whole "push" delivered at once, in N*s (= kg*m/s). Collisions and explosions are so
/// short that an impulse models them best:
///     change in velocity = impulse / mass
///     change in spin     = I^-1 * (r x impulse)     (r = from the center to the point)
/// Hitting a body off-center (r not parallel to the impulse) makes it spin.
/// Also wakes the body if it was asleep.
void apply_impulse_at_point(Body& body, const Vec3& impulse, const Vec3& world_point) noexcept;

/// A blast that pushes every nearby dynamic body away from its center.
struct Explosion {
    Vec3 center{};
    /// Nothing farther than this from the blast (measured to the body's nearest surface)
    /// is affected.
    Real radius{Real(6)};
    /// Impulse delivered to a body touching the blast center, in N*s. It falls off as
    /// (1 - distance / radius)^2, so it fades smoothly to zero at the edge.
    Real impulse{Real(80)};
    /// Extra upward share of the push (0 = purely outward). Real blasts near the ground
    /// throw debris up because the ground reflects the pressure wave; this imitates that.
    Real lift{Real(0.3)};
};

/// Applies the explosion to every dynamic body in range and returns how many it hit.
/// Each body is pushed at the point of its bounding box nearest the blast, so a blast
/// beside or below an object also makes it tumble, as a real pressure wave would.
std::size_t explode(World& world, const Explosion& explosion);

}  // namespace phys
