#pragma once

#include <optional>

#include "phys/body.hpp"
#include "phys/config.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

/// Where a ray first touches a body.
struct RayHit {
    BodyId body{};    ///< Filled in by World::raycast (raycast_body leaves it 0).
    Real distance{};  ///< Distance from the ray's origin to the hit point.
    Vec3 point{};     ///< The hit point, in world space.
    Vec3 normal{};    ///< Unit surface normal at the hit point, facing back toward the ray.
};

/// Casts the ray `origin + t * direction` (direction must be a unit vector) against one body
/// and returns the nearest hit with 0 <= t <= max_distance. A ray that STARTS inside a body
/// does not hit it, so the hit is always on the outside surface, which is what tools like
/// "click to place" and "grab" want.
///
/// Ray casting is how games answer "what is the player looking at / clicking on / shooting?".
[[nodiscard]] std::optional<RayHit> raycast_body(const Body& body, const Vec3& origin,
                                                 const Vec3& direction, Real max_distance);

}  // namespace phys
