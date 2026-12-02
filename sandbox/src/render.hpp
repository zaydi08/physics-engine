#pragma once

// Drawing helpers. The engine knows nothing about rendering; all raylib drawing lives here.

#include <raylib.h>

#include "phys/world.hpp"
#include "scene.hpp"

namespace sandbox {

// raylib always works in float, so conversions are explicit (no-ops when Real is float).
[[nodiscard]] inline Vector3 to_raylib(const phys::Vec3& v) {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}
[[nodiscard]] inline phys::Vec3 to_phys(const Vector3& v) {
    return {static_cast<phys::Real>(v.x), static_cast<phys::Real>(v.y),
            static_cast<phys::Real>(v.z)};
}

/// A body at its position and orientation, in its stored color.
void draw_body(const phys::Body& body);

/// A see-through preview of what the spawn settings would create at `position`.
void draw_ghost(const SpawnSettings& settings, const phys::Vec3& position);

/// A 3D arrow from `from` to `to`.
void draw_arrow(const phys::Vec3& from, const phys::Vec3& to, Color color);

/// Every contact point as a red dot with a line along its normal.
void draw_contacts(const phys::World& world);

}  // namespace sandbox
