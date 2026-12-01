#pragma once

#include <cstdint>

#include "phys/math/vec3.hpp"

namespace phys {

using BodyId = std::uint32_t;

/// A sphere with linear motion only. Placeholder for milestone 2, which adds
/// orientation (quaternion), angular velocity, an inertia tensor, and real shapes.
struct Body {
    Vec3 position{};
    Vec3 velocity{};
    float radius{0.5f};
    float inverse_mass{1.0f};  ///< 0 means static (infinite mass, never moves).
    float restitution{0.5f};   ///< Bounciness: 0 = no bounce, 1 = perfectly elastic.
};

}  // namespace phys
