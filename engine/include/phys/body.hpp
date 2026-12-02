#pragma once

#include <cstdint>

#include "phys/config.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

using BodyId = std::uint32_t;

/// A sphere with linear motion only. Placeholder for milestone 2, which adds
/// orientation (Quat), angular velocity, an inertia tensor, and real shapes.
struct Body {
    Vec3 position{};
    Vec3 velocity{};
    Real radius{Real(0.5)};
    Real inverse_mass{Real(1)};   ///< 0 means static (infinite mass, never moves).
    Real restitution{Real(0.5)};  ///< Bounciness: 0 = no bounce, 1 = perfectly elastic.
};

}  // namespace phys
