#pragma once

#include <cstdint>

#include "phys/config.hpp"
#include "phys/inertia.hpp"
#include "phys/math/mat3.hpp"
#include "phys/math/quat.hpp"
#include "phys/math/vec3.hpp"
#include "phys/shape.hpp"

namespace phys {

using BodyId = std::uint32_t;

/// A rigid body: a shape with a position, an orientation, and motion.
///
/// Linear state (where it is, how it moves) and angular state (how it's turned, how it
/// spins) are parallel: position <-> orientation, velocity <-> angular_velocity,
/// force <-> torque, mass <-> inertia.
struct Body {
    // --- Linear state ---
    Vec3 position{};
    Vec3 velocity{};

    // --- Angular state ---
    Quat orientation{};       ///< Identity = unrotated. Always keep this length 1.
    Vec3 angular_velocity{};  ///< World space. Direction = spin axis; length = rad/second.

    // --- Per-step accumulators: cleared by World::step after being applied ---
    Vec3 force{};
    Vec3 torque{};

    // --- Shape and mass ---
    Shape shape{Sphere{}};
    Mat3 inertia{};               ///< Inertia tensor in BODY space (see inertia.hpp).
    Mat3 inverse_inertia{};       ///< Its inverse, cached because we need it every step.
    Real inverse_mass{Real(1)};   ///< 0 means static (infinite mass, never moves).
    Real restitution{Real(0.5)};  ///< Bounciness: 0 = no bounce, 1 = perfectly elastic.
    Real friction{Real(0.5)};     ///< Coulomb friction coefficient: 0 = ice, ~1 = rubber.

    /// Free for the application to use; the engine never reads it. Real engines provide the
    /// same hook (Box2D's userData, Jolt's SetUserData) so apps can link a body to their own
    /// data, e.g. a color, a game entity id, or a sound to play on impact.
    std::uint64_t user_data{0};

    // --- Sleeping (managed by World::step; see World::Settings::sleep) ---
    /// false = asleep: the body is at rest, so the world skips simulating it (no gravity, no
    /// collision tests against other sleepers or statics, no solving) until something wakes
    /// it. Static bodies ignore this.
    bool awake{true};
    /// How long (seconds) the body has been moving slower than the sleep thresholds.
    Real sleep_time{0};
};

/// Wakes a sleeping body and restarts its rest timer.
inline void wake(Body& b) noexcept {
    b.awake = true;
    b.sleep_time = 0;
}

/// WHY store INVERSE mass: the physics always divides by mass (a = F / m), and static
/// objects like floors need "infinite" mass. Storing 1/m means a floor is simply 0 instead
/// of a special case, and we skip a division every step.
///
/// Builds a body from a shape and a mass, filling in inertia and inverse inertia.
/// A mass <= 0 makes a static body.
[[nodiscard]] inline Body make_body(const Shape& shape, Real mass, const Vec3& position = {}) {
    Body b;
    b.shape = shape;
    b.position = position;
    if (mass > Real(0)) {
        b.inverse_mass = Real(1) / mass;
        b.inertia = compute_inertia(shape, mass);
        // inverse() returns std::optional (no inverse if the matrix is degenerate).
        // value_or supplies a fallback: all-zero matrix = "can't rotate", the safe choice.
        b.inverse_inertia = inverse(b.inertia).value_or(Mat3{{{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}});
    } else {
        b.inverse_mass = 0;
        b.inverse_inertia = Mat3{{{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}};
    }
    return b;
}

/// Pushes the body with a force through its center of mass: only changes its linear motion.
/// (All three apply_* functions wake the body: a pushed body must start moving again.)
inline void apply_force(Body& b, const Vec3& f) noexcept {
    b.force += f;
    wake(b);
}

/// Twists the body: only changes its spin. A force applied away from the center produces
/// BOTH a force and a torque (torque = offset x force, using cross()).
inline void apply_torque(Body& b, const Vec3& t) noexcept {
    b.torque += t;
    wake(b);
}

/// Applies a force at a world-space point: push + the twist that results from the offset.
inline void apply_force_at_point(Body& b, const Vec3& f, const Vec3& world_point) noexcept {
    b.force += f;
    b.torque += cross(world_point - b.position, f);
    wake(b);
}

}  // namespace phys
