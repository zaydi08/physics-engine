#include <cmath>
#include <numbers>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/dynamics.hpp"
#include "phys/world.hpp"

using Catch::Matchers::WithinAbs;
using phys::Real;
using phys::Vec3;

namespace {

constexpr Real kDt = Real(1) / 240;

Vec3 angular_momentum(const phys::Body& b) {
    return phys::rotate_inertia(b.inertia, b.orientation) * b.angular_velocity;
}

Real kinetic_energy(const phys::Body& b) {
    return Real(0.5) * dot(b.angular_velocity, angular_momentum(b));
}

}  // namespace

// ---------------------------------------------------------------------------
//  Runs now: with nothing implemented, a body just doesn't spin.
// ---------------------------------------------------------------------------

TEST_CASE("Bodies without spin or torque keep their orientation", "[dynamics]") {
    phys::World world{phys::World::Settings{.gravity = {}}};
    const phys::BodyId id = world.add_body(phys::make_body(phys::Box{{1, 2, 3}}, 4));
    for (int i = 0; i < 240; ++i) world.step(kDt);
    CHECK(world.body(id).orientation == phys::Quat::identity());
}

// ---------------------------------------------------------------------------
//  YOUR TESTS (#4): hidden by [.todo]. These also need #1-#3 to be done first.
// ---------------------------------------------------------------------------

TEST_CASE("#4a steady spin about a principal axis", "[dynamics][.todo]") {
    // Spinning about one of the box's own axes with no torque must stay perfectly steady,
    // and the orientation must turn at exactly that rate.
    phys::Body b = phys::make_body(phys::Box{{Real(0.5), 1, 2}}, 3);
    b.angular_velocity = {0, 0, 3};  // 3 rad/s about Z

    for (int i = 0; i < 240; ++i) phys::integrate_angular(b, kDt);  // exactly 1 second

    CHECK_THAT(b.angular_velocity.z, WithinAbs(3.0, 1e-3));
    CHECK_THAT(b.angular_velocity.x, WithinAbs(0.0, 1e-3));
    // After 3 radians about Z the X axis points at (cos 3, sin 3, 0).
    const Vec3 x_axis = phys::rotate(b.orientation, Vec3{1, 0, 0});
    CHECK_THAT(x_axis.x, WithinAbs(std::cos(3.0), 5e-3));
    CHECK_THAT(x_axis.y, WithinAbs(std::sin(3.0), 5e-3));
    // The orientation must stay a proper rotation (length 1).
    CHECK_THAT(phys::length(b.orientation), WithinAbs(1.0, 1e-4));
}

TEST_CASE("#4b torque speeds up the spin", "[dynamics][.todo]") {
    // Solid sphere, mass 1, radius 1: I = 0.4. A constant torque of 0.8 about Z gives an
    // angular acceleration of 0.8 / 0.4 = 2 rad/s^2, so omega = 2 after one second.
    phys::Body b = phys::make_body(phys::Sphere{1}, 1);
    b.torque = {0, 0, Real(0.8)};

    for (int i = 0; i < 240; ++i) phys::integrate_angular(b, kDt);

    CHECK_THAT(b.angular_velocity.z, WithinAbs(2.0, 1e-3));
    CHECK_THAT(b.angular_velocity.x, WithinAbs(0.0, 1e-4));
}

TEST_CASE("#4c a tumbling box conserves angular momentum and energy", "[dynamics][.todo]") {
    // Spin mostly about the INTERMEDIATE axis: the unstable one. The box wobbles and flips,
    // omega changes direction constantly, but with no torque two quantities must stay
    // (nearly) constant: angular momentum L = I*omega, and kinetic energy 0.5*omega.L.
    // If these drift, the gyroscopic term has the wrong sign or is missing.
    phys::Body b = phys::make_body(phys::Box{{Real(0.5), 1, 2}}, 3);
    b.angular_velocity = {Real(0.1), 3, Real(0.1)};

    const Vec3 L0 = angular_momentum(b);
    const Real E0 = kinetic_energy(b);

    for (int i = 0; i < 480; ++i) phys::integrate_angular(b, kDt);  // 2 seconds

    const Vec3 L1 = angular_momentum(b);
    CHECK_THAT(phys::length(L1), WithinAbs(phys::length(L0), 0.02 * phys::length(L0)));
    CHECK_THAT(L1.x, WithinAbs(L0.x, 0.02 * phys::length(L0)));
    CHECK_THAT(L1.y, WithinAbs(L0.y, 0.02 * phys::length(L0)));
    CHECK_THAT(L1.z, WithinAbs(L0.z, 0.02 * phys::length(L0)));
    CHECK_THAT(kinetic_energy(b), WithinAbs(E0, 0.02 * E0));

    // And it really did tumble: omega must have moved well away from where it started.
    CHECK(phys::length(b.angular_velocity - Vec3{Real(0.1), 3, Real(0.1)}) > Real(0.3));
}
