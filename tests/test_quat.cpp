#include <numbers>

#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/math/quat.hpp"

using Catch::Matchers::WithinAbs;
using phys::QuatT;
using phys::Vec3T;

namespace {

constexpr double kEps = 1e-5;

template <typename T>
void check_vec(const Vec3T<T>& actual, const Vec3T<T>& expected) {
    CHECK_THAT(actual.x, WithinAbs(expected.x, kEps));
    CHECK_THAT(actual.y, WithinAbs(expected.y, kEps));
    CHECK_THAT(actual.z, WithinAbs(expected.z, kEps));
}

template <typename T>
void check_quat(const QuatT<T>& actual, const QuatT<T>& expected) {
    CHECK_THAT(actual.w, WithinAbs(expected.w, kEps));
    CHECK_THAT(actual.x, WithinAbs(expected.x, kEps));
    CHECK_THAT(actual.y, WithinAbs(expected.y, kEps));
    CHECK_THAT(actual.z, WithinAbs(expected.z, kEps));
}

}  // namespace

// ---------------------------------------------------------------------------
//  Tests for the parts written for you: these run now.
// ---------------------------------------------------------------------------

TEMPLATE_TEST_CASE("Quat identity is neutral for multiplication", "[math][quat]", float, double) {
    using Q = QuatT<TestType>;
    const Q q = phys::from_axis_angle(Vec3T<TestType>{1, 2, 3}, TestType(0.7));
    check_quat(Q::identity() * q, q);
    check_quat(q * Q::identity(), q);
}

TEMPLATE_TEST_CASE("Two 90 degree turns make a 180 degree turn", "[math][quat]", float, double) {
    using T = TestType;
    constexpr T half_pi = std::numbers::pi_v<T> / 2;
    const Vec3T<T> z_axis{0, 0, 1};

    const QuatT<T> quarter = phys::from_axis_angle(z_axis, half_pi);
    const QuatT<T> half = phys::from_axis_angle(z_axis, 2 * half_pi);
    check_quat(quarter * quarter, half);
}

TEMPLATE_TEST_CASE("Quat multiplication is not commutative", "[math][quat]", float, double) {
    using T = TestType;
    constexpr T half_pi = std::numbers::pi_v<T> / 2;
    const QuatT<T> about_x = phys::from_axis_angle(Vec3T<T>{1, 0, 0}, half_pi);
    const QuatT<T> about_y = phys::from_axis_angle(Vec3T<T>{0, 1, 0}, half_pi);
    CHECK_FALSE(about_x * about_y == about_y * about_x);
}

// ---------------------------------------------------------------------------
//  YOUR TESTS: hidden by the [.todo] tag. Delete "[.todo]" to turn one on.
//  See them all with:  ./build/debug/tests/phys_tests "[.todo]"
// ---------------------------------------------------------------------------

TEMPLATE_TEST_CASE("#1 conjugate undoes a rotation", "[math][quat][.todo]", float, double) {
    using T = TestType;
    const QuatT<T> q = phys::from_axis_angle(Vec3T<T>{1, 1, 0}, T(1.2));
    check_quat(q * phys::conjugate(q), QuatT<T>::identity());
    check_quat(phys::conjugate(q), phys::from_axis_angle(Vec3T<T>{1, 1, 0}, T(-1.2)));
}

TEMPLATE_TEST_CASE("#2 length of a rotation quaternion is 1", "[math][quat][.todo]", float,
                   double) {
    using T = TestType;
    CHECK_THAT(phys::length(QuatT<T>{1, 2, 2, 4}), WithinAbs(5.0, kEps));
    CHECK_THAT(phys::length(phys::from_axis_angle(Vec3T<T>{3, -1, 2}, T(2.5))),
               WithinAbs(1.0, kEps));
}

TEMPLATE_TEST_CASE("#3 normalized quaternion has unit length", "[math][quat][.todo]", float,
                   double) {
    using T = TestType;
    CHECK_THAT(phys::length(phys::normalized(QuatT<T>{1, 2, 2, 4})), WithinAbs(1.0, kEps));
    check_quat(phys::normalized(QuatT<T>{0, 0, 0, 0}), QuatT<T>::identity());
}

TEMPLATE_TEST_CASE("#4 rotate turns vectors correctly", "[math][quat][.todo]", float, double) {
    using T = TestType;
    constexpr T half_pi = std::numbers::pi_v<T> / 2;
    const QuatT<T> about_z = phys::from_axis_angle(Vec3T<T>{0, 0, 1}, half_pi);

    // Right-hand rule: 90 degrees about +Z turns +X into +Y.
    check_vec(phys::rotate(about_z, Vec3T<T>{1, 0, 0}), Vec3T<T>{0, 1, 0});

    // Rotation never changes a vector's length.
    const QuatT<T> q = phys::from_axis_angle(Vec3T<T>{1, 2, 3}, T(0.9));
    const Vec3T<T> v{4, -5, 6};
    CHECK_THAT(phys::length(phys::rotate(q, v)), WithinAbs(phys::length(v), 1e-4));

    // Composition: rotating by (a * b) == rotating by b, then by a.
    const QuatT<T> a = phys::from_axis_angle(Vec3T<T>{1, 0, 0}, T(0.4));
    const QuatT<T> b = phys::from_axis_angle(Vec3T<T>{0, 1, 0}, T(1.1));
    check_vec(phys::rotate(a * b, v), phys::rotate(a, phys::rotate(b, v)));
}

TEMPLATE_TEST_CASE("#5 integrating angular velocity spins the body", "[math][quat][.todo]", float,
                   double) {
    using T = TestType;
    // Spin at pi/2 rad/s about Z for 1 second (120 steps) => a 90 degree turn.
    const Vec3T<T> omega{0, 0, std::numbers::pi_v<T> / 2};
    const T dt = T(1) / 120;
    QuatT<T> q = QuatT<T>::identity();
    for (int i = 0; i < 120; ++i) q = phys::integrate(q, omega, dt);

    CHECK_THAT(phys::length(q), WithinAbs(1.0, kEps));
    const Vec3T<T> turned = phys::rotate(q, Vec3T<T>{1, 0, 0});
    CHECK_THAT(turned.x, WithinAbs(0.0, 1e-3));
    CHECK_THAT(turned.y, WithinAbs(1.0, 1e-3));
}
