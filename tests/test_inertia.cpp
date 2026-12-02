#include <numbers>

#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/inertia.hpp"

using Catch::Matchers::WithinAbs;
using phys::Mat3T;
using phys::QuatT;
using phys::Vec3T;

namespace {

constexpr double kEps = 1e-4;

template <typename T>
void check_mat(const Mat3T<T>& actual, const Mat3T<T>& expected) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            INFO("entry [" << i << "][" << j << "]");
            CHECK_THAT(actual.m[i][j], WithinAbs(expected.m[i][j], kEps));
        }
    }
}

}  // namespace

// ---------------------------------------------------------------------------
//  Runs now: checks the worked example from shape.hpp.
// ---------------------------------------------------------------------------

TEST_CASE("Shape volumes", "[shape]") {
    CHECK_THAT(phys::volume(phys::Shape{phys::Sphere{1}}),
               WithinAbs(4.0 / 3.0 * std::numbers::pi, kEps));
    CHECK_THAT(phys::volume(phys::Shape{phys::Box{{1, 2, 3}}}), WithinAbs(48.0, kEps));
}

// ---------------------------------------------------------------------------
//  YOUR TESTS: hidden by [.todo]. Delete "[.todo]" from one to turn it on.
// ---------------------------------------------------------------------------

TEMPLATE_TEST_CASE("#1 sphere inertia", "[inertia][.todo]", float, double) {
    using T = TestType;
    // 2/5 * mass * r^2 = 0.4 * 5 * 3^2 = 18 on the diagonal, zeros elsewhere.
    check_mat(phys::sphere_inertia(T(5), T(3)), Mat3T<T>{{{18, 0, 0}, {0, 18, 0}, {0, 0, 18}}});
    check_mat(phys::sphere_inertia(T(1), T(1)),
              Mat3T<T>{{{T(0.4), 0, 0}, {0, T(0.4), 0}, {0, 0, T(0.4)}}});
}

TEMPLATE_TEST_CASE("#2 box inertia", "[inertia][.todo]", float, double) {
    using T = TestType;
    // A 2x2x2 cube (half extents 1) of mass 6: 6/12 * (4 + 4) = 4 on every axis.
    check_mat(phys::box_inertia(T(6), Vec3T<T>{1, 1, 1}),
              Mat3T<T>{{{4, 0, 0}, {0, 4, 0}, {0, 0, 4}}});

    // Lengths 2 x 4 x 6 (half extents 1, 2, 3), mass 12: m/12 = 1.
    //   Ixx = 4^2 + 6^2 = 52,  Iyy = 2^2 + 6^2 = 40,  Izz = 2^2 + 4^2 = 20
    check_mat(phys::box_inertia(T(12), Vec3T<T>{1, 2, 3}),
              Mat3T<T>{{{52, 0, 0}, {0, 40, 0}, {0, 0, 20}}});
}

TEMPLATE_TEST_CASE("#3 rotating an inertia tensor", "[inertia][.todo]", float, double) {
    using T = TestType;
    const Mat3T<T> local{{{52, 0, 0}, {0, 40, 0}, {0, 0, 20}}};

    // No rotation: unchanged.
    check_mat(phys::rotate_inertia(local, QuatT<T>::identity()), local);

    // 90 degrees about Z swaps the x and y axes, so Ixx and Iyy swap; Izz stays.
    const QuatT<T> about_z = phys::from_axis_angle(Vec3T<T>{0, 0, 1}, std::numbers::pi_v<T> / 2);
    check_mat(phys::rotate_inertia(local, about_z), Mat3T<T>{{{40, 0, 0}, {0, 52, 0}, {0, 0, 20}}});

    // Rotation never changes the total: the diagonal still sums to 112, and the result is
    // still symmetric (m[i][j] == m[j][i]).
    const QuatT<T> q = phys::from_axis_angle(Vec3T<T>{1, 2, 3}, T(0.8));
    const Mat3T<T> r = phys::rotate_inertia(local, q);
    CHECK_THAT(r.m[0][0] + r.m[1][1] + r.m[2][2], WithinAbs(112.0, 1e-3));
    CHECK_THAT(r.m[0][1], WithinAbs(r.m[1][0], 1e-3));
    CHECK_THAT(r.m[0][2], WithinAbs(r.m[2][0], 1e-3));
    CHECK_THAT(r.m[1][2], WithinAbs(r.m[2][1], 1e-3));
}
