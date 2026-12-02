#include <numbers>

#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/math/mat3.hpp"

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

template <typename T>
void check_vec(const Vec3T<T>& actual, const Vec3T<T>& expected) {
    CHECK_THAT(actual.x, WithinAbs(expected.x, kEps));
    CHECK_THAT(actual.y, WithinAbs(expected.y, kEps));
    CHECK_THAT(actual.z, WithinAbs(expected.z, kEps));
}

// A matrix with a nonzero determinant (it is 1) that isn't symmetric, so mistakes show up.
template <typename T>
Mat3T<T> sample() {
    return Mat3T<T>{{{1, 2, 3}, {0, 1, 4}, {5, 6, 0}}};
}

}  // namespace

// ---------------------------------------------------------------------------
//  This test runs now: it checks the struct itself.
// ---------------------------------------------------------------------------

TEMPLATE_TEST_CASE("Mat3 default is the identity", "[math][mat3]", float, double) {
    const Mat3T<TestType> id;
    CHECK(id.m[0][0] == 1);
    CHECK(id.m[1][1] == 1);
    CHECK(id.m[2][2] == 1);
    CHECK(id.m[0][1] == 0);
    CHECK(id.m[2][0] == 0);
    CHECK(id == Mat3T<TestType>::identity());
}

// ---------------------------------------------------------------------------
//  YOUR TESTS: hidden by [.todo]. Delete "[.todo]" from one to turn it on.
// ---------------------------------------------------------------------------

TEMPLATE_TEST_CASE("#1 transpose swaps rows and columns", "[math][mat3][.todo]", float, double) {
    using T = TestType;
    const Mat3T<T> t = phys::transpose(sample<T>());
    check_mat(t, Mat3T<T>{{{1, 0, 5}, {2, 1, 6}, {3, 4, 0}}});
    check_mat(phys::transpose(t), sample<T>());  // transposing twice gets the original back
}

TEMPLATE_TEST_CASE("#2 matrix times vector", "[math][mat3][.todo]", float, double) {
    using T = TestType;
    check_vec(sample<T>() * Vec3T<T>{1, 1, 1}, Vec3T<T>{6, 5, 11});
    check_vec(sample<T>() * Vec3T<T>{1, 0, 0}, Vec3T<T>{1, 0, 5});  // = first column
    check_vec(Mat3T<T>::identity() * Vec3T<T>{7, -8, 9}, Vec3T<T>{7, -8, 9});
}

TEMPLATE_TEST_CASE("#3 matrix times matrix", "[math][mat3][.todo]", float, double) {
    using T = TestType;
    const Mat3T<T> a = sample<T>();
    const Mat3T<T> b{{{0, 1, 0}, {1, 0, 0}, {0, 0, 2}}};  // swaps x and y, doubles z

    check_mat(a * Mat3T<T>::identity(), a);
    check_mat(Mat3T<T>::identity() * a, a);
    check_mat(a * b, Mat3T<T>{{{2, 1, 6}, {1, 0, 8}, {6, 5, 0}}});
    CHECK_FALSE(a * b == b * a);  // order matters

    // (a*b)*v == a*(b*v)
    const Vec3T<T> v{1, 2, 3};
    check_vec((a * b) * v, a * (b * v));
}

TEMPLATE_TEST_CASE("#4 determinant", "[math][mat3][.todo]", float, double) {
    using T = TestType;
    CHECK_THAT(phys::determinant(Mat3T<T>::identity()), WithinAbs(1.0, kEps));
    CHECK_THAT(phys::determinant(sample<T>()), WithinAbs(1.0, kEps));
    // Two identical rows: not invertible, determinant is 0.
    CHECK_THAT(phys::determinant(Mat3T<T>{{{1, 2, 3}, {1, 2, 3}, {4, 5, 6}}}),
               WithinAbs(0.0, kEps));
    // Scaling x by 2 and z by 3 multiplies volumes by 6.
    CHECK_THAT(phys::determinant(Mat3T<T>{{{2, 0, 0}, {0, 1, 0}, {0, 0, 3}}}),
               WithinAbs(6.0, kEps));
}

TEMPLATE_TEST_CASE("#5 inverse", "[math][mat3][.todo]", float, double) {
    using T = TestType;
    const auto inv = phys::inverse(sample<T>());
    REQUIRE(inv.has_value());  // an inverse exists
    check_mat(sample<T>() * *inv, Mat3T<T>::identity());
    check_mat(*inv * sample<T>(), Mat3T<T>::identity());

    // Singular matrix: no inverse, so we get "nothing" back instead of garbage.
    CHECK_FALSE(phys::inverse(Mat3T<T>{{{1, 2, 3}, {1, 2, 3}, {4, 5, 6}}}).has_value());
}

TEMPLATE_TEST_CASE("#6 quaternion to rotation matrix", "[math][mat3][.todo]", float, double) {
    using T = TestType;
    check_mat(phys::to_matrix(QuatT<T>::identity()), Mat3T<T>::identity());

    // 90 degrees about +Z turns +X into +Y.
    const QuatT<T> about_z = phys::from_axis_angle(Vec3T<T>{0, 0, 1}, std::numbers::pi_v<T> / 2);
    check_vec(phys::to_matrix(about_z) * Vec3T<T>{1, 0, 0}, Vec3T<T>{0, 1, 0});

    // Must agree with the quaternion's own rotate() for any rotation.
    const QuatT<T> q = phys::from_axis_angle(Vec3T<T>{1, 2, 3}, T(0.9));
    const Vec3T<T> v{4, -5, 6};
    check_vec(phys::to_matrix(q) * v, phys::rotate(q, v));

    // For a rotation matrix: transpose == inverse, and determinant == 1.
    const Mat3T<T> r = phys::to_matrix(q);
    check_mat(phys::transpose(r) * r, Mat3T<T>::identity());
    CHECK_THAT(phys::determinant(r), WithinAbs(1.0, kEps));
}
