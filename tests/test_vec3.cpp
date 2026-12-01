#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/math/vec3.hpp"

using Catch::Matchers::WithinAbs;
using phys::Vec3T;

// constexpr means these are checked by the compiler, before the program even runs.
static_assert(Vec3T<float>{1, 2, 3} + Vec3T<float>{4, 5, 6} == Vec3T<float>{5, 7, 9});
static_assert(phys::dot(Vec3T<double>{1, 2, 3}, Vec3T<double>{4, 5, 6}) == 32.0);
static_assert(phys::cross(Vec3T<float>{1, 0, 0}, Vec3T<float>{0, 1, 0}) == Vec3T<float>{0, 0, 1});

// TEMPLATE_TEST_CASE runs the same test once per listed type; TestType is the current one.
TEMPLATE_TEST_CASE("Vec3 arithmetic", "[math]", float, double) {
    using V = Vec3T<TestType>;
    const V a{1, 2, 3};
    CHECK(a * 2 == V{2, 4, 6});
    CHECK(2 * a == a * 2);
    CHECK(-a == V{-1, -2, -3});
    CHECK(a - a == V{});
}

TEMPLATE_TEST_CASE("Vec3 cross product is perpendicular to both inputs", "[math]", float,
                   double) {
    using V = Vec3T<TestType>;
    const V a{1, 2, 3};
    const V b{-2, TestType(0.5), 4};
    const V c = phys::cross(a, b);
    CHECK_THAT(phys::dot(c, a), WithinAbs(0.0, 1e-5));
    CHECK_THAT(phys::dot(c, b), WithinAbs(0.0, 1e-5));
}

TEMPLATE_TEST_CASE("Vec3 normalization", "[math]", float, double) {
    using V = Vec3T<TestType>;
    CHECK_THAT(phys::length(phys::normalized(V{3, 4, 0})), WithinAbs(1.0, 1e-6));
    CHECK(phys::normalized(V{}) == V{});  // zero vector must not produce NaN
}
