#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/math/vec3.hpp"

using Catch::Matchers::WithinAbs;
using phys::Vec3;

// constexpr means these are checked by the compiler, before the program even runs.
static_assert(Vec3{1, 2, 3} + Vec3{4, 5, 6} == Vec3{5, 7, 9});
static_assert(phys::dot(Vec3{1, 2, 3}, Vec3{4, 5, 6}) == 32.0f);
static_assert(phys::cross(Vec3{1, 0, 0}, Vec3{0, 1, 0}) == Vec3{0, 0, 1});

TEST_CASE("Vec3 arithmetic", "[math]") {
    const Vec3 a{1.0f, 2.0f, 3.0f};
    CHECK(a * 2.0f == Vec3{2.0f, 4.0f, 6.0f});
    CHECK(2.0f * a == a * 2.0f);
    CHECK(-a == Vec3{-1.0f, -2.0f, -3.0f});
    CHECK(a - a == Vec3{});
}

TEST_CASE("Vec3 cross product is perpendicular to both inputs", "[math]") {
    const Vec3 a{1.0f, 2.0f, 3.0f};
    const Vec3 b{-2.0f, 0.5f, 4.0f};
    const Vec3 c = phys::cross(a, b);
    CHECK_THAT(phys::dot(c, a), WithinAbs(0.0, 1e-5));
    CHECK_THAT(phys::dot(c, b), WithinAbs(0.0, 1e-5));
}

TEST_CASE("Vec3 normalization", "[math]") {
    CHECK_THAT(phys::length(phys::normalized(Vec3{3.0f, 4.0f, 0.0f})), WithinAbs(1.0, 1e-6));
    CHECK(phys::normalized(Vec3{}) == Vec3{});  // zero vector must not produce NaN
}
