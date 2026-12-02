#include <numbers>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/aabb.hpp"

using Catch::Matchers::WithinAbs;
using phys::AABB;
using phys::Real;
using phys::Vec3;

namespace {

constexpr double kEps = 1e-4;

void check_vec(const Vec3& actual, const Vec3& expected) {
    CHECK_THAT(actual.x, WithinAbs(expected.x, kEps));
    CHECK_THAT(actual.y, WithinAbs(expected.y, kEps));
    CHECK_THAT(actual.z, WithinAbs(expected.z, kEps));
}

AABB box(Vec3 lo, Vec3 hi) { return AABB{lo, hi}; }

}  // namespace

// ---------------------------------------------------------------------------
//  Runs now: checks the worked example aabb_of.
// ---------------------------------------------------------------------------

TEST_CASE("aabb_of a sphere", "[aabb]") {
    const phys::Body ball = phys::make_body(phys::Sphere{Real(0.5)}, 1, Vec3{1, 2, 3});
    const AABB bb = phys::aabb_of(ball);
    check_vec(bb.min, Vec3{Real(0.5), Real(1.5), Real(2.5)});
    check_vec(bb.max, Vec3{Real(1.5), Real(2.5), Real(3.5)});
}

TEST_CASE("aabb_of an unrotated box", "[aabb]") {
    const phys::Body b = phys::make_body(phys::Box{{1, 2, 3}}, 1);
    const AABB bb = phys::aabb_of(b);
    check_vec(bb.min, Vec3{-1, -2, -3});
    check_vec(bb.max, Vec3{1, 2, 3});
}

TEST_CASE("aabb_of a rotated box grows to fit its corners", "[aabb]") {
    // Turning 90 degrees about Z swaps the box's x and y reach.
    phys::Body b = phys::make_body(phys::Box{{1, 2, 3}}, 1);
    b.orientation = phys::from_axis_angle(Vec3{0, 0, 1}, std::numbers::pi_v<Real> / 2);
    check_vec(phys::aabb_of(b).max, Vec3{2, 1, 3});

    // Turning 45 degrees puts the corners of a unit cube sqrt(2) away on x and y.
    phys::Body cube = phys::make_body(phys::Box{{1, 1, 1}}, 1);
    cube.orientation = phys::from_axis_angle(Vec3{0, 0, 1}, std::numbers::pi_v<Real> / 4);
    const Real r = std::numbers::sqrt2_v<Real>;
    check_vec(phys::aabb_of(cube).max, Vec3{r, r, 1});
}

// ---------------------------------------------------------------------------
//  YOUR TESTS: hidden by [.todo]. Delete "[.todo]" from one to turn it on.
// ---------------------------------------------------------------------------

TEST_CASE("#1 overlaps", "[aabb][.todo]") {
    const AABB a = box({0, 0, 0}, {2, 2, 2});

    CHECK(phys::overlaps(a, box({1, 1, 1}, {3, 3, 3})));           // partial overlap
    CHECK(phys::overlaps(a, box({0.5f, 0.5f, 0.5f}, {1, 1, 1})));  // one inside the other
    CHECK(phys::overlaps(a, a));                                   // identical
    CHECK(phys::overlaps(a, box({2, 0, 0}, {3, 2, 2})));           // exactly touching counts

    // A gap on ANY single axis means no overlap, even if the other two axes overlap.
    CHECK_FALSE(phys::overlaps(a, box({2.1f, 0, 0}, {3, 2, 2})));    // gap on x
    CHECK_FALSE(phys::overlaps(a, box({0, 2.1f, 0}, {2, 3, 2})));    // gap on y
    CHECK_FALSE(phys::overlaps(a, box({0, 0, 2.1f}, {2, 2, 3})));    // gap on z
    CHECK_FALSE(phys::overlaps(a, box({-3, 0, 0}, {-0.1f, 2, 2})));  // gap on the low side

    // Order of arguments must not matter.
    CHECK(phys::overlaps(box({1, 1, 1}, {3, 3, 3}), a));
    CHECK_FALSE(phys::overlaps(box({2.1f, 0, 0}, {3, 2, 2}), a));
}

TEST_CASE("#2 merged", "[aabb][.todo]") {
    const AABB m = phys::merged(box({0, 0, 0}, {1, 1, 1}), box({-1, 2, 0.5f}, {0.5f, 3, 4}));
    check_vec(m.min, Vec3{-1, 0, 0});
    check_vec(m.max, Vec3{1, 3, 4});

    // Merging a box with one it already contains changes nothing.
    const AABB big = box({-5, -5, -5}, {5, 5, 5});
    const AABB same = phys::merged(big, box({0, 0, 0}, {1, 1, 1}));
    check_vec(same.min, big.min);
    check_vec(same.max, big.max);
}
