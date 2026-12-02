#include <numbers>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/world.hpp"

using Catch::Matchers::WithinAbs;
using phys::Real;
using phys::Vec3;

namespace {

constexpr double kEps = 1e-4;

void check_vec(const Vec3& actual, const Vec3& expected) {
    CHECK_THAT(actual.x, WithinAbs(expected.x, kEps));
    CHECK_THAT(actual.y, WithinAbs(expected.y, kEps));
    CHECK_THAT(actual.z, WithinAbs(expected.z, kEps));
}

}  // namespace

TEST_CASE("Raycast: sphere hit, miss, and range", "[raycast]") {
    const phys::Body ball = phys::make_body(phys::Sphere{1}, 1, {0, 0, 0});

    // From x = -5 toward +x: enters the sphere at x = -1, 4 units away.
    const auto hit = phys::raycast_body(ball, {-5, 0, 0}, {1, 0, 0}, 100);
    REQUIRE(hit.has_value());
    CHECK_THAT(hit->distance, WithinAbs(4.0, kEps));
    check_vec(hit->point, Vec3{-1, 0, 0});
    check_vec(hit->normal, Vec3{-1, 0, 0});  // surface faces back toward the ray

    CHECK_FALSE(phys::raycast_body(ball, {-5, 2, 0}, {1, 0, 0}, 100).has_value());   // passes above
    CHECK_FALSE(phys::raycast_body(ball, {-5, 0, 0}, {-1, 0, 0}, 100).has_value());  // points away
    CHECK_FALSE(phys::raycast_body(ball, {-5, 0, 0}, {1, 0, 0}, 3).has_value());     // too short
    CHECK_FALSE(phys::raycast_body(ball, {0, 0, 0}, {1, 0, 0}, 100).has_value());  // starts inside
}

TEST_CASE("Raycast: box faces, including from below and rotated", "[raycast]") {
    const phys::Body box = phys::make_body(phys::Box{{1, 2, 3}}, 1, {0, 0, 0});

    // Straight down onto the top face (y = 2).
    const auto top = phys::raycast_body(box, {0, 10, 0}, {0, -1, 0}, 100);
    REQUIRE(top.has_value());
    CHECK_THAT(top->distance, WithinAbs(8.0, kEps));
    check_vec(top->normal, Vec3{0, 1, 0});

    // Straight up into the bottom face (y = -2).
    const auto bottom = phys::raycast_body(box, {Real(0.5), -10, 1}, {0, 1, 0}, 100);
    REQUIRE(bottom.has_value());
    check_vec(bottom->point, Vec3{Real(0.5), -2, 1});
    check_vec(bottom->normal, Vec3{0, -1, 0});

    // Miss beside the box (|x| > 1).
    CHECK_FALSE(phys::raycast_body(box, {Real(1.5), 10, 0}, {0, -1, 0}, 100).has_value());

    // Turn the box 90 degrees about Z: its 2-unit-tall side now lies along x, so from above
    // the top is at y = 1 and a ray at x = 1.5 now hits it.
    phys::Body turned = box;
    turned.orientation = phys::from_axis_angle(Vec3{0, 0, 1}, std::numbers::pi_v<Real> / 2);
    const auto rotated = phys::raycast_body(turned, {Real(1.5), 10, 0}, {0, -1, 0}, 100);
    REQUIRE(rotated.has_value());
    CHECK_THAT(rotated->point.y, WithinAbs(1.0, kEps));
    check_vec(rotated->normal, Vec3{0, 1, 0});
}

TEST_CASE("Raycast: a diagonal ray hits the correct face", "[raycast]") {
    const phys::Body cube = phys::make_body(phys::Box{{1, 1, 1}}, 1, {0, 0, 0});
    // Coming in steeply from above-left: it crosses y = 1 (top face) inside the cube's
    // footprint before it would reach the x = -1 face.
    const Vec3 dir = phys::normalized(Vec3{1, -3, 0});
    const auto hit = phys::raycast_body(cube, {-1, 4, 0}, dir, 100);
    REQUIRE(hit.has_value());
    check_vec(hit->normal, Vec3{0, 1, 0});
    CHECK_THAT(hit->point.y, WithinAbs(1.0, kEps));
}

TEST_CASE("World::raycast returns the closest body", "[raycast]") {
    phys::World world;
    world.add_body(
        phys::make_body(phys::Box{{10, Real(0.5), 10}}, 0, {0, Real(-0.5), 0}));  // floor
    const phys::BodyId crate = world.add_body(phys::make_body(phys::Box{{1, 1, 1}}, 1, {0, 1, 0}));

    // Looking down at the crate: hits the crate's top (y = 2), not the floor behind it.
    const auto hit = world.raycast({0, 10, 0}, {0, -1, 0}, 100);
    REQUIRE(hit.has_value());
    CHECK(hit->body == crate);
    CHECK_THAT(hit->point.y, WithinAbs(2.0, kEps));

    // Beside the crate the floor is the first thing hit.
    const auto floor_hit = world.raycast({5, 10, 0}, {0, -1, 0}, 100);
    REQUIRE(floor_hit.has_value());
    CHECK(floor_hit->body == 0);
    CHECK_THAT(floor_hit->point.y, WithinAbs(0.0, kEps));

    CHECK_FALSE(world.raycast({0, 10, 0}, {0, 1, 0}, 100).has_value());  // looking at the sky
}
