#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/forces.hpp"
#include "phys/world.hpp"

using Catch::Matchers::WithinAbs;
using phys::Real;
using phys::Vec3;

namespace {

constexpr double kEps = 1e-4;

phys::Body cube(Vec3 position, Real mass = 1) {
    return phys::make_body(phys::Box{{Real(0.5), Real(0.5), Real(0.5)}}, mass, position);
}

}  // namespace

TEST_CASE("Impulse through the center only pushes", "[forces]") {
    phys::Body b = cube({0, 0, 0}, 2);
    phys::apply_impulse_at_point(b, {4, 0, 0}, b.position);
    CHECK_THAT(b.velocity.x, WithinAbs(2.0, kEps));  // 4 N*s / 2 kg
    CHECK(phys::length(b.angular_velocity) < Real(1e-6));
}

TEST_CASE("Impulse off center also spins", "[forces]") {
    // Cube of mass 6, side 1: I = m/6 = 1 on every axis, so spin = r x J exactly.
    phys::Body b = cube({0, 0, 0}, 6);
    phys::apply_impulse_at_point(b, {0, 0, 3}, {Real(0.5), 0, 0});  // push the +x face along z
    CHECK_THAT(b.velocity.z, WithinAbs(0.5, kEps));
    // r x J = (0.5, 0, 0) x (0, 0, 3) = (0, -1.5, 0)
    CHECK_THAT(b.angular_velocity.y, WithinAbs(-1.5, kEps));
}

TEST_CASE("Static bodies ignore impulses", "[forces]") {
    phys::Body wall = cube({0, 0, 0}, 0);
    phys::apply_impulse_at_point(wall, {100, 0, 0}, {Real(0.5), 0, 0});
    CHECK(wall.velocity == Vec3{});
    CHECK(wall.angular_velocity == Vec3{});
}

TEST_CASE("Explosion pushes outward, weaker with distance, none beyond the radius", "[forces]") {
    phys::World world;
    const phys::BodyId near = world.add_body(cube({2, 0, 0}));     // surface 1.5 from the blast
    const phys::BodyId far = world.add_body(cube({-4, 0, 0}));     // surface 3.5 away
    const phys::BodyId outside = world.add_body(cube({0, 0, 9}));  // surface 8.5 away
    const phys::BodyId wall = world.add_body(cube({0, 2, 0}, 0));  // static

    phys::Explosion blast;
    blast.center = {0, 0, 0};
    blast.radius = 6;
    blast.impulse = 60;
    blast.lift = 0;
    CHECK(phys::explode(world, blast) == 2);

    const Vec3 v_near = world.bodies()[near].velocity;
    const Vec3 v_far = world.bodies()[far].velocity;
    CHECK(v_near.x > 0);  // away from the blast
    CHECK(v_far.x < 0);
    CHECK(phys::length(v_near) > phys::length(v_far));
    // Falloff (1 - d/r)^2: near d = 1.5 -> 0.5625, far d = 3.5 -> 0.1736.
    CHECK_THAT(phys::length(v_near), WithinAbs(60 * 0.5625, 1e-3));
    CHECK_THAT(phys::length(v_far), WithinAbs(60 * (2.5 / 6) * (2.5 / 6), 1e-3));
    CHECK(world.bodies()[outside].velocity == Vec3{});
    CHECK(world.bodies()[wall].velocity == Vec3{});
}

TEST_CASE("Explosion: heavier bodies fly slower, lift throws upward, sleepers wake", "[forces]") {
    phys::World world;
    const phys::BodyId light = world.add_body(cube({2, 0, 0}, 1));
    phys::Body heavy_body = cube({-2, 0, 0}, 4);
    heavy_body.awake = false;  // pretend it fell asleep
    const phys::BodyId heavy = world.add_body(heavy_body);

    phys::Explosion blast;
    blast.lift = Real(0.5);
    phys::explode(world, blast);

    const phys::Body& l = world.bodies()[light];
    const phys::Body& h = world.bodies()[heavy];
    // Same distance, same impulse: velocity is inversely proportional to mass.
    CHECK_THAT(phys::length(h.velocity) * 4, WithinAbs(phys::length(l.velocity), 1e-3));
    CHECK(l.velocity.y > 0);  // lift adds an upward share
    CHECK(h.velocity.y > 0);
    CHECK(h.awake);
}

TEST_CASE("Explosion beside a box makes it tumble", "[forces]") {
    // Blast low and to one side: the nearest point is the box's bottom edge, off the line
    // through its center, so the push also turns it.
    phys::World world;
    const phys::BodyId id = world.add_body(cube({2, Real(0.5), 0}));
    phys::Explosion blast;
    blast.center = {0, -1, 0};
    blast.lift = 0;
    phys::explode(world, blast);
    CHECK(phys::length(world.bodies()[id].angular_velocity) > Real(0.1));
}
