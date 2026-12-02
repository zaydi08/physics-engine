#include <cmath>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/world.hpp"

using Catch::Matchers::WithinAbs;
using phys::Real;
using phys::Vec3;

namespace {
constexpr Real kDt = Real(1) / 120;

void run(phys::World& world, Real seconds) {
    const auto steps = static_cast<int>(seconds / kDt + Real(0.5));
    for (int i = 0; i < steps; ++i) world.step(kDt);
}

void add_floor(phys::World& world) {
    world.add_body(phys::make_body(phys::Box{{50, Real(0.5), 50}}, 0, {0, Real(-0.5), 0}));
}

/// A stack of `n` unit boxes on the floor; returns the id of the top one.
phys::BodyId add_stack(phys::World& world, int n, Real x = 0) {
    phys::BodyId top = 0;
    for (int i = 0; i < n; ++i) {
        const Real y = Real(0.5) + static_cast<Real>(i) * Real(1.01);
        top = world.add_body(phys::make_body(phys::Box{}, 1, {x, y, 0}));
    }
    return top;
}
}  // namespace

TEST_CASE("Sleeping: a resting stack falls asleep and stays exactly still", "[sleep]") {
    phys::World world;
    add_floor(world);
    const phys::BodyId top = add_stack(world, 3);

    run(world, 3);
    REQUIRE_FALSE(world.bodies()[top].awake);
    const Vec3 before = world.bodies()[top].position;

    run(world, 1);
    CHECK(world.bodies()[top].position == before);  // asleep: not even rounding drift
    CHECK(world.contacts().empty());                // sleeper-static pairs aren't tested
}

TEST_CASE("Sleeping: a falling ball wakes the whole stack it hits", "[sleep]") {
    phys::World world;
    add_floor(world);
    const phys::BodyId top = add_stack(world, 3);
    run(world, 3);
    REQUIRE_FALSE(world.bodies()[1].awake);  // bottom box

    // Drop a heavy ball onto the top box, slightly off center so it pushes sideways.
    world.add_body(phys::make_body(phys::Sphere{Real(0.4)}, 5, {Real(0.3), 5, 0}));
    run(world, Real(0.6));

    // The whole group woke, not just the box that was touched (a half-frozen stack would
    // let the top box move while the ones below it act like a wall).
    CHECK(world.bodies()[1].awake);
    CHECK(world.bodies()[top].awake);
}

TEST_CASE("Sleeping: a ball thrown upward does not freeze at the top of its arc", "[sleep]") {
    phys::World world;
    phys::Body ball = phys::make_body(phys::Sphere{}, 1, {0, 1, 0});
    ball.velocity = {0, 5, 0};  // apex after ~0.5 s, where its speed passes through zero
    const phys::BodyId id = world.add_body(ball);

    run(world, 1);
    CHECK(world.bodies()[id].awake);
    CHECK_THAT(world.bodies()[id].position.y, WithinAbs(1 + 5 - Real(9.81) / 2, 0.05));
}

TEST_CASE("Sleeping: forces, mutable access and wake_all wake bodies", "[sleep]") {
    phys::World world;
    add_floor(world);
    const phys::BodyId a = add_stack(world, 1, 0);
    const phys::BodyId b = add_stack(world, 1, 5);
    run(world, 2);
    REQUIRE_FALSE(world.bodies()[a].awake);
    REQUIRE_FALSE(world.bodies()[b].awake);

    // A force through the mutable accessor wakes the body, and it really moves.
    phys::apply_force(world.body(a), {200, 0, 0});
    world.step(kDt);
    CHECK(world.bodies()[a].awake);
    CHECK(world.bodies()[a].velocity.x > 0);
    CHECK_FALSE(world.bodies()[b].awake);  // untouched body keeps sleeping

    // wake_all, e.g. after changing gravity.
    world.settings().gravity = {0, Real(9.81), 0};  // gravity flipped upward
    world.wake_all();
    run(world, Real(0.5));
    CHECK(world.bodies()[b].position.y > 1);  // it noticed and floated up
}

TEST_CASE("Sleeping: can be switched off", "[sleep]") {
    phys::World world;
    world.settings().sleep.enabled = false;
    add_floor(world);
    const phys::BodyId top = add_stack(world, 2);
    run(world, 3);
    CHECK(world.bodies()[top].awake);
}

TEST_CASE("Sleeping: moving a static body wakes the sleepers resting on it", "[sleep]") {
    phys::World world;
    // A static platform high above the floor, with a box asleep on top of it.
    const phys::BodyId platform =
        world.add_body(phys::make_body(phys::Box{{2, Real(0.5), 2}}, 0, {0, Real(4.5), 0}));
    add_floor(world);
    const phys::BodyId box = world.add_body(phys::make_body(phys::Box{}, 1, {0, Real(5.5), 0}));
    run(world, 2);
    REQUIRE_FALSE(world.bodies()[box].awake);

    // Pull the platform out from under it. Nothing awake touches the box, but it must not
    // be left floating: it should wake and fall to the floor.
    world.body(platform).position.x = 20;
    run(world, 4);  // a 4.5 m drop bounces for ~3 s before it settles
    CHECK_THAT(world.bodies()[box].position.y, WithinAbs(0.5, 0.05));
}

TEST_CASE("Sleeping: a whole sleeping scene produces no contacts or pairs", "[sleep]") {
    phys::World world;
    add_floor(world);
    for (int i = 0; i < 20; ++i) add_stack(world, 2, static_cast<Real>(i) * 2);
    run(world, 3);
    for (const phys::Body& b : world.bodies()) {
        if (b.inverse_mass > 0) REQUIRE_FALSE(b.awake);
    }
    world.step(kDt);
    CHECK(world.contacts().empty());
}
