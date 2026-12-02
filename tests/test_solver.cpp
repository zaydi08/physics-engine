#include <algorithm>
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

/// A large static box whose top surface is at y = 0.
phys::BodyId add_floor(phys::World& world, Real friction = Real(0.5)) {
    phys::Body floor = phys::make_body(phys::Box{{50, Real(0.5), 50}}, 0, {0, Real(-0.5), 0});
    floor.friction = friction;
    return world.add_body(floor);
}

}  // namespace

TEST_CASE("Solver: a box dropped flat lands and stays put", "[solver]") {
    phys::World world;
    add_floor(world);
    const phys::BodyId id =
        world.add_body(phys::make_body(phys::Box{{Real(0.5), Real(0.5), Real(0.5)}}, 1, {0, 2, 0}));

    run(world, 4);

    const phys::Body& box = world.body(id);
    CHECK_THAT(box.position.y, WithinAbs(0.5, 0.02));  // resting on its bottom face
    CHECK_THAT(box.position.x, WithinAbs(0.0, 0.01));  // no sideways drift
    CHECK_THAT(box.position.z, WithinAbs(0.0, 0.01));
    CHECK(phys::length(box.velocity) < Real(0.05));
    CHECK(phys::length(box.angular_velocity) < Real(0.05));
    // Still upright: its local Y axis points straight up.
    CHECK_THAT(phys::rotate(box.orientation, Vec3{0, 1, 0}).y, WithinAbs(1.0, 1e-3));
}

TEST_CASE("Solver: restitution sets the bounce height", "[solver]") {
    // A ball with restitution e dropped from height h bounces back to about e^2 * h
    // (speed after = e * speed before, and height grows with speed squared).
    phys::World world;
    add_floor(world);
    phys::Body ball = phys::make_body(phys::Sphere{Real(0.25)}, 1, {0, Real(2.25), 0});
    ball.restitution = Real(0.6);
    const phys::BodyId id = world.add_body(ball);

    bool bounced = false;
    Real peak = 0;
    for (int i = 0; i < 360; ++i) {  // 3 seconds
        world.step(kDt);
        const phys::Body& b = world.body(id);
        if (b.velocity.y > 0) bounced = true;
        if (bounced) peak = std::max(peak, b.position.y - Real(0.25));  // height of the bottom
        if (bounced && b.velocity.y < 0 && peak > 0) break;  // stop at the top of the 1st bounce
    }
    REQUIRE(bounced);
    CHECK_THAT(peak, WithinAbs(0.36 * 2.0, 0.12));  // e^2 * h = 0.36 * 2 = 0.72 m
}

TEST_CASE("Solver: an elastic head-on collision swaps velocities", "[solver]") {
    // Two equal balls, perfectly elastic, no gravity: they trade velocities, and the total
    // momentum before and after is the same (it starts at zero here).
    phys::World world{phys::World::Settings{.gravity = {}}};
    phys::Body left = phys::make_body(phys::Sphere{Real(0.5)}, 1, {-1, 0, 0});
    phys::Body right = phys::make_body(phys::Sphere{Real(0.5)}, 1, {1, 0, 0});
    left.velocity = {2, 0, 0};
    right.velocity = {-2, 0, 0};
    left.restitution = right.restitution = 1;
    const phys::BodyId l = world.add_body(left);
    const phys::BodyId r = world.add_body(right);

    run(world, 1);

    CHECK_THAT(world.body(l).velocity.x, WithinAbs(-2.0, 0.05));
    CHECK_THAT(world.body(r).velocity.x, WithinAbs(2.0, 0.05));
    CHECK_THAT(world.body(l).velocity.x + world.body(r).velocity.x, WithinAbs(0.0, 1e-4));
}

TEST_CASE("Solver: friction stops a sliding box", "[solver]") {
    // A box sliding at 5 m/s on a floor with friction mu = 0.5 slows down at mu*g = 4.9 m/s^2:
    // it stops after about 1.02 s, having slid v^2 / (2*mu*g) = 2.55 m.
    phys::World world;
    add_floor(world, Real(0.5));
    phys::Body box =
        phys::make_body(phys::Box{{Real(0.5), Real(0.5), Real(0.5)}}, 1, {0, Real(0.5), 0});
    box.friction = Real(0.5);
    box.velocity = {5, 0, 0};
    const phys::BodyId id = world.add_body(box);

    run(world, 2.5);

    const phys::Body& b = world.body(id);
    CHECK(std::abs(b.velocity.x) < Real(0.05));      // stopped
    CHECK_THAT(b.position.x, WithinAbs(2.55, 0.3));  // stopped in about the right place
    CHECK_THAT(b.position.y, WithinAbs(0.5, 0.02));  // didn't dig in or hop up
    CHECK_THAT(b.position.z, WithinAbs(0.0, 0.01));  // slid straight
}

TEST_CASE("Solver: no friction means no stopping", "[solver]") {
    phys::World world;
    add_floor(world, 0);
    phys::Body box =
        phys::make_body(phys::Box{{Real(0.5), Real(0.5), Real(0.5)}}, 1, {0, Real(0.5), 0});
    box.friction = 0;
    box.velocity = {3, 0, 0};
    const phys::BodyId id = world.add_body(box);

    run(world, 1);

    CHECK_THAT(world.body(id).velocity.x, WithinAbs(3.0, 0.01));
}

TEST_CASE("Solver: a short stack of boxes stays standing", "[solver]") {
    phys::World world;
    add_floor(world);
    constexpr int kBoxes = 4;
    phys::BodyId top = 0;
    for (int i = 0; i < kBoxes; ++i) {
        // Tiny gaps so the boxes settle onto each other rather than starting overlapped.
        const Real y = Real(0.5) + static_cast<Real>(i) * Real(1.01);
        top = world.add_body(
            phys::make_body(phys::Box{{Real(0.5), Real(0.5), Real(0.5)}}, 1, {0, y, 0}));
    }

    run(world, 5);

    const phys::Body& t = world.body(top);
    CHECK_THAT(t.position.y, WithinAbs(Real(kBoxes) - Real(0.5), 0.1));  // still on top
    // Didn't topple or creep. Before warm starting this drifted ~7.6 cm in 5 s; with it,
    // ~1-2 mm (measured).
    CHECK(std::abs(t.position.x) < Real(0.01));
    CHECK(std::abs(t.position.z) < Real(0.01));
    CHECK(phys::length(t.velocity) < Real(0.01));  // at rest
}

TEST_CASE("Solver: warm starting keeps a tall stack standing", "[solver]") {
    // Eight boxes is too tall for the default iterations WITHOUT warm starting (it topples);
    // with it, the stack stands.
    phys::World world;
    add_floor(world);
    phys::BodyId top = 0;
    for (int i = 0; i < 8; ++i) {
        const Real y = Real(0.5) + static_cast<Real>(i) * Real(1.01);
        top = world.add_body(
            phys::make_body(phys::Box{{Real(0.5), Real(0.5), Real(0.5)}}, 1, {0, y, 0}));
    }

    run(world, 5);

    const phys::Body& t = world.body(top);
    CHECK_THAT(t.position.y, WithinAbs(7.5, 0.1));
    CHECK(std::hypot(t.position.x, t.position.z) < Real(0.05));
}

TEST_CASE("Solver: a box tipped on its edge falls flat", "[solver]") {
    // Balanced on an edge at 30 degrees, the box tips over and should end up lying flat,
    // spinning to a stop. This exercises angular impulses at the contacts.
    phys::World world;
    add_floor(world);
    phys::Body box = phys::make_body(phys::Box{{Real(0.5), Real(0.5), Real(0.5)}}, 1, {0, 1, 0});
    box.orientation = phys::from_axis_angle(Vec3{0, 0, 1}, Real(0.5));
    const phys::BodyId id = world.add_body(box);

    run(world, 4);

    const phys::Body& b = world.body(id);
    CHECK_THAT(b.position.y, WithinAbs(0.5, 0.03));
    CHECK(phys::length(b.angular_velocity) < Real(0.05));
    // Lying flat means one of its local axes points straight up (or down).
    const Real up = std::max({std::abs(phys::rotate(b.orientation, Vec3{1, 0, 0}).y),
                              std::abs(phys::rotate(b.orientation, Vec3{0, 1, 0}).y),
                              std::abs(phys::rotate(b.orientation, Vec3{0, 0, 1}).y)});
    CHECK_THAT(up, WithinAbs(1.0, 0.01));
}
