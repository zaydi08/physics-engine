#include <cmath>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/world.hpp"

using Catch::Matchers::WithinAbs;

namespace {
constexpr phys::Real kDt = phys::Real(1) / 120;

void run(phys::World& world, phys::Real seconds) {
    const auto steps = static_cast<int>(seconds / kDt + phys::Real(0.5));
    for (int i = 0; i < steps; ++i) world.step(kDt);
}
}  // namespace

TEST_CASE("Free fall matches analytic solution", "[world]") {
    phys::World world;
    phys::Body ball;
    ball.position = {0, 100, 0};
    const phys::BodyId id = world.add_body(ball);

    run(world, 1);

    // v = g*t exactly; y = y0 - g*t^2/2 within the integrator's O(dt) error.
    CHECK_THAT(world.body(id).velocity.y, WithinAbs(-9.81, 1e-3));
    CHECK_THAT(world.body(id).position.y, WithinAbs(100.0 - 0.5 * 9.81, 0.06));
}

TEST_CASE("Ball comes to rest on the ground", "[world]") {
    phys::World world;
    phys::Body ball;
    ball.position = {0, 5, 0};
    ball.shape = phys::Sphere{phys::Real(0.5)};
    const phys::BodyId id = world.add_body(ball);

    run(world, 10);

    const phys::Body& b = world.body(id);
    const phys::Real radius = phys::Real(0.5);
    CHECK(b.position.y >= radius);
    CHECK(b.position.y < radius + phys::Real(0.01));
    CHECK(std::abs(b.velocity.y) < phys::Real(0.1));
}

TEST_CASE("Static bodies never move", "[world]") {
    phys::World world;
    phys::Body wall;
    wall.position = {1, 2, 3};
    wall.inverse_mass = 0;
    const phys::BodyId id = world.add_body(wall);

    run(world, 1);

    CHECK(world.body(id).position == wall.position);
}
