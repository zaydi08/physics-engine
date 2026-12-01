#include <cmath>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/world.hpp"

using Catch::Matchers::WithinAbs;

namespace {
constexpr float kDt = 1.0f / 120.0f;

void run(phys::World& world, float seconds) {
    const auto steps = static_cast<int>(seconds / kDt + 0.5f);
    for (int i = 0; i < steps; ++i) world.step(kDt);
}
}  // namespace

TEST_CASE("Free fall matches analytic solution", "[world]") {
    phys::World world;
    phys::Body ball;
    ball.position = {0.0f, 100.0f, 0.0f};
    const phys::BodyId id = world.add_body(ball);

    run(world, 1.0f);

    // v = g*t exactly; y = y0 - g*t^2/2 within the integrator's O(dt) error.
    CHECK_THAT(world.body(id).velocity.y, WithinAbs(-9.81, 1e-3));
    CHECK_THAT(world.body(id).position.y, WithinAbs(100.0 - 0.5 * 9.81, 0.06));
}

TEST_CASE("Ball comes to rest on the ground", "[world]") {
    phys::World world;
    phys::Body ball;
    ball.position = {0.0f, 5.0f, 0.0f};
    ball.radius = 0.5f;
    const phys::BodyId id = world.add_body(ball);

    run(world, 10.0f);

    const phys::Body& b = world.body(id);
    CHECK(b.position.y >= b.radius);
    CHECK(b.position.y < b.radius + 0.01f);
    CHECK(std::abs(b.velocity.y) < 0.1f);
}

TEST_CASE("Static bodies never move", "[world]") {
    phys::World world;
    phys::Body wall;
    wall.position = {1.0f, 2.0f, 3.0f};
    wall.inverse_mass = 0.0f;
    const phys::BodyId id = world.add_body(wall);

    run(world, 1.0f);

    CHECK(world.body(id).position == wall.position);
}
