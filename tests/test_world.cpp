#include <cmath>
#include <vector>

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

TEST_CASE("Ball comes to rest on a static floor", "[world]") {
    phys::World world;
    // A big immovable box whose top face is at y = 0 (mass 0 makes it static).
    world.add_body(
        phys::make_body(phys::Box{{20, phys::Real(0.5), 20}}, 0, {0, phys::Real(-0.5), 0}));
    const phys::Real radius = phys::Real(0.5);
    const phys::BodyId id = world.add_body(phys::make_body(phys::Sphere{radius}, 1, {0, 5, 0}));

    run(world, 10);

    // Resting on the floor: the solver allows a few millimetres of overlap (the "slop").
    const phys::Body& b = world.body(id);
    CHECK_THAT(b.position.y, WithinAbs(radius, 0.02));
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

TEST_CASE("Multithreaded step gives bit-identical results to single-threaded", "[world]") {
    // Islands are solved on different threads, but each island keeps its contact order, so
    // the answer must not depend on the thread count AT ALL: compare with ==, not tolerance.
    const auto simulate = [](unsigned threads) {
        phys::World world;
        world.settings().threads = threads;
        world.settings().parallel = {0, 0, 0};  // force the threaded paths on a small scene
        world.add_body(
            phys::make_body(phys::Box{{50, phys::Real(0.5), 50}}, 0, {0, phys::Real(-0.5), 0}));
        // Several towers and loose spheres: many islands, some touching each other.
        for (int t = 0; t < 12; ++t) {
            for (int i = 0; i < 5; ++i) {
                const auto x = static_cast<phys::Real>(t % 4) * phys::Real(1.6);
                const auto z = static_cast<phys::Real>(t / 4) * phys::Real(1.6);
                const auto y = phys::Real(0.5) + static_cast<phys::Real>(i) * phys::Real(1.01);
                phys::Body b = (i + t) % 3 == 0 ? phys::make_body(phys::Sphere{}, 1, {x, y, z})
                                                : phys::make_body(phys::Box{}, 1, {x, y, z});
                b.velocity = {phys::Real(0.3) * static_cast<phys::Real>(t % 3), 0, 0};
                world.add_body(b);
            }
        }
        run(world, 2);
        return std::vector<phys::Body>(world.bodies().begin(), world.bodies().end());
    };

    const std::vector<phys::Body> one = simulate(1);
    const std::vector<phys::Body> many = simulate(8);
    REQUIRE(one.size() == many.size());
    for (std::size_t i = 0; i < one.size(); ++i) {
        CHECK(one[i].position == many[i].position);
        CHECK(one[i].velocity == many[i].velocity);
        CHECK(one[i].orientation == many[i].orientation);
    }
}
