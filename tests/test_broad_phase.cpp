#include <algorithm>
#include <cstdint>
#include <random>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "phys/aabb.hpp"
#include "phys/body.hpp"
#include "phys/broad_phase.hpp"
#include "phys/math/quat.hpp"

using phys::Real;

namespace {

/// The reference answer: test every pair (the old O(n^2) loop). A pair needs at least one
/// active body.
std::vector<phys::BodyPair> brute_force(const std::vector<phys::AABB>& boxes,
                                        const std::vector<std::uint8_t>& active) {
    std::vector<phys::BodyPair> out;
    for (phys::BodyId i = 0; i < boxes.size(); ++i) {
        for (phys::BodyId j = i + 1; j < boxes.size(); ++j) {
            if ((active[i] != 0 || active[j] != 0) && phys::overlaps(boxes[i], boxes[j])) {
                out.push_back({i, j});
            }
        }
    }
    return out;
}

}  // namespace

TEST_CASE("Sort and sweep finds exactly the brute-force pairs", "[broad_phase]") {
    std::mt19937 rng(1234);  // fixed seed: the test is random but repeatable
    std::uniform_real_distribution<Real> pos(-10, 10);
    std::uniform_real_distribution<Real> size(Real(0.1), Real(2));
    std::uniform_int_distribution<int> percent(0, 99);

    std::vector<phys::Body> bodies;
    for (int i = 0; i < 300; ++i) {
        phys::Body b = i % 2 == 0
                           ? phys::make_body(phys::Sphere{size(rng)}, 1)
                           : phys::make_body(phys::Box{{size(rng), size(rng), size(rng)}}, 1);
        b.position = {pos(rng), pos(rng) * Real(0.2), pos(rng)};
        b.orientation = phys::from_axis_angle(phys::Vec3{0, 1, 0}, pos(rng));
        bodies.push_back(b);
    }
    // One huge "floor" that overlaps everything, like a real scene.
    bodies.push_back(phys::make_body(phys::Box{{50, Real(0.5), 50}}, 0));

    phys::SweepAndPrune sap;
    std::vector<phys::BodyPair> pairs;
    std::vector<phys::AABB> boxes(bodies.size());
    std::vector<std::uint8_t> active(bodies.size(), 1);
    active.back() = 0;  // the floor is static

    // Several frames: active bodies move a little (insertion-sort path), and every few
    // frames bodies switch between active and inactive (rebuild path), like falling asleep.
    for (int frame = 0; frame < 12; ++frame) {
        if (frame % 3 == 2) {
            for (std::size_t i = 0; i + 1 < bodies.size(); ++i) {
                if (percent(rng) < 20) active[i] = active[i] != 0 ? 0 : 1;
            }
        }
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            if (active[i] != 0) bodies[i].position.x += pos(rng) * Real(0.05);
            boxes[i] = phys::aabb_of(bodies[i]);
        }
        sap.find_pairs(boxes, active, false, pairs);
        CHECK(pairs == brute_force(boxes, active));
    }

    // Everything inactive: no pairs at all.
    std::ranges::fill(active, std::uint8_t{0});
    sap.find_pairs(boxes, active, false, pairs);
    CHECK(pairs.empty());
}
