#include <random>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "phys/aabb.hpp"
#include "phys/body.hpp"
#include "phys/broad_phase.hpp"
#include "phys/math/quat.hpp"

using phys::Real;

namespace {

/// The reference answer: test every pair (the old O(n^2) loop).
std::vector<phys::BodyPair> brute_force(const std::vector<phys::AABB>& boxes,
                                        const std::vector<phys::Body>& bodies) {
    std::vector<phys::BodyPair> out;
    for (phys::BodyId i = 0; i < boxes.size(); ++i) {
        for (phys::BodyId j = i + 1; j < boxes.size(); ++j) {
            const bool both_static =
                bodies[i].inverse_mass <= Real(0) && bodies[j].inverse_mass <= Real(0);
            if (!both_static && phys::overlaps(boxes[i], boxes[j])) out.push_back({i, j});
        }
    }
    return out;
}

}  // namespace

TEST_CASE("Sort and sweep finds exactly the brute-force pairs", "[broad_phase]") {
    std::mt19937 rng(1234);  // fixed seed: the test is random but repeatable
    std::uniform_real_distribution<Real> pos(-10, 10);
    std::uniform_real_distribution<Real> size(Real(0.1), Real(2));

    std::vector<phys::Body> bodies;
    for (int i = 0; i < 300; ++i) {
        const Real mass = i % 10 == 0 ? Real(0) : Real(1);  // some static bodies too
        phys::Body b = i % 2 == 0
                           ? phys::make_body(phys::Sphere{size(rng)}, mass)
                           : phys::make_body(phys::Box{{size(rng), size(rng), size(rng)}}, mass);
        b.position = {pos(rng), pos(rng) * Real(0.2), pos(rng)};
        b.orientation = phys::from_axis_angle(phys::Vec3{0, 1, 0}, pos(rng));
        bodies.push_back(b);
    }

    phys::SweepAndPrune sap;
    std::vector<phys::BodyPair> pairs;
    std::vector<phys::AABB> boxes(bodies.size());

    // Several frames with small moves, to exercise the insertion-sort (coherent) path too.
    for (int frame = 0; frame < 5; ++frame) {
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            bodies[i].position.x += pos(rng) * Real(0.05);
            boxes[i] = phys::aabb_of(bodies[i]);
        }
        sap.find_pairs(boxes, bodies, pairs);
        CHECK(pairs == brute_force(boxes, bodies));
    }
}
