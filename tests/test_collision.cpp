#include <array>
#include <numbers>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "phys/collision.hpp"

using Catch::Matchers::WithinAbs;
using phys::Body;
using phys::Manifold;
using phys::Quat;
using phys::Real;
using phys::Vec3;

namespace {

constexpr double kEps = 1e-4;

void check_vec(const Vec3& actual, const Vec3& expected, double eps = kEps) {
    CHECK_THAT(actual.x, WithinAbs(expected.x, eps));
    CHECK_THAT(actual.y, WithinAbs(expected.y, eps));
    CHECK_THAT(actual.z, WithinAbs(expected.z, eps));
}

Body sphere_at(Vec3 position, Real radius) {
    return phys::make_body(phys::Sphere{radius}, 1, position);
}

Body box_at(Vec3 position, Vec3 half, Quat orientation = Quat::identity()) {
    Body b = phys::make_body(phys::Box{half}, 1, position);
    b.orientation = orientation;
    return b;
}

constexpr Real kHalfPi = std::numbers::pi_v<Real> / 2;
constexpr Real kQuarterPi = std::numbers::pi_v<Real> / 4;

}  // namespace

// ---------------------------------------------------------------------------
//  Run now: sphere vs sphere (the worked example) and the dispatcher.
// ---------------------------------------------------------------------------

TEST_CASE("Sphere vs sphere: overlapping", "[collision]") {
    const Body a = sphere_at({0, 0, 0}, 1);
    const Body b = sphere_at({Real(1.5), 0, 0}, 1);
    const auto m = phys::collide_sphere_sphere(a, b);
    REQUIRE(m.has_value());
    check_vec(m->normal, Vec3{1, 0, 0});  // from A toward B
    REQUIRE(m->count == 1);
    CHECK_THAT(m->contacts[0].depth, WithinAbs(0.5, kEps));
    check_vec(m->contacts[0].point, Vec3{Real(0.75), 0, 0});  // middle of the overlap
}

TEST_CASE("Sphere vs sphere: apart, touching, and concentric", "[collision]") {
    const Body a = sphere_at({0, 0, 0}, 1);
    CHECK_FALSE(phys::collide_sphere_sphere(a, sphere_at({Real(2.5), 0, 0}, 1)).has_value());

    // Exactly touching counts as a (zero-depth) contact.
    const auto touching = phys::collide_sphere_sphere(a, sphere_at({2, 0, 0}, 1));
    REQUIRE(touching.has_value());
    CHECK_THAT(touching->contacts[0].depth, WithinAbs(0.0, kEps));

    // Same center: no direction exists, so the code must pick one and stay finite.
    const auto same = phys::collide_sphere_sphere(a, sphere_at({0, 0, 0}, 1));
    REQUIRE(same.has_value());
    check_vec(same->normal, Vec3{0, 1, 0});
    CHECK_THAT(same->contacts[0].depth, WithinAbs(2.0, kEps));
}

TEST_CASE("Normal always points from A to B", "[collision]") {
    const Body a = sphere_at({0, 0, 0}, 1);
    const Body below = sphere_at({0, Real(-1.5), 0}, 1);
    check_vec(phys::collide_sphere_sphere(a, below)->normal, Vec3{0, -1, 0});
    check_vec(phys::collide_sphere_sphere(below, a)->normal, Vec3{0, 1, 0});
}

TEST_CASE("collide() dispatches sphere pairs", "[collision]") {
    const Body a = sphere_at({0, 0, 0}, 1);
    const Body b = sphere_at({Real(1.5), 0, 0}, 1);
    const auto m = phys::collide(a, b);
    REQUIRE(m.has_value());
    check_vec(m->normal, Vec3{1, 0, 0});
}

TEST_CASE("Manifold keeps at most kMaxContacts points", "[collision]") {
    Manifold m;
    for (int i = 0; i < 20; ++i) m.add({}, 1);
    CHECK(m.count == Manifold::kMaxContacts);
    CHECK(m.points().size() == Manifold::kMaxContacts);
}

// ---------------------------------------------------------------------------
//  YOUR TESTS: hidden by [.todo]. Delete "[.todo]" from one to turn it on.
// ---------------------------------------------------------------------------

TEST_CASE("#3a sphere vs box: face contact", "[collision][.todo]") {
    const Body cube = box_at({0, 0, 0}, {Real(0.5), Real(0.5), Real(0.5)});

    const auto m = phys::collide_sphere_box(sphere_at({Real(0.9), 0, 0}, Real(0.5)), cube);
    REQUIRE(m.has_value());
    check_vec(m->normal, Vec3{-1, 0, 0});  // from the sphere toward the box
    REQUIRE(m->count == 1);
    CHECK_THAT(m->contacts[0].depth, WithinAbs(0.1, kEps));
    check_vec(m->contacts[0].point, Vec3{Real(0.5), 0, 0});  // on the box surface

    CHECK_FALSE(
        phys::collide_sphere_box(sphere_at({Real(1.2), 0, 0}, Real(0.5)), cube).has_value());
}

TEST_CASE("#3b sphere vs box: rotated box", "[collision][.todo]") {
    // A 2x1x1 box turned 90 degrees about Z: its long side now runs along Y, spanning -1..1.
    const Body b =
        box_at({0, 0, 0}, {1, Real(0.5), Real(0.5)}, phys::from_axis_angle(Vec3{0, 0, 1}, kHalfPi));

    const auto m = phys::collide_sphere_box(sphere_at({0, Real(1.3), 0}, Real(0.5)), b);
    REQUIRE(m.has_value());
    check_vec(m->normal, Vec3{0, -1, 0});
    CHECK_THAT(m->contacts[0].depth, WithinAbs(0.2, kEps));
    check_vec(m->contacts[0].point, Vec3{0, 1, 0});

    // If rotation were ignored, this sphere (at x = 1.3) would wrongly hit the un-turned box.
    CHECK_FALSE(phys::collide_sphere_box(sphere_at({Real(1.3), 0, 0}, Real(0.5)), b).has_value());
}

TEST_CASE("#3c sphere vs box: corner and deep inside", "[collision][.todo]") {
    const Body cube = box_at({0, 0, 0}, {Real(0.5), Real(0.5), Real(0.5)});

    // Near a corner the closest point is the corner itself (0.5, 0.5, 0).
    const auto corner =
        phys::collide_sphere_box(sphere_at({Real(0.8), Real(0.8), 0}, Real(0.5)), cube);
    REQUIRE(corner.has_value());
    const Real r = std::numbers::sqrt2_v<Real> / 2;
    check_vec(corner->normal, Vec3{-r, -r, 0});
    CHECK_THAT(corner->contacts[0].depth, WithinAbs(0.5 - 0.3 * std::numbers::sqrt2, kEps));
    check_vec(corner->contacts[0].point, Vec3{Real(0.5), Real(0.5), 0});

    // The sphere's center is INSIDE the box: push out through the nearest face (+x here).
    const auto inside = phys::collide_sphere_box(sphere_at({Real(0.4), 0, 0}, Real(0.25)), cube);
    REQUIRE(inside.has_value());
    check_vec(inside->normal, Vec3{-1, 0, 0});
    CHECK_THAT(inside->contacts[0].depth, WithinAbs(0.35, kEps));
    check_vec(inside->contacts[0].point, Vec3{Real(0.5), 0, 0});
}

TEST_CASE("#3d box vs sphere flips the normal", "[collision][.todo]") {
    const Body cube = box_at({0, 0, 0}, {Real(0.5), Real(0.5), Real(0.5)});
    const Body ball = sphere_at({Real(0.9), 0, 0}, Real(0.5));

    const auto sphere_first = phys::collide(ball, cube);
    const auto box_first = phys::collide(cube, ball);
    REQUIRE(sphere_first.has_value());
    REQUIRE(box_first.has_value());
    check_vec(sphere_first->normal, Vec3{-1, 0, 0});  // sphere -> box
    check_vec(box_first->normal, Vec3{1, 0, 0});      // box -> sphere
}

TEST_CASE("#4 box projection radius", "[collision][.todo]") {
    const Vec3 half{1, 2, 3};
    const std::array<Vec3, 3> axes{Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};

    CHECK_THAT(phys::box_projection_radius(half, axes, Vec3{1, 0, 0}), WithinAbs(1.0, kEps));
    CHECK_THAT(phys::box_projection_radius(half, axes, Vec3{0, 1, 0}), WithinAbs(2.0, kEps));
    CHECK_THAT(phys::box_projection_radius(half, axes, Vec3{0, 0, 1}), WithinAbs(3.0, kEps));
    // Negative directions give the same radius (it's a length).
    CHECK_THAT(phys::box_projection_radius(half, axes, Vec3{0, -1, 0}), WithinAbs(2.0, kEps));

    // Along the diagonal (1,1,0)/sqrt2 the box reaches (1 + 2)/sqrt2.
    const Real s = std::numbers::sqrt2_v<Real> / 2;
    CHECK_THAT(phys::box_projection_radius(half, axes, Vec3{s, s, 0}), WithinAbs(3.0 * s, kEps));

    // Turn the box 90 degrees about Z: local x -> world y, local y -> world -x.
    const std::array<Vec3, 3> turned{Vec3{0, 1, 0}, Vec3{-1, 0, 0}, Vec3{0, 0, 1}};
    CHECK_THAT(phys::box_projection_radius(half, turned, Vec3{1, 0, 0}), WithinAbs(2.0, kEps));
    CHECK_THAT(phys::box_projection_radius(half, turned, Vec3{0, 1, 0}), WithinAbs(1.0, kEps));
}

// ---- Box vs box: these need YOUR #4 (box_projection_radius) to work. ----

TEST_CASE("#5a box vs box: separated and touching", "[collision][.todo]") {
    const Vec3 h{Real(0.5), Real(0.5), Real(0.5)};
    const Body a = box_at({0, 0, 0}, h);

    CHECK_FALSE(phys::collide(a, box_at({Real(1.1), 0, 0}, h)).has_value());
    CHECK_FALSE(phys::collide(a, box_at({0, Real(-1.1), 0}, h)).has_value());
    CHECK_FALSE(phys::collide(a, box_at({Real(2), Real(2), Real(2)}, h)).has_value());
}

TEST_CASE("#5b box vs box: face on face", "[collision][.todo]") {
    const Vec3 h{Real(0.5), Real(0.5), Real(0.5)};
    const Body a = box_at({0, 0, 0}, h);
    const Body b = box_at({Real(0.9), 0, 0}, h);  // overlapping by 0.1 along x

    const auto m = phys::collide(a, b);
    REQUIRE(m.has_value());
    check_vec(m->normal, Vec3{1, 0, 0});
    // Four corners of B's near face are inside A.
    REQUIRE(m->count == 4);
    for (const phys::Contact& c : m->points()) {
        CHECK_THAT(c.depth, WithinAbs(0.1, kEps));
        CHECK_THAT(c.point.x, WithinAbs(0.4, kEps));
        CHECK_THAT(std::abs(c.point.y), WithinAbs(0.5, kEps));
        CHECK_THAT(std::abs(c.point.z), WithinAbs(0.5, kEps));
    }

    // Swapping the arguments flips the normal but finds the same overlap.
    const auto swapped = phys::collide(b, a);
    REQUIRE(swapped.has_value());
    check_vec(swapped->normal, Vec3{-1, 0, 0});
    REQUIRE(swapped->count == 4);
    CHECK_THAT(swapped->contacts[0].depth, WithinAbs(0.1, kEps));
}

TEST_CASE("#5c box vs box: resting on top, and one rotated corner", "[collision][.todo]") {
    const Vec3 h{Real(0.5), Real(0.5), Real(0.5)};
    const Body floor = box_at({0, 0, 0}, h);

    const auto stacked = phys::collide(floor, box_at({0, Real(0.95), 0}, h));
    REQUIRE(stacked.has_value());
    check_vec(stacked->normal, Vec3{0, 1, 0});
    CHECK_THAT(stacked->contacts[0].depth, WithinAbs(0.05, kEps));

    // B turned 45 degrees about Z pokes a corner edge into A's +x face.
    const Body diamond =
        box_at({Real(1.2), 0, 0}, h, phys::from_axis_angle(Vec3{0, 0, 1}, kQuarterPi));
    const auto corner = phys::collide(floor, diamond);
    REQUIRE(corner.has_value());
    check_vec(corner->normal, Vec3{1, 0, 0});
    const Real depth = Real(0.5) - (Real(1.2) - std::numbers::sqrt2_v<Real> / 2);
    CHECK_THAT(corner->contacts[0].depth, WithinAbs(depth, kEps));
    REQUIRE(corner->count == 2);  // the pointing edge runs along z, so two corners touch
    CHECK_THAT(corner->contacts[0].point.x, WithinAbs(0.5 - depth, kEps));
}

TEST_CASE("#5d box vs box: edge against edge", "[collision][.todo]") {
    const Vec3 h{Real(0.5), Real(0.5), Real(0.5)};
    // A: turned 45 deg about X, so an edge parallel to X points up (top edge at y = 0.7071).
    const Body a = box_at({0, 0, 0}, h, phys::from_axis_angle(Vec3{1, 0, 0}, kQuarterPi));
    // B: turned 45 deg about Z, so an edge parallel to Z points down (bottom edge at 0.6929).
    const Body b = box_at({0, Real(1.4), 0}, h, phys::from_axis_angle(Vec3{0, 0, 1}, kQuarterPi));

    const auto m = phys::collide(a, b);
    REQUIRE(m.has_value());
    check_vec(m->normal, Vec3{0, 1, 0}, 1e-3);
    REQUIRE(m->count == 1);
    CHECK_THAT(m->contacts[0].depth, WithinAbs(0.0142, 1e-3));
    check_vec(m->contacts[0].point, Vec3{0, Real(0.7), 0}, 1e-3);
}

TEST_CASE("#5e box vs box: swapping A and B gives a consistent answer", "[collision][.todo]") {
    struct Pose {
        Vec3 pos;
        Vec3 half;
        Vec3 axis;
        Real angle;
    };
    // Pairs of oddly sized, oddly turned boxes at distances where some overlap and some don't.
    const std::array<std::array<Pose, 2>, 5> cases{{
        {{{{0, 0, 0}, {Real(0.5), Real(0.7), Real(0.4)}, {1, 2, 3}, Real(0.7)},
          {{Real(0.9), Real(0.4), Real(-0.2)},
           {Real(0.6), Real(0.3), Real(0.5)},
           {3, -1, 2},
           Real(1.1)}}},
        {{{{0, 0, 0}, {1, Real(0.2), Real(0.2)}, {0, 0, 1}, Real(0.3)},
          {{Real(0.2), Real(0.1), Real(0.05)}, {Real(0.2), 1, Real(0.2)}, {0, 0, 1}, Real(0.3)}}},
        {{{{0, 0, 0}, {Real(0.5), Real(0.5), Real(0.5)}, {1, 1, 0}, Real(0.5)},
          {{Real(1.3), Real(1.3), Real(0.1)},
           {Real(0.5), Real(0.5), Real(0.5)},
           {0, 1, 1},
           Real(0.9)}}},
        {{{{0, 0, 0}, {Real(0.4), Real(0.9), Real(0.3)}, {2, 1, 0}, Real(1.3)},
          {{Real(2.5), 0, 0}, {Real(0.4), Real(0.9), Real(0.3)}, {2, 1, 0}, Real(0.2)}}},
        {{{{0, 0, 0}, {Real(0.6), Real(0.6), Real(0.6)}, {1, 0, 1}, Real(0.8)},
          {{Real(0.5), Real(-0.8), Real(0.3)},
           {Real(0.3), Real(0.6), Real(0.9)},
           {1, 1, 1},
           Real(2.0)}}},
    }};

    for (const auto& c : cases) {
        const Body a = box_at(c[0].pos, c[0].half, phys::from_axis_angle(c[0].axis, c[0].angle));
        const Body b = box_at(c[1].pos, c[1].half, phys::from_axis_angle(c[1].axis, c[1].angle));
        const auto ab = phys::collide(a, b);
        const auto ba = phys::collide(b, a);
        REQUIRE(ab.has_value() == ba.has_value());
        if (ab) {
            // The same overlap and the opposite normal, whichever box is called A.
            CHECK_THAT(ab->contacts[0].depth, WithinAbs(ba->contacts[0].depth, 1e-3));
            check_vec(ab->normal, -ba->normal, 1e-3);
            CHECK(ab->count >= 1);
        }
    }
}
