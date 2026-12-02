#pragma once

#include <array>
#include <optional>

#include "phys/body.hpp"
#include "phys/config.hpp"
#include "phys/contact.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

/// Narrow-phase collision test for any two bodies. Returns std::nullopt when they don't
/// touch, otherwise a Manifold whose normal points from `a` toward `b`.
///
/// This picks the right algorithm for the pair of shapes using std::visit on BOTH shapes:
///     sphere-sphere:  collide_sphere_sphere   (written for you, a worked example)
///     sphere-box:     collide_sphere_box      (YOUR #3, in src/sphere_box.cpp)
///     box-box:        collide_box_box         (written for you: SAT, uses YOUR #4)
[[nodiscard]] std::optional<Manifold> collide(const Body& a, const Body& b);

/// Both bodies must hold a Sphere.
[[nodiscard]] std::optional<Manifold> collide_sphere_sphere(const Body& a, const Body& b);

/// `sphere` must hold a Sphere and `box` a Box. The returned normal points from the SPHERE
/// toward the BOX. YOUR #3: implemented in src/sphere_box.cpp.
[[nodiscard]] std::optional<Manifold> collide_sphere_box(const Body& sphere, const Body& box);

/// Both bodies must hold a Box. Separating Axis Theorem; see src/collision.cpp.
[[nodiscard]] std::optional<Manifold> collide_box_box(const Body& a, const Body& b);

// ============================================================================
//  YOUR TURN #4. Tests: tests/test_collision.cpp (hidden by "[.todo]").
//
//  BACKGROUND, the Separating Axis Theorem (SAT): two convex shapes do NOT overlap if and
//  only if you can find a direction (an "axis") along which their SHADOWS don't overlap.
//  Picture shining a light along an axis onto a wall: each box casts a shadow that is a
//  segment on that line. If the two segments have a gap, the boxes are apart. For two boxes
//  it is enough to test 15 axes: each box's 3 face directions, plus the 9 directions you get
//  from crossing one edge direction of A with one of B. collide_box_box does that loop; the
//  one measurement it needs, "how long is a box's shadow?", is your function.
// ============================================================================

/// TODO(you) #4: How far a box reaches in each direction along `direction`, measured from
/// the box center. This is HALF the length of the box's shadow on that axis.
///
/// `axes` are the box's three local axes expressed in world space (unit vectors,
/// perpendicular to each other); `half_extents` are the half sizes along those axes. Each
/// local axis contributes the part of its reach that points along `direction`:
///
///     radius = half_extents.x * |dot(direction, axes[0])|
///            + half_extents.y * |dot(direction, axes[1])|
///            + half_extents.z * |dot(direction, axes[2])|
///
/// (Absolute values, because the box reaches the same distance in both ways along each axis.)
/// `direction` is a unit vector.
/// Sanity check: an unrotated box (axes = x, y, z) viewed along x has radius = half_extents.x.
[[nodiscard]] inline Real box_projection_radius(const Vec3& half_extents,
                                                const std::array<Vec3, 3>& axes,
                                                const Vec3& direction) noexcept {
    return half_extents.x * std::abs(dot(direction, axes[0])) +
           half_extents.y * std::abs(dot(direction, axes[1])) +
           half_extents.z * std::abs(dot(direction, axes[2]));
}

}  // namespace phys
