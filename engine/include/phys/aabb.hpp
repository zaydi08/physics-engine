#pragma once

#include <algorithm>
#include <cmath>

#include "phys/body.hpp"
#include "phys/config.hpp"
#include "phys/math/mat3.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

// ============================================================================
//  BACKGROUND: what is an AABB and why do we want one?
//
//  Checking whether two shapes really collide is expensive (rotating boxes, 15 axis tests...).
//  An AABB, an "axis-aligned bounding box", is the smallest box with faces parallel to the
//  world axes that completely contains a shape. Comparing two AABBs costs six comparisons.
//  So the engine asks the cheap question first: "do the bounding boxes overlap?" If not, the
//  shapes cannot possibly touch, and we skip the expensive test. This cheap-test-first idea
//  is called the BROAD PHASE (Milestone 5 builds a whole acceleration structure around it).
// ============================================================================

/// An axis-aligned box described by its two opposite corners: `min` has the smallest x, y, z
/// and `max` has the largest.
struct AABB {
    Vec3 min{};
    Vec3 max{};
};

/// WORKED EXAMPLE: the AABB of any body, in world space.
///
/// A sphere is easy: its center plus or minus the radius on every axis.
///
/// A rotated box is more interesting. Its rotated corners can stick out in new directions,
/// so we ask: how far does the box reach along the world x axis? Look at row 0 of the
/// rotation matrix R: the box's three local axes contribute |R[0][0]|*hx + |R[0][1]|*hy +
/// |R[0][2]|*hz. (The absolute values are because the box reaches equally far in both
/// directions, whichever way an axis is pointing.) Rows 1 and 2 give y and z.
[[nodiscard]] inline AABB aabb_of(const Body& body) {
    const Vec3 extent =
        std::visit(Overloaded{
                       [](const Sphere& s) { return Vec3{s.radius, s.radius, s.radius}; },
                       [&body](const Box& box) {
                           const Mat3 r = to_matrix(body.orientation);
                           const Vec3& h = box.half_extents;
                           return Vec3{
                               std::abs(r.m[0][0]) * h.x + std::abs(r.m[0][1]) * h.y +
                                   std::abs(r.m[0][2]) * h.z,
                               std::abs(r.m[1][0]) * h.x + std::abs(r.m[1][1]) * h.y +
                                   std::abs(r.m[1][2]) * h.z,
                               std::abs(r.m[2][0]) * h.x + std::abs(r.m[2][1]) * h.y +
                                   std::abs(r.m[2][2]) * h.z,
                           };
                       },
                   },
                   body.shape);
    return AABB{body.position - extent, body.position + extent};
}

// ============================================================================
//  YOUR TURN #1 and #2. Tests: tests/test_aabb.cpp (hidden by "[.todo]").
// ============================================================================

/// TODO(you) #1: Do the two boxes overlap (or touch)?
///
/// Two boxes overlap exactly when their "shadows" overlap on ALL THREE axes. If there is a
/// gap on even ONE axis, they are apart. On one axis the shadows [a.min, a.max] and
/// [b.min, b.max] overlap when:
///        a.min <= b.max   AND   b.min <= a.max
/// Return true only if that holds for x, y and z. (Use <= so boxes that exactly touch count.)
/// Hint: it's one `return` with six comparisons joined by &&.
[[nodiscard]] inline bool overlaps(const AABB& a, const AABB& b) noexcept {
    return a.min.x <= b.max.x && a.min.y <= b.max.y && a.min.z <= b.max.z && b.min.x <= a.max.x &&
           b.min.y <= a.max.y && b.min.z <= a.max.z;
}

/// TODO(you) #2: The smallest AABB that contains both `a` and `b`.
/// For `min`, take the smaller of each component of a.min and b.min (std::min on x, y, z).
/// For `max`, take the larger of each component (std::max). This is how the broad phase in
/// Milestone 5 will grow groups of bodies into bigger and bigger boxes.
[[nodiscard]] inline AABB merged(const AABB& a, const AABB& b) noexcept {
    return {{std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y), std::min(a.min.z, b.min.z)},
            {std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y), std::max(a.max.z, b.max.z)}};
}

}  // namespace phys
