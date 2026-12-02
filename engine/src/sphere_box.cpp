#include <algorithm>
#include <cmath>

#include "phys/collision.hpp"

namespace phys {

// ============================================================================
//  YOUR TURN #3: sphere vs box. Tests: tests/test_collision.cpp (hidden by "[.todo]").
//
//  THE IDEA: the point of the box CLOSEST to the sphere's center decides everything. If that
//  closest point is within one radius of the center, the sphere touches the box. Finding the
//  closest point is easy in the box's OWN coordinates, where the box is unrotated and
//  centered at the origin: just clamp the sphere's center into the box's range.
//
//  STEPS (the sphere is body A, the box is body B; the normal must point sphere -> box):
//
//   1. Get the shapes:
//          const Real radius = std::get<Sphere>(sphere.shape).radius;
//          const Vec3 half   = std::get<Box>(box.shape).half_extents;
//
//   2. Move the sphere's center into the box's local frame. Subtract the box position, then
//      undo the box's rotation. You have the tool for undoing a rotation: conjugate().
//          const Vec3 center = rotate(conjugate(box.orientation), sphere.position - box.position);
//
//   3. Closest point on the box (still in local frame): clamp each coordinate of `center`
//      into [-half.x, half.x], [-half.y, half.y], [-half.z, half.z]. Use std::clamp.
//
//   4. diff = center - closest. If length_squared(diff) > radius * radius, they don't touch:
//      return std::nullopt.
//
//   5. NORMAL CASE (the center is outside the box, so diff is not ~0):
//         dist  = length(diff)
//         depth = radius - dist
//         The direction from the box's surface TOWARD the sphere is diff / dist (local frame).
//         Rotate it to the world frame: rotate(box.orientation, diff / dist). Call it `out`.
//         The manifold normal points sphere -> box, so it is -out.
//         Contact point (world) = box.position + rotate(box.orientation, closest)
//
//   6. DEEP CASE (the sphere's center is INSIDE the box, so diff is ~0 and the direction is
//      undefined; treat length_squared(diff) < 1e-12 as inside): push out through the
//      nearest face. For each axis, the distance to that face is half_i - |center_i|. Pick
//      the axis with the SMALLEST distance `d_min`.
//         out (local)  = a unit vector along that axis, with the sign of center_i
//                        (if center_i is exactly 0, pick +)
//         depth        = radius + d_min
//         normal       = -rotate(box.orientation, out)
//         contact point = the spot on that face: closest, but with that axis's coordinate set
//                         to sign * half_i, then transformed to world as in step 5.
//
//   7. Fill a Manifold and return it:
//          Manifold m;
//          m.normal = ...;
//          m.add(point, depth);
//          return m;
//
//  Unused `box` and `sphere` markers below can be deleted once you use the parameters.
// ============================================================================
std::optional<Manifold> collide_sphere_box(const Body& sphere, const Body& box) {
    // --- Steps 1-4 (your code): find the point of the box closest to the sphere's center ---

    const Real radius = std::get<Sphere>(sphere.shape).radius;
    const Vec3 half = std::get<Box>(box.shape).half_extents;

    // Sphere center in the BOX's own frame: subtract the box position, then undo its rotation.
    // In this frame the box is axis-aligned and centered at the origin, which makes
    // "closest point" a simple per-axis clamp.
    const Vec3 center = rotate(conjugate(box.orientation), sphere.position - box.position);

    const Vec3 closest{std::clamp(center.x, -half.x, half.x), std::clamp(center.y, -half.y, half.y),
                       std::clamp(center.z, -half.z, half.z)};

    // `diff` runs from the box's surface point to the sphere's center. It has zero length
    // exactly when the center is inside the box (clamping changed nothing).
    const Vec3 diff = center - closest;
    const Real dist2 = length_squared(diff);

    // Closest point farther away than one radius: the sphere doesn't reach the box.
    if (dist2 > radius * radius) {
        return std::nullopt;
    }

    Manifold m;

    // --- Step 5: NORMAL CASE, the sphere's center is outside the box ---
    if (dist2 > Real(1e-12)) {
        const Real dist = std::sqrt(dist2);
        const Real depth = radius - dist;  // how far the sphere pokes into the box

        // diff / dist is a unit vector from the box toward the sphere, in the box frame.
        // Rotate it back into world space.
        const Vec3 out = rotate(box.orientation, diff * (Real(1) / dist));

        // Manifold convention: the normal points from A (the sphere) to B (the box),
        // the opposite of `out`.
        m.normal = -out;

        // Contact point: the closest point on the box's surface, moved to world space.
        m.add(box.position + rotate(box.orientation, closest), depth);
        return m;
    }

    // --- Step 6: DEEP CASE, the sphere's center is INSIDE the box ---
    // Now diff is zero, so it can't tell us a direction. Instead push the sphere out through
    // the NEAREST face. The distance from the center to the face on each axis is
    // half_i - |center_i|; take the axis where that is smallest.
    const Real gap_x = half.x - std::abs(center.x);
    const Real gap_y = half.y - std::abs(center.y);
    const Real gap_z = half.z - std::abs(center.z);

    Vec3 out_local{};          // unit vector, in the box frame, pointing out through that face
    Vec3 face_point = center;  // the spot on that face, in the box frame
    Real gap = gap_x;
    if (gap_x <= gap_y && gap_x <= gap_z) {
        const Real sign = center.x < 0 ? Real(-1) : Real(1);  // exactly 0 counts as +
        out_local = Vec3{sign, 0, 0};
        face_point.x = sign * half.x;
        gap = gap_x;
    } else if (gap_y <= gap_z) {
        const Real sign = center.y < 0 ? Real(-1) : Real(1);
        out_local = Vec3{0, sign, 0};
        face_point.y = sign * half.y;
        gap = gap_y;
    } else {
        const Real sign = center.z < 0 ? Real(-1) : Real(1);
        out_local = Vec3{0, 0, sign};
        face_point.z = sign * half.z;
        gap = gap_z;
    }

    // To get out, the sphere's center must travel `gap` to reach the face, and then a further
    // `radius` so that the whole sphere clears it: that is the penetration depth.
    m.normal = -rotate(box.orientation, out_local);
    m.add(box.position + rotate(box.orientation, face_point), radius + gap);
    return m;
}

}  // namespace phys
