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
std::optional<Manifold> collide_sphere_box([[maybe_unused]] const Body& sphere,
                                           [[maybe_unused]] const Body& box) {
    return std::nullopt;  // TODO
}

}  // namespace phys
