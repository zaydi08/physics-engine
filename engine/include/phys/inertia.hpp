#pragma once

#include <concepts>

#include "phys/config.hpp"
#include "phys/math/mat3.hpp"
#include "phys/math/quat.hpp"
#include "phys/math/vec3.hpp"
#include "phys/shape.hpp"

namespace phys {

// ============================================================================
//  BACKGROUND: what is an inertia tensor?
//
//  Mass says how hard it is to PUSH an object. For SPINNING, how hard it is depends on how
//  the mass is spread out AND which axis you spin around: a long stick is easy to spin
//  along its length and hard to spin end-over-end. A single number can't capture that, so we
//  use a 3x3 matrix, the INERTIA TENSOR `I`:
//
//        angular momentum   L = I * omega        (compare: momentum = mass * velocity)
//
//  For a symmetric shape centered on its position, in the shape's OWN coordinates, `I` is
//  DIAGONAL: three numbers on the diagonal, zeros elsewhere. Those numbers are how hard it
//  is to spin around the x, y and z axes. Once the body rotates, the matrix must be rotated
//  too (see rotate_inertia below).
// ============================================================================

// ============================================================================
//  YOUR TURN #1-#3. Tests: tests/test_inertia.cpp (hidden by "[.todo]").
// ============================================================================

/// TODO(you) #1: Inertia tensor of a SOLID SPHERE with the given mass and radius.
/// Every sphere axis is the same, so the diagonal has the same value three times:
///        I = (2/5) * mass * radius^2
/// Return a Mat3T with that value at [0][0], [1][1] and [2][2] and ZEROS elsewhere.
/// Careful: Mat3T starts as the identity (ones on the diagonal), so build the matrix
/// explicitly: Mat3T<T>{{{a, 0, 0}, {0, a, 0}, {0, 0, a}}}
template <std::floating_point T>
[[nodiscard]] constexpr Mat3T<T> sphere_inertia(T mass, T radius) noexcept {
    T i = T(2) / T(5) * mass * radius * radius;
    return {{{i, 0, 0}, {0, i, 0}, {0, 0, i}}};  // TODO
}

/// TODO(you) #2: Inertia tensor of a SOLID BOX with the given mass and half extents
/// (hx, hy, hz). With FULL side lengths lx = 2*hx, ly = 2*hy, lz = 2*hz:
///        Ixx = mass/12 * (ly^2 + lz^2)      spinning around x: the y and z sizes matter
///        Iyy = mass/12 * (lx^2 + lz^2)
///        Izz = mass/12 * (lx^2 + ly^2)
/// The off-diagonal entries are 0. Sanity check: a cube should give three equal numbers.
template <std::floating_point T>
[[nodiscard]] constexpr Mat3T<T> box_inertia(T mass, const Vec3T<T>& half_extents) noexcept {
    T n = half_extents.x * half_extents.x + half_extents.y * half_extents.y +
          half_extents.z * half_extents.z;
    return {{{mass * (n - half_extents.x * half_extents.x) / 3, 0, 0},
             {0, mass * (n - half_extents.y * half_extents.y) / 3, 0},
             {0, 0, mass * (n - half_extents.z * half_extents.z) / 3}}};
}

/// TODO(you) #3: Rotate an inertia tensor into world space.
/// `local` is the tensor in the body's own axes. Once the body is rotated by `q`, the tensor
/// in WORLD axes is:
///        I_world = R * I_local * transpose(R)          where R = to_matrix(q)
/// Use the functions you wrote: to_matrix, transpose, and matrix * matrix.
/// This works for the inverse tensor too: rotate_inertia(inverse_local, q) is the world-space
/// inverse. (Why does this formula work? A rotation matrix's transpose is its inverse, so
/// it is "rotate into body space, apply I, rotate back": transpose(R) is applied FIRST.)
template <std::floating_point T>
[[nodiscard]] constexpr Mat3T<T> rotate_inertia(const Mat3T<T>& local, const QuatT<T>& q) noexcept {
    const Mat3T<T> r = to_matrix(q);
    return r * local * transpose(r);  // TODO
}

// ============================================================================
//  Written for you: picks the right formula for each shape.
// ============================================================================

/// WORKED EXAMPLE: inertia tensor (body space) for any Shape, using std::visit again.
[[nodiscard]] inline Mat3 compute_inertia(const Shape& shape, Real mass) {
    return std::visit(Overloaded{
                          [mass](const Sphere& s) { return sphere_inertia(mass, s.radius); },
                          [mass](const Box& b) { return box_inertia(mass, b.half_extents); },
                      },
                      shape);
}

}  // namespace phys
   // namespace phys
