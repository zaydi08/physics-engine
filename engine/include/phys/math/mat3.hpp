#pragma once

#include <cmath>
#include <concepts>
#include <optional>

#include "phys/config.hpp"
#include "phys/math/quat.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

/// 3x3 matrix, stored row by row: m[row][col].
///
///     | m[0][0] m[0][1] m[0][2] |
///     | m[1][0] m[1][1] m[1][2] |
///     | m[2][0] m[2][1] m[2][2] |
///
/// What it's for: (1) rotating vectors (a rotation matrix), and (2) the inertia tensor,
/// which describes how hard an object is to spin around each axis (Milestone 2).
///
/// A default-constructed matrix is the IDENTITY (does nothing). To write a matrix literally
/// you need three levels of braces, because it's a struct holding an array of arrays:
///     Mat3T<float> a{{{1, 2, 3},
///                     {4, 5, 6},
///                     {7, 8, 9}}};
template <std::floating_point T>
struct Mat3T {
    T m[3][3]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

    [[nodiscard]] static constexpr Mat3T identity() noexcept { return {}; }

    friend constexpr bool operator==(const Mat3T&, const Mat3T&) = default;
};

/// The matrix type the engine uses (float or double, see config.hpp).
using Mat3 = Mat3T<Real>;

// ============================================================================
//  YOUR TURN: all six are yours, no worked examples this time.
//  Tests are in tests/test_mat3.cpp, hidden by "[.todo]". Do them in order.
//  Use `for` loops over `i`, `j`, `k` in 0..2 where you can: writing out all
//  nine entries by hand works too, but loops are shorter and you'll learn more.
// ============================================================================

/// TODO(you) #1: Transpose: swap rows and columns, so result.m[i][j] == a.m[j][i].
/// (For a pure rotation matrix the transpose is also its inverse. That's used everywhere.)
template <std::floating_point T>
[[nodiscard]] constexpr Mat3T<T> transpose(const Mat3T<T>& a) noexcept {
    Mat3T<T> result;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            result.m[i][j] = a.m[j][i];
        }
    }
    return result;
}

/// TODO(you) #2: Matrix times vector: each output component is the dot product of one ROW
/// of the matrix with the vector, e.g. result.x = m[0][0]*v.x + m[0][1]*v.y + m[0][2]*v.z.
template <std::floating_point T>
[[nodiscard]] constexpr Vec3T<T> operator*(const Mat3T<T>& a, const Vec3T<T>& v) noexcept {
    return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
            a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
            a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};  // TODO
}

/// #3  Matrix times matrix
///
/// WHAT: combines two transformations into ONE matrix. `(a * b) * v` gives the same answer as
///       `a * (b * v)`, i.e. "apply b first, then a" (right-to-left, same as quaternions).
/// WHY WE NEED IT: in Milestone 2 an object's inertia tensor is stored for the object in its
///       own pose, then rotated into world space with   R * I * transpose(R).
///       That is two matrix-times-matrix products per body per frame.
/// ORDER MATTERS: a * b is generally NOT equal to b * a (rotate-then-tilt differs from
///       tilt-then-rotate), so never swap the operands.
///
/// HOW: entry [i][j] of the result = (row i of a) dot (column j of b)
///        = a[i][0]*b[0][j] + a[i][1]*b[1][j] + a[i][2]*b[2][j]
///      so we need three nested loops: i picks the row, j picks the column, k walks along
///      them adding up the products.
template <std::floating_point T>
[[nodiscard]] constexpr Mat3T<T> operator*(const Mat3T<T>& a, const Mat3T<T>& b) noexcept {
    Mat3T<T> result;  // NOTE: this starts as the IDENTITY, not zeros (see the struct above)

    for (int i = 0; i < 3; ++i) {      // which row of the result
        for (int j = 0; j < 3; ++j) {  // which column of the result
            // Start every entry's running total at ZERO. If we added straight into
            // result.m[i][j] we would be adding onto the identity's leftover 1s and every
            // diagonal entry would come out wrong by exactly 1.
            T sum = 0;
            for (int k = 0; k < 3; ++k) {
                sum += a.m[i][k] * b.m[k][j];
            }
            result.m[i][j] = sum;  // write the finished total once
        }
    }
    return result;
}

/// #4  Determinant
///
/// WHAT: one number summarizing the matrix. Picture the unit cube (a 1x1x1 box): after the
///       matrix transforms it, the determinant is the VOLUME of the result, with a minus
///       sign if the matrix mirrors space.
///         identity            -> 1   (nothing changes)
///         scale x2, y1, z3    -> 6   (volume grows 6x)
///         pure rotation       -> 1   (rotating never changes volume)
///         squashes flat       -> 0   (a box crushed into a plane has no volume)
/// WHY WE NEED IT: a determinant of 0 means information was destroyed (flattened), so the
///       matrix has NO inverse. inverse() below checks this before dividing by it.
///
/// HOW: "expand along the first row". Each entry of row 0 is multiplied by the determinant of
///      the 2x2 block left when you cross out its row and column. The signs alternate + - +.
///      A 2x2 determinant is  (top-left * bottom-right) - (top-right * bottom-left).
template <std::floating_point T>
[[nodiscard]] constexpr T determinant(const Mat3T<T>& a) noexcept {
    const auto& m = a.m;  // short alias so the formula below stays readable

    // 2x2 determinants left after crossing out row 0 and each column in turn:
    const T minor00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];  // cross out column 0
    const T minor01 = m[1][0] * m[2][2] - m[1][2] * m[2][0];  // cross out column 1
    const T minor02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];  // cross out column 2

    return m[0][0] * minor00 - m[0][1] * minor01 + m[0][2] * minor02;  // + - +
}

/// #5  Inverse
///
/// WHAT: the matrix that UNDOES `a`:  a * inverse(a) == identity.
///       If `a` rotates a vector, inverse(a) rotates it back. If `a` scales by 2, inverse
///       scales by 1/2.
/// WHY WE NEED IT: when solving collisions we sometimes need "what does this look like from
///       the object's own point of view?", which is applying the inverse of its transform.
///       Physics also uses the inverse inertia tensor directly: angular acceleration =
///       inverse(I) * torque.
///
/// WHY std::optional: not every matrix HAS an inverse (determinant 0, see above). Returning
///       a made-up matrix would silently corrupt the simulation. std::optional<Mat3T> means
///       "either a matrix, or nothing", and the caller is forced to check which:
///           if (auto inv = inverse(m)) { use(*inv); }   // *inv gets the matrix out
///
/// HOW (adjugate method):
///   1. det = determinant(a). If it is ~0, give up and return std::nullopt.
///   2. Build the "cofactor matrix": for every entry, cross out its row and column, take the
///      determinant of the remaining 2x2 block, and flip the sign in a checkerboard pattern:
///            + - +
///            - + -
///            + - +
///   3. Transpose the cofactor matrix (this is the "adjugate"), then divide every entry by det.
template <std::floating_point T>
[[nodiscard]] std::optional<Mat3T<T>> inverse(const Mat3T<T>& a) noexcept {
    const T det = determinant(a);

    // Compare |det| to a tiny number rather than == 0, because floating-point results are
    // rarely EXACTLY zero. (std::abs isn't constexpr, which is why inverse() isn't either.)
    if (std::abs(det) < T(1e-8)) {
        return std::nullopt;  // no inverse exists
    }

    const auto& m = a.m;

    // Step 2: cofactors. cofactor[i][j] uses the 2x2 block left after crossing out row i and
    // column j, with the checkerboard sign.
    Mat3T<T> cofactor;
    cofactor.m[0][0] = +(m[1][1] * m[2][2] - m[1][2] * m[2][1]);
    cofactor.m[0][1] = -(m[1][0] * m[2][2] - m[1][2] * m[2][0]);
    cofactor.m[0][2] = +(m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    cofactor.m[1][0] = -(m[0][1] * m[2][2] - m[0][2] * m[2][1]);
    cofactor.m[1][1] = +(m[0][0] * m[2][2] - m[0][2] * m[2][0]);
    cofactor.m[1][2] = -(m[0][0] * m[2][1] - m[0][1] * m[2][0]);
    cofactor.m[2][0] = +(m[0][1] * m[1][2] - m[0][2] * m[1][1]);
    cofactor.m[2][1] = -(m[0][0] * m[1][2] - m[0][2] * m[1][0]);
    cofactor.m[2][2] = +(m[0][0] * m[1][1] - m[0][1] * m[1][0]);

    // Step 3: transpose (reusing your #1), then divide everything by the determinant.
    Mat3T<T> result = transpose(cofactor);
    const T inv_det = T(1) / det;  // divide once, multiply nine times (multiplying is cheaper)
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            result.m[i][j] *= inv_det;
        }
    }
    return result;  // a Mat3T converts to std::optional<Mat3T> automatically
}

/// #6  Quaternion -> rotation matrix
///
/// WHAT: the 3x3 matrix that rotates vectors exactly like the quaternion does:
///           to_matrix(q) * v  ==  rotate(q, v)
/// WHY WE NEED IT: both represent the same rotation, but each is better at something.
///       Quaternions are compact (4 numbers), never get "stuck" (no gimbal lock), and are
///       cheap to update every frame, so bodies STORE their orientation as a quaternion.
///       Matrices are faster when you rotate MANY vectors by the same rotation (a box has 8
///       corners, and collision code rotates thousands of points), so each frame we convert
///       once, then use the matrix for all the heavy lifting.
///
/// HOW: this is the rotation formula q * p * conjugate(q) from rotate(), multiplied out
///      symbolically. It assumes q is a UNIT quaternion. To keep the formula short we name
///      the products that appear repeatedly (each shows up twice in the matrix).
template <std::floating_point T>
[[nodiscard]] constexpr Mat3T<T> to_matrix(const QuatT<T>& q) noexcept {
    // Squares (diagonal entries use these):
    const T xx = q.x * q.x;
    const T yy = q.y * q.y;
    const T zz = q.z * q.z;

    // Cross products of the axis parts (appear mirrored above/below the diagonal):
    const T xy = q.x * q.y;
    const T xz = q.x * q.z;
    const T yz = q.y * q.z;

    // The axis parts times w (also mirrored, but with opposite signs on each side):
    const T wx = q.w * q.x;
    const T wy = q.w * q.y;
    const T wz = q.w * q.z;

    // Pattern to notice: the diagonal is 1 minus twice the squares of the OTHER two axes.
    // The off-diagonal entries are 2*(xy, xz, yz), plus or minus 2*(wx, wy, wz), where the sign
    // flips between the entry above the diagonal and its mirror below it.
    return Mat3T<T>{{
        {1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)},
        {2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)},
        {2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)},
    }};
}

}  // namespace phys
