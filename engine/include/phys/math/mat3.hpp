#pragma once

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
[[nodiscard]] constexpr Mat3T<T> transpose([[maybe_unused]] const Mat3T<T>& a) noexcept {
    return {};  // TODO
}

/// TODO(you) #2: Matrix times vector: each output component is the dot product of one ROW
/// of the matrix with the vector, e.g. result.x = m[0][0]*v.x + m[0][1]*v.y + m[0][2]*v.z.
template <std::floating_point T>
[[nodiscard]] constexpr Vec3T<T> operator*([[maybe_unused]] const Mat3T<T>& a,
                                           [[maybe_unused]] const Vec3T<T>& v) noexcept {
    return {};  // TODO
}

/// TODO(you) #3: Matrix times matrix: result.m[i][j] is the dot product of row i of `a`
/// with column j of `b`, i.e. the sum over k of a.m[i][k] * b.m[k][j].
/// Like quaternions, a * b != b * a. (a * b) * v means "apply b first, then a".
/// Careful: start the sum for each entry at ZERO. The default Mat3T starts as the identity!
template <std::floating_point T>
[[nodiscard]] constexpr Mat3T<T> operator*([[maybe_unused]] const Mat3T<T>& a,
                                           [[maybe_unused]] const Mat3T<T>& b) noexcept {
    return {};  // TODO
}

/// TODO(you) #4: Determinant: a single number. If it is 0 the matrix can't be inverted.
/// Expand along the first row:
///     m00*(m11*m22 - m12*m21) - m01*(m10*m22 - m12*m20) + m02*(m10*m21 - m11*m20)
template <std::floating_point T>
[[nodiscard]] constexpr T determinant([[maybe_unused]] const Mat3T<T>& a) noexcept {
    return T(0);  // TODO
}

/// TODO(you) #5: Inverse: the matrix that undoes `a`, so a * inverse(a) == identity.
/// Returns std::nullopt ("no value") when the determinant is ~0, because then no inverse
/// exists. Callers must check before using the result: that's the point of std::optional.
/// Method (adjugate): inverse = (1/det) * transpose(cofactor matrix), where cofactor[i][j] is
/// the 2x2 determinant left after deleting row i and column j, times (-1)^(i+j).
/// Hint: use the first-row formula from #4 to see what each 2x2 piece looks like; the
/// cofactor for m00 is (m11*m22 - m12*m21), the one for m01 is -(m10*m22 - m12*m20), etc.
template <std::floating_point T>
[[nodiscard]] std::optional<Mat3T<T>> inverse([[maybe_unused]] const Mat3T<T>& a) noexcept {
    return std::nullopt;  // TODO
}

/// TODO(you) #6: Rotation matrix equivalent to the unit quaternion q = (w, x, y, z):
///     | 1-2(y²+z²)   2(xy-wz)     2(xz+wy)   |
///     | 2(xy+wz)     1-2(x²+z²)   2(yz-wx)   |
///     | 2(xz-wy)     2(yz+wx)     1-2(x²+y²) |
/// Matrix * vector gives the same answer as rotate(q, v), but is cheaper when you rotate
/// many vectors by the same rotation, which is exactly what collision code does.
template <std::floating_point T>
[[nodiscard]] constexpr Mat3T<T> to_matrix([[maybe_unused]] const QuatT<T>& q) noexcept {
    return {};  // TODO
}

}  // namespace phys
