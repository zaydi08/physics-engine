#pragma once

#include <cmath>
#include <concepts>

#include "phys/config.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

/// Quaternion q = w + xi + yj + zk. A *unit* quaternion (length 1) represents a 3D rotation.
///
/// For a rotation of `angle` radians around unit axis n:
///     w = cos(angle / 2),   (x, y, z) = n * sin(angle / 2)
///
/// Note q and -q are the SAME rotation (the "double cover"), so tests should compare
/// rotations by what they do to vectors, not always component by component.
template <std::floating_point T>
struct QuatT {
    // Default-constructed quaternion is the identity: no rotation.
    T w{1};
    T x{0};
    T y{0};
    T z{0};

    [[nodiscard]] static constexpr QuatT identity() noexcept { return {}; }

    friend constexpr bool operator==(const QuatT&, const QuatT&) = default;
};

/// The quaternion type the engine uses (float or double, see config.hpp).
using Quat = QuatT<Real>;

// ============================================================================
//  Written for you (worked examples: read these carefully first)
// ============================================================================

/// Hamilton product: combines two rotations. `a * b` means "rotate by b, THEN by a"
/// (same right-to-left order as matrices). It is NOT commutative: a*b != b*a in general,
/// which matches reality: rotating 90deg about X then Y differs from Y then X.
///
/// Derivation: expand (a.w + a.x i + a.y j + a.z k)(b.w + b.x i + b.y j + b.z k) using
///     i^2 = j^2 = k^2 = -1,  ij = k, jk = i, ki = j,  ji = -k, kj = -i, ik = -j
/// and collect the real, i, j and k terms.
template <std::floating_point T>
[[nodiscard]] constexpr QuatT<T> operator*(const QuatT<T>& a, const QuatT<T>& b) noexcept {
    return {
        .w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        .x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        .y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        .z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

/// Rotation of `angle` radians (right-hand rule) around `axis`. The axis need not be unit
/// length; it is normalized here. Not constexpr because std::sin/std::cos aren't (until C++26).
template <std::floating_point T>
[[nodiscard]] QuatT<T> from_axis_angle(const Vec3T<T>& axis,
                                       std::type_identity_t<T> angle) noexcept {
    const Vec3T<T> n = normalized(axis);
    const T half = angle / T(2);
    const T s = std::sin(half);
    return {.w = std::cos(half), .x = n.x * s, .y = n.y * s, .z = n.z * s};
}

// ============================================================================
//  YOUR TURN: implement these. Each has hidden tests in tests/test_quat.cpp:
//  delete the "[.todo]" tag from a test to switch it on, then make it pass.
//  Remove [[maybe_unused]] from a parameter once you use it.
// ============================================================================

/// TODO(you) #1: Conjugate: (w, -x, -y, -z). For a unit quaternion this is the INVERSE
/// rotation, so q * conjugate(q) == identity. Should be constexpr.
template <std::floating_point T>
[[nodiscard]] constexpr QuatT<T> conjugate([[maybe_unused]] const QuatT<T>& q) noexcept {
    return {};  // TODO
}

/// TODO(you) #2: Length (norm): sqrt(w^2 + x^2 + y^2 + z^2).
template <std::floating_point T>
[[nodiscard]] T length([[maybe_unused]] const QuatT<T>& q) noexcept {
    return T(0);  // TODO
}

/// TODO(you) #3: Scale q to unit length. Floating-point error makes quaternions drift away
/// from length 1 every frame, so the engine renormalizes them constantly.
/// Edge case: if the length is ~0, return identity (look at how normalized(Vec3T) handles it).
template <std::floating_point T>
[[nodiscard]] QuatT<T> normalized([[maybe_unused]] const QuatT<T>& q) noexcept {
    return {};  // TODO
}

/// TODO(you) #4: Rotate vector v by unit quaternion q.
/// Textbook version: treat v as the "pure" quaternion p = (0, v.x, v.y, v.z),
/// compute q * p * conjugate(q), and the result's (x, y, z) is the rotated vector.
/// Stretch: the faster form is  v + 2w(u x v) + 2 u x (u x v)  where u = (q.x, q.y, q.z).
/// Implement the textbook version first, then the fast one, and keep the tests green.
template <std::floating_point T>
[[nodiscard]] constexpr Vec3T<T> rotate([[maybe_unused]] const QuatT<T>& q,
                                        [[maybe_unused]] const Vec3T<T>& v) noexcept {
    return {};  // TODO
}

/// TODO(you) #5: Advance orientation q by angular velocity `omega` (radians/second, world
/// space) over `dt` seconds. This is how bodies will spin in Milestone 2.
///     q_next = normalized( q + (dt / 2) * (0, omega) * q )
/// where (0, omega) is the pure quaternion (0, omega.x, omega.y, omega.z).
/// Hint: you may want to add operator+ and scalar operator* for QuatT first
/// (copy the pattern used for Vec3T in vec3.hpp).
template <std::floating_point T>
[[nodiscard]] QuatT<T> integrate([[maybe_unused]] const QuatT<T>& q,
                                 [[maybe_unused]] const Vec3T<T>& omega,
                                 [[maybe_unused]] std::type_identity_t<T> dt) noexcept {
    return {};  // TODO
}

}  // namespace phys
