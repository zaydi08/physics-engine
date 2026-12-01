#pragma once

#include <cmath>
#include <concepts>
#include <type_traits>

#include "phys/config.hpp"

namespace phys {

/// 3D vector. A plain value type: cheap to copy, no heap, no virtuals.
/// `std::floating_point` is a C++20 concept: Vec3T<int> is a compile error.
template <std::floating_point T>
struct Vec3T {
    T x{0};
    T y{0};
    T z{0};

    constexpr Vec3T& operator+=(const Vec3T& o) noexcept {
        x += o.x;
        y += o.y;
        z += o.z;
        return *this;
    }

    constexpr Vec3T& operator-=(const Vec3T& o) noexcept {
        x -= o.x;
        y -= o.y;
        z -= o.z;
        return *this;
    }

    // std::type_identity_t<T> stops the compiler from deducing T from the scalar, so
    // `Vec3T<double>{} *= 2.0f` works instead of failing with "conflicting types for T".
    constexpr Vec3T& operator*=(std::type_identity_t<T> s) noexcept {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }

    friend constexpr bool operator==(const Vec3T&, const Vec3T&) = default;
};

/// The vector type the engine uses (float or double, see config.hpp).
using Vec3 = Vec3T<Real>;

// Binary operators take the left operand by value and reuse the compound operator.
template <std::floating_point T>
[[nodiscard]] constexpr Vec3T<T> operator+(Vec3T<T> a, const Vec3T<T>& b) noexcept {
    return a += b;
}

template <std::floating_point T>
[[nodiscard]] constexpr Vec3T<T> operator-(Vec3T<T> a, const Vec3T<T>& b) noexcept {
    return a -= b;
}

template <std::floating_point T>
[[nodiscard]] constexpr Vec3T<T> operator*(Vec3T<T> v, std::type_identity_t<T> s) noexcept {
    return v *= s;
}

template <std::floating_point T>
[[nodiscard]] constexpr Vec3T<T> operator*(std::type_identity_t<T> s, Vec3T<T> v) noexcept {
    return v *= s;
}

template <std::floating_point T>
[[nodiscard]] constexpr Vec3T<T> operator-(const Vec3T<T>& v) noexcept {
    return {-v.x, -v.y, -v.z};
}

template <std::floating_point T>
[[nodiscard]] constexpr T dot(const Vec3T<T>& a, const Vec3T<T>& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

template <std::floating_point T>
[[nodiscard]] constexpr Vec3T<T> cross(const Vec3T<T>& a, const Vec3T<T>& b) noexcept {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

template <std::floating_point T>
[[nodiscard]] constexpr T length_squared(const Vec3T<T>& v) noexcept {
    return dot(v, v);
}

template <std::floating_point T>
[[nodiscard]] T length(const Vec3T<T>& v) noexcept {
    return std::sqrt(length_squared(v));
}

/// Returns a unit vector, or the zero vector if `v` is (nearly) zero.
template <std::floating_point T>
[[nodiscard]] Vec3T<T> normalized(const Vec3T<T>& v) noexcept {
    const T len = length(v);
    return len > T(1e-8) ? v * (T(1) / len) : Vec3T<T>{};
}

}  // namespace phys
