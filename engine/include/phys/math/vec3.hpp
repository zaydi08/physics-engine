#pragma once

#include <cmath>

namespace phys {

/// 3D vector of floats. A plain value type: cheap to copy, no heap, no virtuals.
struct Vec3 {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};

    constexpr Vec3& operator+=(const Vec3& o) noexcept {
        x += o.x;
        y += o.y;
        z += o.z;
        return *this;
    }

    constexpr Vec3& operator-=(const Vec3& o) noexcept {
        x -= o.x;
        y -= o.y;
        z -= o.z;
        return *this;
    }

    constexpr Vec3& operator*=(float s) noexcept {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }

    friend constexpr bool operator==(const Vec3&, const Vec3&) = default;
};

// Binary operators take the left operand by value and reuse the compound operator.
[[nodiscard]] constexpr Vec3 operator+(Vec3 a, const Vec3& b) noexcept { return a += b; }
[[nodiscard]] constexpr Vec3 operator-(Vec3 a, const Vec3& b) noexcept { return a -= b; }
[[nodiscard]] constexpr Vec3 operator*(Vec3 v, float s) noexcept { return v *= s; }
[[nodiscard]] constexpr Vec3 operator*(float s, Vec3 v) noexcept { return v *= s; }
[[nodiscard]] constexpr Vec3 operator-(const Vec3& v) noexcept { return {-v.x, -v.y, -v.z}; }

[[nodiscard]] constexpr float dot(const Vec3& a, const Vec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

[[nodiscard]] constexpr Vec3 cross(const Vec3& a, const Vec3& b) noexcept {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

[[nodiscard]] constexpr float length_squared(const Vec3& v) noexcept { return dot(v, v); }

[[nodiscard]] inline float length(const Vec3& v) noexcept { return std::sqrt(length_squared(v)); }

/// Returns a unit vector, or the zero vector if `v` is (nearly) zero.
[[nodiscard]] inline Vec3 normalized(const Vec3& v) noexcept {
    const float len = length(v);
    return len > 1e-8f ? v * (1.0f / len) : Vec3{};
}

}  // namespace phys
