#include "phys/raycast.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace phys {

namespace {

// ---------------------------------------------------------------------------
// Ray vs sphere. A point on the ray is p(t) = o + t*d. It is on the sphere when
// |p(t) - c|^2 = r^2. With m = o - c and |d| = 1 that expands to the quadratic
//     t^2 + 2 (m.d) t + (m.m - r^2) = 0
// whose smaller root is where the ray enters the sphere.
// ---------------------------------------------------------------------------
std::optional<RayHit> ray_sphere(const Body& body, Real radius, const Vec3& origin,
                                 const Vec3& direction, Real max_distance) {
    const Vec3 m = origin - body.position;
    const Real b = dot(m, direction);
    const Real c = dot(m, m) - radius * radius;
    if (c <= 0) {
        return std::nullopt;  // the ray starts inside (or on) the sphere
    }
    if (b > 0) {
        return std::nullopt;  // starts outside and points away
    }
    const Real discriminant = b * b - c;
    if (discriminant < 0) {
        return std::nullopt;  // the line misses the sphere entirely
    }
    const Real t = -b - std::sqrt(discriminant);
    if (t > max_distance) {
        return std::nullopt;
    }
    RayHit hit;
    hit.distance = t;
    hit.point = origin + direction * t;
    hit.normal = (hit.point - body.position) * (Real(1) / radius);
    return hit;
}

// ---------------------------------------------------------------------------
// Ray vs box, with the SLAB method. Work in the box's own frame, where it is the axis-aligned
// region -h <= x,y,z <= h. Each axis is a "slab" between two parallel planes; the ray is
// inside the box exactly while it is inside all three slabs at once. So for each axis we find
// the t-range spent inside that slab, and intersect the three ranges: the ray enters the box
// at the LATEST entry and leaves at the EARLIEST exit. If it leaves before it enters, it
// missed. The axis whose entry came last is the face we hit, which gives the normal.
// ---------------------------------------------------------------------------
std::optional<RayHit> ray_box(const Body& body, const Vec3& half, const Vec3& origin,
                              const Vec3& direction, Real max_distance) {
    const Quat inverse = conjugate(body.orientation);
    const Vec3 o = rotate(inverse, origin - body.position);  // ray in the box's frame
    const Vec3 d = rotate(inverse, direction);

    Real t_enter = -std::numeric_limits<Real>::max();
    Real t_exit = std::numeric_limits<Real>::max();
    Vec3 enter_normal{};

    const Real os[3] = {o.x, o.y, o.z};
    const Real ds[3] = {d.x, d.y, d.z};
    const Real hs[3] = {half.x, half.y, half.z};
    for (int i = 0; i < 3; ++i) {
        if (std::abs(ds[i]) < Real(1e-12)) {
            // Parallel to this slab: either always inside it or never.
            if (os[i] < -hs[i] || os[i] > hs[i]) return std::nullopt;
            continue;
        }
        const Real inv = Real(1) / ds[i];
        Real t_near = (-hs[i] - os[i]) * inv;
        Real t_far = (hs[i] - os[i]) * inv;
        Real sign = -1;  // entering through the -h face
        if (t_near > t_far) {
            std::swap(t_near, t_far);
            sign = 1;  // ray travels toward -axis, so it enters through the +h face
        }
        if (t_near > t_enter) {
            t_enter = t_near;
            enter_normal = Vec3{i == 0 ? sign : 0, i == 1 ? sign : 0, i == 2 ? sign : 0};
        }
        t_exit = std::min(t_exit, t_far);
        if (t_enter > t_exit) return std::nullopt;  // left one slab before entering another
    }

    if (t_enter < 0 || t_enter > max_distance) {
        return std::nullopt;  // starts inside the box, or the box is out of range
    }
    RayHit hit;
    hit.distance = t_enter;
    hit.point = origin + direction * t_enter;
    hit.normal = rotate(body.orientation, enter_normal);  // back to world space
    return hit;
}

}  // namespace

std::optional<RayHit> raycast_body(const Body& body, const Vec3& origin, const Vec3& direction,
                                   Real max_distance) {
    return std::visit(Overloaded{
                          [&](const Sphere& s) {
                              return ray_sphere(body, s.radius, origin, direction, max_distance);
                          },
                          [&](const Box& b) {
                              return ray_box(body, b.half_extents, origin, direction, max_distance);
                          },
                      },
                      body.shape);
}

}  // namespace phys
