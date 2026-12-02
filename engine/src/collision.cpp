#include "phys/collision.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#include "phys/math/mat3.hpp"

namespace phys {

namespace {

using Axes = std::array<Vec3, 3>;

/// Components by index (0 = x, 1 = y, 2 = z), so loops can walk over the axes.
Real component(const Vec3& v, std::size_t i) { return i == 0 ? v.x : (i == 1 ? v.y : v.z); }

/// A box's three local axes in world space. The columns of a rotation matrix are exactly
/// where the unit vectors x, y and z end up after rotating.
Axes box_axes(const Body& b) {
    const Mat3 r = to_matrix(b.orientation);
    return {Vec3{r.m[0][0], r.m[1][0], r.m[2][0]}, Vec3{r.m[0][1], r.m[1][1], r.m[2][1]},
            Vec3{r.m[0][2], r.m[1][2], r.m[2][2]}};
}

constexpr Real kEps = Real(1e-4);

/// A small convex polygon with a fixed-size buffer (no heap allocation in the hot path).
/// Clipping a 4-sided face against 4 planes can produce at most 8 points.
struct Polygon {
    std::array<Vec3, 8> points{};
    std::size_t size{0};
    void push(const Vec3& p) noexcept {
        if (size < points.size()) points[size++] = p;
    }
};

/// Sutherland-Hodgman clipping against ONE plane: keeps the part of the polygon where
/// dot(normal, p) <= offset. Walk the edges; keep points on the inside, and where an edge
/// crosses the plane, add the crossing point.
Polygon clip(const Polygon& in, const Vec3& normal, Real offset) {
    Polygon out;
    for (std::size_t i = 0; i < in.size; ++i) {
        const Vec3& a = in.points[i];
        const Vec3& b = in.points[(i + 1) % in.size];
        const Real da = dot(normal, a) - offset;  // <= 0 means inside
        const Real db = dot(normal, b) - offset;
        if (da <= 0) out.push(a);
        if ((da <= 0) != (db <= 0)) {
            out.push(a + (b - a) * (da / (da - db)));  // where the edge crosses the plane
        }
    }
    return out;
}

/// When the best separating axis is a FACE of the "reference" box, find the contact patch by
/// FACE CLIPPING:
///   1. The "incident" face is the face of the other box that points most directly back at
///      the reference face (the one doing the touching).
///   2. Clip that face's outline against the 4 side planes of the reference face, which trims
///      off whatever hangs over the edges.
///   3. Every remaining point that lies below the reference face is a contact.
/// Unlike "which corners are inside?", this still finds a full contact patch when two equal
/// boxes are stacked and slightly shifted: their corners sit exactly on each other's edges,
/// so a corner test drops them as soon as one box drifts a fraction of a millimetre.
///
///   ref_pos/ref_axes/ref_half  the reference box
///   face_axis                  which of its 3 axes the contact normal lies along (0, 1, 2)
///   outward                    unit normal of the face, pointing from the reference box
///                              toward the other box
///   other                      the incident box
///   penetration                overlap along that axis, for the fallback contact
void add_face_contacts(Manifold& m, const Vec3& ref_pos, const Axes& ref_axes, const Vec3& ref_half,
                       std::size_t face_axis, const Vec3& outward, const Body& other,
                       Real penetration) {
    const Real face_half = component(ref_half, face_axis);
    const Axes other_axes = box_axes(other);
    const Vec3& other_half = std::get<Box>(other.shape).half_extents;

    // 1. Incident face: the other box's axis most (anti-)parallel to the reference normal.
    std::size_t k = 0;
    Real best = -1;
    for (std::size_t i = 0; i < 3; ++i) {
        const Real d = std::abs(dot(other_axes[i], outward));
        if (d > best) {
            best = d;
            k = i;
        }
    }
    // Pick the side of that axis that faces back toward the reference box.
    const Real side = dot(other_axes[k], outward) > 0 ? Real(-1) : Real(1);
    const Vec3 face_center = other.position + other_axes[k] * (side * component(other_half, k));
    const std::size_t u = (k + 1) % 3;
    const std::size_t v = (k + 2) % 3;
    const Vec3 eu = other_axes[u] * component(other_half, u);
    const Vec3 ev = other_axes[v] * component(other_half, v);

    Polygon poly;  // the 4 corners of the incident face, in order around the edge
    poly.push(face_center + eu + ev);
    poly.push(face_center - eu + ev);
    poly.push(face_center - eu - ev);
    poly.push(face_center + eu - ev);

    // 2. Clip against the 4 side planes of the reference face (two per remaining axis).
    for (std::size_t i = 0; i < 3 && poly.size > 0; ++i) {
        if (i == face_axis) continue;
        const Real center = dot(ref_axes[i], ref_pos);
        const Real reach = component(ref_half, i) + kEps;
        poly = clip(poly, ref_axes[i], center + reach);    // keep the side below +edge
        poly = clip(poly, -ref_axes[i], -center + reach);  // keep the side above -edge
    }

    // 3. Keep the points that have sunk below the reference face.
    for (std::size_t i = 0; i < poly.size; ++i) {
        const Real depth = face_half - dot(poly.points[i] - ref_pos, outward);
        if (depth >= -kEps) {
            m.add(poly.points[i], std::max(depth, Real(0)));
        }
    }

    // Two boxes can overlap in a "plus sign" shape where no corner of either lies inside the
    // other. Then use the other box's center, dropped onto the face plane, as the contact.
    if (m.count == 0) {
        const Real height = dot(other.position - ref_pos, outward) - face_half;
        m.add(other.position - outward * height, penetration);
    }
}

}  // namespace

// ============================================================================
//  Sphere vs sphere: a WORKED EXAMPLE of a complete collision test.
//
//  Two spheres touch when the distance between their centers is less than the sum of
//  their radii. We compare SQUARED distances first because squaring avoids a square root,
//  which is relatively slow. The root is only taken once we know they really collide.
// ============================================================================
std::optional<Manifold> collide_sphere_sphere(const Body& a, const Body& b) {
    const Real ra = std::get<Sphere>(a.shape).radius;
    const Real rb = std::get<Sphere>(b.shape).radius;

    const Vec3 delta = b.position - a.position;  // points from A's center to B's center
    const Real radii = ra + rb;
    const Real dist2 = length_squared(delta);
    if (dist2 > radii * radii) {
        return std::nullopt;  // too far apart
    }

    const Real dist = std::sqrt(dist2);
    Manifold m;
    // Normal: unit vector from A to B. If the centers coincide there IS no direction, so we
    // pick "up" arbitrarily, because anything is better than dividing zero by zero.
    m.normal = dist > kEps ? delta * (Real(1) / dist) : Vec3{0, 1, 0};
    const Real depth = radii - dist;
    // Contact point: the middle of the overlapping lens. Starting at A's center, walk along
    // the normal to A's surface and then back half of the overlap.
    m.add(a.position + m.normal * (ra - depth * Real(0.5)), depth);
    return m;
}

// ============================================================================
//  Box vs box: the Separating Axis Theorem (SAT).
//
//  For each candidate axis L we compute the OVERLAP of the two boxes' shadows on L:
//      overlap = radius_A + radius_B - |distance between centers along L|
//  where radius_X is box_projection_radius (YOUR #4). A negative overlap means a gap: the
//  boxes are separated, so we stop immediately and report no collision. If every axis
//  overlaps, the boxes collide, and the axis with the SMALLEST overlap is the cheapest way
//  to push them apart: that is the contact normal, and that overlap is the depth.
//
//  The 15 axes: 3 face normals of A (index 0-2), 3 of B (index 3-5), and the 9 cross
//  products (A's edge direction i) x (B's edge direction j) (index 6-14, "edge-edge").
// ============================================================================
std::optional<Manifold> collide_box_box(const Body& a, const Body& b) {
    const Vec3& ha = std::get<Box>(a.shape).half_extents;
    const Vec3& hb = std::get<Box>(b.shape).half_extents;
    const Axes ax = box_axes(a);
    const Axes bx = box_axes(b);
    const Vec3 t = b.position - a.position;  // from A's center to B's center

    Real best_overlap = std::numeric_limits<Real>::max();
    std::size_t best_index = 0;
    Vec3 best_axis{};

    // Edge-edge axes must win by a clear margin, otherwise a face axis with nearly the same
    // overlap would flicker with them from frame to frame. Face contacts are more stable.
    constexpr Real kEdgeBias = Real(1e-3);

    // Tests one axis; returns false if it separates the boxes (no collision).
    const auto test_axis = [&](const Vec3& raw, std::size_t index) {
        const Real len2 = length_squared(raw);
        if (len2 < Real(1e-6)) {
            return true;  // parallel edges give a zero cross product; no axis to test
        }
        const Vec3 axis = raw * (Real(1) / std::sqrt(len2));
        const Real distance = std::abs(dot(t, axis));
        const Real overlap =
            box_projection_radius(ha, ax, axis) + box_projection_radius(hb, bx, axis) - distance;
        if (overlap < Real(0)) {
            return false;  // a gap: found a separating axis
        }
        const Real bias = index >= 6 ? kEdgeBias : Real(0);
        if (overlap + bias < best_overlap) {
            best_overlap = overlap;
            best_index = index;
            best_axis = axis;
        }
        return true;
    };

    for (std::size_t i = 0; i < 3; ++i) {
        if (!test_axis(ax[i], i)) return std::nullopt;
    }
    for (std::size_t j = 0; j < 3; ++j) {
        if (!test_axis(bx[j], 3 + j)) return std::nullopt;
    }
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            if (!test_axis(cross(ax[i], bx[j]), 6 + 3 * i + j)) return std::nullopt;
        }
    }

    // Every axis overlaps: the boxes collide. Orient the normal from A toward B.
    Manifold m;
    m.normal = dot(best_axis, t) < Real(0) ? -best_axis : best_axis;

    if (best_index < 3) {
        // A face of A is the contact surface. Contacts = corners of B that sank into A.
        add_face_contacts(m, a.position, ax, ha, best_index, m.normal, b, best_overlap);
    } else if (best_index < 6) {
        // A face of B. Contacts = corners of A inside B. Outward points from B toward A.
        add_face_contacts(m, b.position, bx, hb, best_index - 3, -m.normal, a, best_overlap);
    } else {
        // EDGE vs EDGE (like two crossed pencils). Find the one edge of each box that faces
        // the other box, then the closest points between those two edges.
        const std::size_t i = (best_index - 6) / 3;
        const std::size_t j = (best_index - 6) % 3;

        // A point on A's edge: start at the center, and for each of A's two axes that are
        // NOT the edge direction, step out to the face pointing toward B.
        Vec3 pa = a.position;
        for (std::size_t k = 0; k < 3; ++k) {
            if (k != i) {
                pa += ax[k] * (component(ha, k) * (dot(m.normal, ax[k]) > 0 ? Real(1) : Real(-1)));
            }
        }
        // Same for B's edge, stepping toward A (so the sign is flipped).
        Vec3 pb = b.position;
        for (std::size_t k = 0; k < 3; ++k) {
            if (k != j) {
                pb += bx[k] * (component(hb, k) * (dot(m.normal, bx[k]) > 0 ? Real(-1) : Real(1)));
            }
        }

        // Closest points between the infinite lines pa + s*ax[i] and pb + u*bx[j]
        // (the standard two-line formula). The axes are unit vectors, so a = c = 1.
        const Vec3& da = ax[i];
        const Vec3& db = bx[j];
        const Vec3 r = pa - pb;
        const Real b_ = dot(da, db);
        const Real d_ = dot(da, r);
        const Real e_ = dot(db, r);
        const Real denom = Real(1) - b_ * b_;  // > 0 because parallel edges were skipped
        const Real s = (b_ * e_ - d_) / denom;
        const Real u = (e_ - b_ * d_) / denom;
        m.add((pa + da * s + pb + db * u) * Real(0.5), best_overlap);
    }
    return m;
}

// ============================================================================
//  Dispatcher: std::visit with TWO variants calls the lambda matching BOTH shape types,
//  so every pair (sphere/sphere, sphere/box, box/sphere, box/box) must be handled or the
//  code won't compile.
// ============================================================================
std::optional<Manifold> collide(const Body& a, const Body& b) {
    return std::visit(Overloaded{
                          [&](const Sphere&, const Sphere&) { return collide_sphere_sphere(a, b); },
                          [&](const Sphere&, const Box&) { return collide_sphere_box(a, b); },
                          [&](const Box&, const Sphere&) {
                              // collide_sphere_box wants the sphere FIRST and returns a normal
                              // pointing sphere -> box. Here the box is A, so the answer must be
                              // flipped.
                              std::optional<Manifold> m = collide_sphere_box(b, a);
                              if (m) {
                                  m->normal = -m->normal;
                              }
                              return m;
                          },
                          [&](const Box&, const Box&) { return collide_box_box(a, b); },
                      },
                      a.shape, b.shape);
}

}  // namespace phys
