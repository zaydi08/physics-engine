#include "render.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <raymath.h>
#include <rlgl.h>

namespace sandbox {

namespace {

/// Moves raylib's "drawing origin" to the body and rotates it, so shapes drawn at (0,0,0)
/// appear at the body's position and orientation. raylib's draw calls can't rotate on their
/// own; rlgl keeps a stack of transforms instead (push saves the current one, pop restores).
/// A quaternion is converted to the axis + angle that rlRotatef wants:
/// angle = 2 * acos(w), axis = (x, y, z) (rlRotatef normalizes it).
void push_transform(const phys::Vec3& position, const phys::Quat& orientation) {
    const float w = std::clamp(static_cast<float>(orientation.w), -1.0f, 1.0f);
    const float angle_deg = 2.0f * std::acos(w) * (180.0f / std::numbers::pi_v<float>);
    rlPushMatrix();
    rlTranslatef(static_cast<float>(position.x), static_cast<float>(position.y),
                 static_cast<float>(position.z));
    rlRotatef(angle_deg, static_cast<float>(orientation.x), static_cast<float>(orientation.y),
              static_cast<float>(orientation.z));
}

Color darker(Color c) {
    return Color{static_cast<unsigned char>(c.r / 2), static_cast<unsigned char>(c.g / 2),
                 static_cast<unsigned char>(c.b / 2), c.a};
}

}  // namespace

void draw_body(const phys::Body& body) {
    const Color color = unpack_color(body.user_data);
    push_transform(body.position, body.orientation);
    std::visit(phys::Overloaded{
                   [&](const phys::Sphere& s) {
                       const auto r = static_cast<float>(s.radius);
                       DrawSphere({0, 0, 0}, r, color);
                       // A few wire rings make the spin visible; a plain sphere looks still.
                       DrawSphereWires({0, 0, 0}, r * 1.002f, 6, 8, darker(color));
                   },
                   [&](const phys::Box& box) {
                       const Vector3 size = to_raylib(box.half_extents * phys::Real(2));
                       DrawCube({0, 0, 0}, size.x, size.y, size.z, color);
                       DrawCubeWires({0, 0, 0}, size.x, size.y, size.z, darker(color));
                   },
               },
               body.shape);
    rlPopMatrix();
}

void draw_ghost(const SpawnSettings& s, const phys::Vec3& position) {
    const Vector3 p = to_raylib(position);
    const Color fill = Fade(s.color, 0.35f);
    if (s.shape == ShapeKind::Sphere) {
        DrawSphere(p, s.radius, fill);
        DrawSphereWires(p, s.radius, 6, 8, Fade(darker(s.color), 0.8f));
    } else {
        DrawCube(p, s.size.x, s.size.y, s.size.z, fill);
        DrawCubeWires(p, s.size.x, s.size.y, s.size.z, Fade(darker(s.color), 0.8f));
    }
}

void draw_arrow(const phys::Vec3& from, const phys::Vec3& to, Color color) {
    const Vector3 a = to_raylib(from);
    const Vector3 b = to_raylib(to);
    const float length = Vector3Distance(a, b);
    if (length < 1e-3f) return;
    // Shaft, then a cone for the head covering the last 20% (at most 0.5 m).
    const float head = std::min(0.5f, length * 0.2f);
    const Vector3 neck = Vector3Lerp(a, b, 1.0f - head / length);
    DrawCylinderEx(a, neck, 0.04f, 0.04f, 8, color);
    DrawCylinderEx(neck, b, 0.14f, 0.0f, 12, color);
}

void draw_contacts(const phys::World& world) {
    for (const phys::Manifold& m : world.contacts()) {
        const Vector3 n = to_raylib(m.normal);
        for (const phys::Contact& c : m.points()) {
            const Vector3 p = to_raylib(c.point);
            DrawSphere(p, 0.05f, RED);
            DrawLine3D(p, {p.x + n.x * 0.4f, p.y + n.y * 0.4f, p.z + n.z * 0.4f}, RED);
        }
    }
}

}  // namespace sandbox
