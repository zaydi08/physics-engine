#include "tools.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "render.hpp"

namespace sandbox {

namespace {

using phys::Real;
using phys::Vec3;

constexpr Real kRayLength = 500;

// Grab spring, per kilogram so light and heavy objects feel equally responsive.
// Stiffness k pulls the grabbed point toward the cursor (force = k * distance); damping c
// resists the point's velocity so it settles instead of oscillating. c ~ 2*sqrt(k) * 0.7
// is "slightly under critically damped": quick, with one small overshoot.
constexpr Real kGrabStiffness = 120;  // 1/s^2
constexpr Real kGrabDamping = 15;     // 1/s

constexpr float kBlastDuration = 0.6f;  // seconds a blast effect stays on screen

}  // namespace

std::optional<phys::Vec3> Tools::placement(const SpawnSettings& s) const {
    if (!hover_) return std::nullopt;
    // Sit the new object on the surface: start at the hit point and move out along the
    // surface normal by however far the object reaches in that direction.
    return hover_->point + hover_->normal * extent_along(s, hover_->normal) +
           Vec3{0, static_cast<Real>(s.drop_height), 0};
}

phys::Vec3 Tools::launch_velocity(const SpawnSettings& s) const {
    // Like a slingshot: you pull BACK, it flies the other way. Only the horizontal part of
    // the drag counts; the launch angle setting supplies the upward part.
    Vec3 pull = aim_start_ - aim_current_;
    pull.y = 0;
    const Real length = phys::length(pull);
    if (length < Real(1e-3)) return {};
    const Real speed = length * static_cast<Real>(s.launch_power);
    const Real angle = static_cast<Real>(s.launch_angle) * std::numbers::pi_v<Real> / 180;
    return pull * (speed * std::cos(angle) / length) + Vec3{0, speed * std::sin(angle), 0};
}

void Tools::update(phys::World& world, const SpawnSettings& s, const Camera3D& camera,
                   bool mouse_free) {
    mouse_ray_ = GetScreenToWorldRay(GetMousePosition(), camera);
    const Vec3 origin = to_phys(mouse_ray_.position);
    const Vec3 dir = phys::normalized(to_phys(mouse_ray_.direction));
    hover_ = mouse_free ? world.raycast(origin, dir, kRayLength) : std::nullopt;

    // The body list may have been rebuilt (reset/clear); drop a stale grab.
    if (grabbed_ && *grabbed_ >= world.bodies().size()) grabbed_.reset();

    const bool pressed = mouse_free && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
    const bool released = IsMouseButtonReleased(MOUSE_BUTTON_LEFT);

    switch (tool) {
        case Tool::Place:
            if (pressed) {
                if (const auto p = placement(s)) world.add_body(make_object(s, *p));
            }
            break;

        case Tool::Slingshot:
            if (pressed && !aiming_) {
                if (const auto p = placement(s)) {
                    aiming_ = true;
                    aim_start_ = *p;
                    aim_current_ = *p;
                }
            }
            if (aiming_) {
                // Follow the mouse on a horizontal plane at the launch height.
                if (std::abs(dir.y) > Real(1e-4)) {
                    const Real t = (aim_start_.y - origin.y) / dir.y;
                    if (t > 0) aim_current_ = origin + dir * t;
                }
                if (released) {
                    phys::Body body = make_object(s, aim_start_);
                    body.velocity += launch_velocity(s);
                    world.add_body(body);
                    aiming_ = false;
                }
            }
            break;

        case Tool::Grab:
            if (pressed && !grabbed_ && hover_ &&
                world.bodies()[hover_->body].inverse_mass > Real(0)) {
                const phys::Body& b = world.bodies()[hover_->body];
                grabbed_ = hover_->body;
                // Remember the grabbed point in the body's OWN frame, so it stays the same
                // spot on the object however the object turns.
                grab_local_ =
                    phys::rotate(phys::conjugate(b.orientation), hover_->point - b.position);
                grab_distance_ = hover_->distance;
            }
            if (grabbed_) {
                // Scroll pulls the object toward you or pushes it away.
                grab_distance_ = std::clamp(
                    grab_distance_ * (1 + static_cast<Real>(GetMouseWheelMove()) * Real(0.08)),
                    Real(1), Real(200));
                grab_target_ = origin + dir * grab_distance_;
                if (released) grabbed_.reset();
            }
            break;

        case Tool::Explode:
            if (pressed && hover_) {
                // Detonate just above the clicked surface, so a blast on the floor isn't
                // half-buried in it.
                detonate(world, hover_->point + hover_->normal * Real(0.2));
            }
            break;
    }

    // Age the blast effects and drop the finished ones. std::erase_if (C++20) removes every
    // element matching the predicate in one pass.
    const float frame_time = GetFrameTime();
    for (Blast& b : blasts_) b.age += frame_time;
    std::erase_if(blasts_, [](const Blast& b) { return b.age > kBlastDuration; });
}

void Tools::detonate(phys::World& world, const phys::Vec3& center) {
    phys::Explosion blast;
    blast.center = center;
    blast.radius = static_cast<Real>(explosion.radius);
    blast.impulse = static_cast<Real>(explosion.impulse);
    blast.lift = static_cast<Real>(explosion.lift);
    phys::explode(world, blast);
    blasts_.push_back({center, explosion.radius, 0.0f});
}

void Tools::apply_forces(phys::World& world) const {
    if (!grabbed_) return;
    phys::Body& b = world.body(*grabbed_);
    if (b.inverse_mass <= Real(0)) return;

    const Real mass = Real(1) / b.inverse_mass;
    const Vec3 anchor = b.position + phys::rotate(b.orientation, grab_local_);
    // Velocity of the grabbed POINT (spin makes it move faster than the center).
    const Vec3 point_velocity = b.velocity + phys::cross(b.angular_velocity, anchor - b.position);
    const Vec3 spring =
        (grab_target_ - anchor) * (kGrabStiffness * mass) - point_velocity * (kGrabDamping * mass);
    // Applied at the grabbed point, so grabbing a corner makes the object swing and turn.
    phys::apply_force_at_point(b, spring, anchor);
    // Hold the object's weight, so it hangs at the cursor instead of sagging below it.
    phys::apply_force(b, world.settings().gravity * (-mass));
    // A little extra spin damping keeps a held object from twirling forever.
    b.angular_velocity *= Real(0.98);
}

void Tools::draw(const phys::World& world, const SpawnSettings& s) const {
    switch (tool) {
        case Tool::Place:
            if (const auto p = placement(s)) {
                draw_ghost(s, *p);
                // Show the initial velocity, if one is set.
                const Vec3 v{static_cast<Real>(s.velocity.x), static_cast<Real>(s.velocity.y),
                             static_cast<Real>(s.velocity.z)};
                if (phys::length(v) > Real(0.01)) draw_arrow(*p, *p + v * Real(0.3), ORANGE);
            }
            break;

        case Tool::Slingshot:
            if (!aiming_) {
                if (const auto p = placement(s)) draw_ghost(s, *p);
                break;
            }
            {
                draw_ghost(s, aim_start_);
                // The rubber band you are pulling.
                DrawCylinderEx(to_raylib(aim_start_), to_raylib(aim_current_), 0.03f, 0.03f, 6,
                               DARKGRAY);
                // Predicted flight path: the ballistic arc p(t) = p0 + v t + g t^2 / 2.
                // (It ignores collisions and air, so it's exact until the object hits something.)
                const Vec3 v = launch_velocity(s) + Vec3{static_cast<Real>(s.velocity.x),
                                                         static_cast<Real>(s.velocity.y),
                                                         static_cast<Real>(s.velocity.z)};
                const Vec3 g = world.settings().gravity;
                draw_arrow(aim_start_, aim_start_ + v * Real(0.15), ORANGE);
                for (int i = 1; i <= 60; ++i) {
                    const Real t = static_cast<Real>(i) * Real(0.05);
                    const Vec3 p = aim_start_ + v * t + g * (t * t / 2);
                    if (p.y < 0) break;
                    DrawSphere(to_raylib(p), 0.06f, Fade(ORANGE, 0.8f));
                }
            }
            break;

        case Tool::Grab:
            if (grabbed_ && *grabbed_ < world.bodies().size()) {
                const phys::Body& b = world.bodies()[*grabbed_];
                const Vec3 anchor = b.position + phys::rotate(b.orientation, grab_local_);
                DrawLine3D(to_raylib(anchor), to_raylib(grab_target_), GOLD);
                DrawSphere(to_raylib(grab_target_), 0.08f, GOLD);
                DrawSphere(to_raylib(anchor), 0.06f, ORANGE);
            } else if (hover_ && world.bodies()[hover_->body].inverse_mass > Real(0)) {
                DrawSphere(to_raylib(hover_->point), 0.08f, GOLD);  // "you can grab this"
            }
            break;

        case Tool::Explode:
            if (hover_) {
                // Preview: the blast radius as a ring on the surface under the mouse.
                const Vector3 p = to_raylib(hover_->point);
                DrawCircle3D({p.x, p.y + 0.02f, p.z}, explosion.radius, {1, 0, 0}, 90.0f,
                             Fade(RED, 0.6f));
                DrawSphere(p, 0.12f, RED);
            }
            break;
    }

    // Blast effects, whatever tool is active (they finish playing after switching tools).
    for (const Blast& b : blasts_) {
        const float t = b.age / kBlastDuration;            // 0 -> 1 over the effect's life
        const float grow = std::min(1.0f, b.age / 0.25f);  // shockwave reaches full size fast
        const Vector3 c = to_raylib(b.center);
        // Flash: a bright core that shrinks and fades.
        if (t < 0.4f) DrawSphere(c, 1.2f * (1.0f - t / 0.4f), Fade(YELLOW, 0.9f * (1.0f - t)));
        // Shockwave shell expanding to the blast radius.
        DrawSphereWires(c, b.radius * grow, 10, 16, Fade(ORANGE, 1.0f - t));
        // Ring racing out across the ground.
        DrawCircle3D({c.x, 0.03f, c.z}, b.radius * grow, {1, 0, 0}, 90.0f, Fade(RED, 1.0f - t));
    }
}

}  // namespace sandbox
