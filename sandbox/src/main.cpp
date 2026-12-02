// Sandbox: a real-time 3D window that runs and draws the physics World.
// The engine (phys) knows nothing about rendering; this app is the only place raylib is used.

#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>

#include <raylib.h>
#include <rlgl.h>

#include "phys/world.hpp"

namespace {

constexpr phys::Real kFixedDt = phys::Real(1) / 120;  // physics runs at 120 Hz regardless of FPS
constexpr int kMaxStepsPerFrame = 8;                  // guard against the "spiral of death"

// raylib always draws with float, so convert explicitly (a no-op when Real is float).
Vector3 to_raylib(const phys::Vec3& v) {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}

/// Spawns a mix of boxes and balls, each spinning at a random rate around a random axis.
void spawn_bodies(phys::World& world, std::mt19937& rng, int count) {
    std::uniform_real_distribution<phys::Real> offset(-4, 4);
    std::uniform_real_distribution<phys::Real> height(2, 7);
    std::uniform_real_distribution<phys::Real> size(phys::Real(0.3), phys::Real(1.0));
    std::uniform_real_distribution<phys::Real> spin(-4, 4);
    std::uniform_int_distribution<int> coin(0, 2);

    for (int i = 0; i < count; ++i) {
        const phys::Vec3 position{offset(rng), height(rng), offset(rng)};
        phys::Body body;
        if (coin(rng) == 0) {
            body = phys::make_body(phys::Sphere{size(rng) * phys::Real(0.6)}, 1, position);
        } else {
            // A box with three DIFFERENT side lengths tumbles in the most interesting way.
            const phys::Box box{{size(rng), size(rng), size(rng)}};
            body = phys::make_body(box, 1, position);
        }
        body.angular_velocity = {spin(rng), spin(rng), spin(rng)};
        // Drift toward the middle so bodies run into each other and contacts show up.
        // (They still pass THROUGH each other: responding to contacts is Milestone 4.)
        body.velocity = (phys::Vec3{0, 4, 0} - position) * phys::Real(0.35);
        body.restitution = phys::Real(0.5);
        world.add_body(body);
    }
}

/// Draws each contact as a red dot with a line along the contact normal (the direction that
/// would push the second body out of the first).
void draw_contacts(const phys::World& world) {
    for (const phys::Manifold& m : world.contacts()) {
        const Vector3 n = to_raylib(m.normal);
        for (const phys::Contact& c : m.points()) {
            const Vector3 p = to_raylib(c.point);
            DrawSphere(p, 0.07f, RED);
            DrawLine3D(p, {p.x + n.x * 0.6f, p.y + n.y * 0.6f, p.z + n.z * 0.6f}, RED);
        }
    }
}

/// Draws one body at its position with its orientation.
void draw_body(const phys::Body& b) {
    std::visit(
        phys::Overloaded{
            [&b](const phys::Sphere& s) {
                DrawSphere(to_raylib(b.position), static_cast<float>(s.radius), MAROON);
            },
            [&b](const phys::Box& box) {
                // raylib's DrawCube can't rotate, so we move the "drawing origin" to the
                // body, rotate it, and draw an upright cube there. rlgl keeps a stack of
                // transformations: push saves the current one, pop restores it.
                // A quaternion is converted back to "axis + angle" because that's what
                // rlRotatef wants: angle = 2*acos(w), axis = (x, y, z) (it normalizes it).
                const float w = std::clamp(static_cast<float>(b.orientation.w), -1.0f, 1.0f);
                const float angle_deg = 2.0f * std::acos(w) * (180.0f / std::numbers::pi_v<float>);
                const Vector3 axis = to_raylib({b.orientation.x, b.orientation.y, b.orientation.z});

                rlPushMatrix();
                rlTranslatef(static_cast<float>(b.position.x), static_cast<float>(b.position.y),
                             static_cast<float>(b.position.z));
                rlRotatef(angle_deg, axis.x, axis.y, axis.z);
                const Vector3 size = to_raylib(box.half_extents * phys::Real(2));
                DrawCube({0, 0, 0}, size.x, size.y, size.z, DARKBLUE);
                DrawCubeWires({0, 0, 0}, size.x, size.y, size.z, BLACK);
                rlPopMatrix();
            },
        },
        b.shape);
}

}  // namespace

int main() {
    SetConfigFlags(
        static_cast<unsigned int>(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT));
    InitWindow(1280, 720, "Physics Engine Sandbox");

    Camera3D camera{
        .position = {14.0f, 9.0f, 14.0f},
        .target = {0.0f, 3.0f, 0.0f},
        .up = {0.0f, 1.0f, 0.0f},
        .fovy = 45.0f,
        .projection = CAMERA_PERSPECTIVE,
    };

    phys::World world;
    world.settings().gravity = {};  // start in zero gravity so the tumbling is easy to watch
    std::mt19937 rng{42};
    spawn_bodies(world, rng, 12);

    phys::Real accumulator = 0;
    bool paused = false;
    bool orbit = true;
    bool gravity_on = false;
    bool show_contacts = true;

    while (!WindowShouldClose()) {
        // ---- Input ----
        if (IsKeyPressed(KEY_SPACE)) spawn_bodies(world, rng, 12);
        if (IsKeyPressed(KEY_R)) world.clear();
        if (IsKeyPressed(KEY_P)) paused = !paused;
        if (IsKeyPressed(KEY_O)) orbit = !orbit;
        if (IsKeyPressed(KEY_C)) show_contacts = !show_contacts;
        if (IsKeyPressed(KEY_G)) {
            gravity_on = !gravity_on;
            world.settings().gravity =
                gravity_on ? phys::Vec3{0, phys::Real(-9.81), 0} : phys::Vec3{};
        }
        if (orbit) UpdateCamera(&camera, CAMERA_ORBITAL);

        // ---- Fixed-timestep simulation ----
        if (!paused) {
            accumulator += static_cast<phys::Real>(GetFrameTime());
            int steps = 0;
            while (accumulator >= kFixedDt && steps < kMaxStepsPerFrame) {
                world.step(kFixedDt);
                accumulator -= kFixedDt;
                ++steps;
            }
            if (steps == kMaxStepsPerFrame) accumulator = 0;
        }

        // Collision detection once per frame, on the final positions we are about to draw.
        world.detect_contacts();

        // ---- Render ----
        BeginDrawing();
        ClearBackground(RAYWHITE);

        BeginMode3D(camera);
        DrawPlane({0.0f, 0.0f, 0.0f}, {40.0f, 40.0f}, LIGHTGRAY);
        DrawGrid(40, 1.0f);
        for (const phys::Body& b : world.bodies()) {
            draw_body(b);
        }
        if (show_contacts) draw_contacts(world);
        EndMode3D();

        DrawFPS(10, 10);
        DrawText(TextFormat("Bodies: %d   Contacts: %d   Gravity: %s",
                            static_cast<int>(world.bodies().size()),
                            static_cast<int>(world.contacts().size()), gravity_on ? "on" : "off"),
                 10, 35, 20, DARKGRAY);
        DrawText("SPACE spawn  R reset  P pause  O orbit  G gravity  C contacts", 10, 60, 20,
                 DARKGRAY);
        if (paused) DrawText("PAUSED", 10, 85, 20, RED);
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
