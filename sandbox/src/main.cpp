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

phys::Vec3 to_phys(const Vector3& v) {
    return {static_cast<phys::Real>(v.x), static_cast<phys::Real>(v.y),
            static_cast<phys::Real>(v.z)};
}

/// The ground: a big static (mass 0) box whose top face is at y = 0.
void add_floor(phys::World& world) {
    phys::Body floor = phys::make_body(phys::Box{{20, phys::Real(0.5), 20}}, 0, {0, -0.5f, 0});
    floor.friction = phys::Real(0.6);
    world.add_body(floor);
}

/// Drops a mix of boxes and balls from above, each spinning a little.
void spawn_bodies(phys::World& world, std::mt19937& rng, int count) {
    std::uniform_real_distribution<phys::Real> offset(-4, 4);
    std::uniform_real_distribution<phys::Real> height(3, 9);
    std::uniform_real_distribution<phys::Real> size(phys::Real(0.3), phys::Real(0.8));
    std::uniform_real_distribution<phys::Real> spin(-3, 3);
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
        body.restitution = phys::Real(0.3);
        world.add_body(body);
    }
}

/// Builds a tower of unit cubes at a random spot. Stacks are the classic stress test for a
/// physics solver: every box rests on the one below, so errors pile up toward the top.
void build_tower(phys::World& world, std::mt19937& rng, int height) {
    std::uniform_real_distribution<phys::Real> spot(-5, 5);
    const phys::Real x = spot(rng);
    const phys::Real z = spot(rng);
    for (int i = 0; i < height; ++i) {
        // Tiny gaps so the boxes settle onto each other instead of starting overlapped.
        const phys::Real y = phys::Real(0.5) + static_cast<phys::Real>(i) * phys::Real(1.01);
        phys::Body box = phys::make_body(phys::Box{{0.5f, 0.5f, 0.5f}}, 1, {x, y, z});
        box.restitution = 0;
        world.add_body(box);
    }
}

/// Throws a heavy ball from the camera toward whatever the camera is looking at.
void throw_ball(phys::World& world, const Camera3D& camera) {
    const phys::Vec3 from = to_phys(camera.position);
    const phys::Vec3 direction = phys::normalized(to_phys(camera.target) - from);
    phys::Body ball = phys::make_body(phys::Sphere{phys::Real(0.4)}, 8, from);
    ball.velocity = direction * phys::Real(25);
    ball.restitution = phys::Real(0.2);
    world.add_body(ball);
}

void reset_scene(phys::World& world, std::mt19937& rng) {
    world.clear();
    add_floor(world);
    spawn_bodies(world, rng, 12);
    build_tower(world, rng, 6);
}

/// Draws each contact as a red dot with a line along the contact normal (the direction that
/// would push the second body out of the first).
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

/// Draws one body at its position with its orientation.
void draw_body(const phys::Body& b) {
    const bool is_static = b.inverse_mass <= phys::Real(0);
    std::visit(
        phys::Overloaded{
            [&b](const phys::Sphere& s) {
                DrawSphere(to_raylib(b.position), static_cast<float>(s.radius), MAROON);
            },
            [&b, is_static](const phys::Box& box) {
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
                DrawCube({0, 0, 0}, size.x, size.y, size.z, is_static ? LIGHTGRAY : DARKBLUE);
                if (!is_static) DrawCubeWires({0, 0, 0}, size.x, size.y, size.z, BLACK);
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
        .position = {16.0f, 10.0f, 16.0f},
        .target = {0.0f, 2.0f, 0.0f},
        .up = {0.0f, 1.0f, 0.0f},
        .fovy = 45.0f,
        .projection = CAMERA_PERSPECTIVE,
    };

    phys::World world;
    std::mt19937 rng{42};
    reset_scene(world, rng);

    phys::Real accumulator = 0;
    bool paused = false;
    bool orbit = true;
    bool gravity_on = true;
    bool show_contacts = false;

    while (!WindowShouldClose()) {
        // ---- Input ----
        if (IsKeyPressed(KEY_SPACE)) spawn_bodies(world, rng, 12);
        if (IsKeyPressed(KEY_T)) build_tower(world, rng, 6);
        if (IsKeyPressed(KEY_B)) throw_ball(world, camera);
        if (IsKeyPressed(KEY_R)) reset_scene(world, rng);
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
        // Each step detects contacts and solves them, so the contacts drawn below are the
        // ones from the most recent step.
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

        // ---- Render ----
        BeginDrawing();
        ClearBackground(RAYWHITE);

        BeginMode3D(camera);
        for (const phys::Body& b : world.bodies()) {
            draw_body(b);
        }
        DrawGrid(40, 1.0f);
        if (show_contacts) draw_contacts(world);
        EndMode3D();

        DrawFPS(10, 10);
        DrawText(TextFormat("Bodies: %d   Contacts: %d   Gravity: %s",
                            static_cast<int>(world.bodies().size()),
                            static_cast<int>(world.contacts().size()), gravity_on ? "on" : "off"),
                 10, 35, 20, DARKGRAY);
        DrawText(
            "SPACE drop  T tower  B throw ball  R reset  P pause  O orbit  G gravity  C contacts",
            10, 60, 20, DARKGRAY);
        if (paused) DrawText("PAUSED", 10, 85, 20, RED);
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
