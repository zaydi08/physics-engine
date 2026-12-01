// Sandbox: a real-time 3D window that runs and draws the physics World.
// The engine (phys) knows nothing about rendering; this app is the only place raylib is used.

#include <random>

#include <raylib.h>

#include "phys/world.hpp"

namespace {

constexpr phys::Real kFixedDt =
    phys::Real(1) / 120;              // physics runs at 120 Hz regardless of frame rate
constexpr int kMaxStepsPerFrame = 8;  // guard against the "spiral of death"

// raylib always draws with float, so convert explicitly (a no-op when Real is float).
Vector3 to_raylib(const phys::Vec3& v) {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}

void spawn_balls(phys::World& world, std::mt19937& rng, int count) {
    std::uniform_real_distribution<phys::Real> offset(-4, 4);
    std::uniform_real_distribution<phys::Real> height(4, 12);
    std::uniform_real_distribution<phys::Real> radius(phys::Real(0.2), phys::Real(0.6));
    for (int i = 0; i < count; ++i) {
        world.add_body(phys::Body{
            .position = {offset(rng), height(rng), offset(rng)},
            .velocity = {},
            .radius = radius(rng),
            .inverse_mass = 1,
            .restitution = phys::Real(0.7),
        });
    }
}

}  // namespace

int main() {
    SetConfigFlags(
        static_cast<unsigned int>(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT));
    InitWindow(1280, 720, "Physics Engine Sandbox");

    Camera3D camera{
        .position = {14.0f, 9.0f, 14.0f},
        .target = {0.0f, 1.0f, 0.0f},
        .up = {0.0f, 1.0f, 0.0f},
        .fovy = 45.0f,
        .projection = CAMERA_PERSPECTIVE,
    };

    phys::World world;
    std::mt19937 rng{42};
    spawn_balls(world, rng, 25);

    phys::Real accumulator = 0;
    bool paused = false;
    bool orbit = true;

    while (!WindowShouldClose()) {
        // ---- Input ----
        if (IsKeyPressed(KEY_SPACE)) spawn_balls(world, rng, 25);
        if (IsKeyPressed(KEY_R)) world.clear();
        if (IsKeyPressed(KEY_P)) paused = !paused;
        if (IsKeyPressed(KEY_O)) orbit = !orbit;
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

        // ---- Render ----
        BeginDrawing();
        ClearBackground(RAYWHITE);

        BeginMode3D(camera);
        DrawPlane({0.0f, 0.0f, 0.0f}, {40.0f, 40.0f}, LIGHTGRAY);
        DrawGrid(40, 1.0f);
        for (const phys::Body& b : world.bodies()) {
            DrawSphere(to_raylib(b.position), static_cast<float>(b.radius), MAROON);
        }
        EndMode3D();

        DrawFPS(10, 10);
        DrawText(TextFormat("Bodies: %d", static_cast<int>(world.bodies().size())), 10, 35, 20,
                 DARKGRAY);
        DrawText("SPACE spawn  R reset  P pause  O orbit camera", 10, 60, 20, DARKGRAY);
        if (paused) DrawText("PAUSED", 10, 85, 20, RED);
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
