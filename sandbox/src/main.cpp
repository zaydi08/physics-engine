// Sandbox: a real-time 3D window that runs and draws the physics World.
// The engine (phys) knows nothing about rendering; this app is the only place raylib is used.

#include <random>

#include <raylib.h>

#include "phys/world.hpp"

namespace {

constexpr float kFixedDt = 1.0f / 120.0f;  // physics runs at 120 Hz regardless of frame rate
constexpr int kMaxStepsPerFrame = 8;       // guard against the "spiral of death"

Vector3 to_raylib(const phys::Vec3& v) { return {v.x, v.y, v.z}; }

void spawn_balls(phys::World& world, std::mt19937& rng, int count) {
    std::uniform_real_distribution<float> offset(-4.0f, 4.0f);
    std::uniform_real_distribution<float> height(4.0f, 12.0f);
    std::uniform_real_distribution<float> radius(0.2f, 0.6f);
    for (int i = 0; i < count; ++i) {
        world.add_body(phys::Body{
            .position = {offset(rng), height(rng), offset(rng)},
            .velocity = {0.0f, 0.0f, 0.0f},
            .radius = radius(rng),
            .inverse_mass = 1.0f,
            .restitution = 0.7f,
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

    float accumulator = 0.0f;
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
            accumulator += GetFrameTime();
            int steps = 0;
            while (accumulator >= kFixedDt && steps < kMaxStepsPerFrame) {
                world.step(kFixedDt);
                accumulator -= kFixedDt;
                ++steps;
            }
            if (steps == kMaxStepsPerFrame) accumulator = 0.0f;
        }

        // ---- Render ----
        BeginDrawing();
        ClearBackground(RAYWHITE);

        BeginMode3D(camera);
        DrawPlane({0.0f, 0.0f, 0.0f}, {40.0f, 40.0f}, LIGHTGRAY);
        DrawGrid(40, 1.0f);
        for (const phys::Body& b : world.bodies()) {
            DrawSphere(to_raylib(b.position), b.radius, MAROON);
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
