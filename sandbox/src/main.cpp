// Sandbox: a real-time 3D window that runs and draws the physics World, with an ImGui panel
// for spawning objects and mouse tools for placing, launching and grabbing them.
//
// The engine (phys) knows nothing about rendering or input; everything here is app code.

#include <chrono>
#include <cstddef>
#include <span>
#include <string_view>

#include <imgui.h>
#include <raylib.h>
#include <rlImGui.h>

#include "camera.hpp"
#include "phys/world.hpp"
#include "render.hpp"
#include "scene.hpp"
#include "tools.hpp"
#include "ui.hpp"

namespace {

constexpr phys::Real kFixedDt = phys::Real(1) / 120;  // physics runs at 120 Hz regardless of FPS
constexpr int kMaxStepsPerFrame = 8;                  // guard against the "spiral of death"

}  // namespace

int main(int argc, char** argv) {
    // `sandbox --screenshot out.png` renders two seconds, saves a screenshot and exits:
    // handy for README images and for checking the UI without clicking around.
    const std::span<char*> args{argv, static_cast<std::size_t>(argc)};
    const char* screenshot_file =
        (args.size() >= 3 && std::string_view{args[1]} == "--screenshot") ? args[2] : nullptr;
    int frame = 0;

    SetConfigFlags(
        static_cast<unsigned int>(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT));
    InitWindow(1440, 860, "Physics Engine Sandbox");
    rlImGuiSetup(true);  // dark theme

    sandbox::OrbitCamera orbit;
    sandbox::Tools tools;
    sandbox::SpawnSettings settings = sandbox::object_presets()[0].settings;
    sandbox::AppState app;

    phys::World world;
    sandbox::reset_scene(world);

    phys::Real accumulator = 0;

    while (!WindowShouldClose()) {
        // ImGui tells us whether IT wants the mouse/keyboard (e.g. you're dragging a slider);
        // if so the 3D view must ignore that input.
        const ImGuiIO& io = ImGui::GetIO();
        const bool mouse_free = !io.WantCaptureMouse;
        const bool keys_free = !io.WantCaptureKeyboard;

        // ---- Keyboard shortcuts ----
        if (keys_free) {
            if (IsKeyPressed(KEY_ONE)) tools.tool = sandbox::Tool::Place;
            if (IsKeyPressed(KEY_TWO)) tools.tool = sandbox::Tool::Slingshot;
            if (IsKeyPressed(KEY_THREE)) tools.tool = sandbox::Tool::Grab;
            if (IsKeyPressed(KEY_P)) app.paused = !app.paused;
            if (IsKeyPressed(KEY_N)) app.step_once = true;
            if (IsKeyPressed(KEY_C)) app.show_contacts = !app.show_contacts;
            if (IsKeyPressed(KEY_R)) {
                tools.release();
                sandbox::reset_scene(world);
            }
        }

        // ---- Camera and tools ----
        orbit.update(mouse_free || tools.busy(), !tools.busy());
        const Camera3D camera = orbit.camera();
        tools.update(world, settings, camera, mouse_free);

        // ---- Fixed-timestep simulation ----
        // Physics always advances in equal 1/120 s steps, however fast the screen refreshes:
        // the frame's elapsed time goes into an "accumulator" and we take as many whole
        // steps as fit. Equal steps keep the simulation stable and repeatable.
        int steps = 0;
        const auto start = std::chrono::steady_clock::now();
        if (!app.paused) {
            accumulator += static_cast<phys::Real>(GetFrameTime());
            while (accumulator >= kFixedDt && steps < kMaxStepsPerFrame) {
                tools.apply_forces(world);  // forces last one step, so re-apply each step
                world.step(kFixedDt);
                accumulator -= kFixedDt;
                ++steps;
            }
            if (steps == kMaxStepsPerFrame) accumulator = 0;
        } else if (app.step_once) {
            tools.apply_forces(world);
            world.step(kFixedDt);
            steps = 1;
        }
        app.step_once = false;
        if (steps > 0) {
            const std::chrono::duration<float, std::milli> elapsed =
                std::chrono::steady_clock::now() - start;
            // Smooth the readout so it's legible (exponential moving average).
            app.step_ms = 0.9f * app.step_ms + 0.1f * (elapsed.count() / static_cast<float>(steps));
        }
        app.steps_last_frame = steps;

        // ---- Render ----
        BeginDrawing();
        ClearBackground(Color{235, 240, 245, 255});

        BeginMode3D(camera);
        for (const phys::Body& b : world.bodies()) sandbox::draw_body(b);
        DrawGrid(60, 1.0f);
        if (app.show_contacts) sandbox::draw_contacts(world);
        tools.draw(world, settings);
        EndMode3D();

        rlImGuiBegin();
        const phys::Vec3 scene_spot{static_cast<phys::Real>(camera.target.x), 0,
                                    static_cast<phys::Real>(camera.target.z)};
        sandbox::draw_panel(app, settings, tools, world, orbit, scene_spot);
        rlImGuiEnd();

        EndDrawing();

        if (screenshot_file != nullptr && ++frame == 120) {
            TakeScreenshot(screenshot_file);  // saved in the working directory
            break;
        }
    }

    rlImGuiShutdown();
    CloseWindow();
    return 0;
}
