// Sandbox: a real-time 3D window that runs and draws the physics World, with an ImGui panel
// for spawning objects and mouse tools for placing, launching and grabbing them.
//
// The engine (phys) knows nothing about rendering or input; everything here is app code.

#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <span>
#include <string_view>

#include <imgui.h>
#include <raylib.h>
#include <rlImGui.h>

#include "camera.hpp"
#include "instanced_renderer.hpp"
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
    // Command-line options:
    //   --screenshot out.png   render two seconds, save a screenshot, exit (README images)
    //   --stress N             N bodies, vsync off, physics paused: time 300 frames of
    //                          rendering, print the averages, exit (render benchmark)
    const std::span<char*> args{argv, static_cast<std::size_t>(argc)};
    const char* screenshot_file = nullptr;
    int stress_bodies = 0;
    bool legacy_render = false;  // --legacy-render: one draw call per body, for comparison
    bool demo_blast = false;     // --blast: detonate beside the tower (for screenshots)
    for (std::size_t i = 1; i < args.size(); ++i) {
        const std::string_view arg{args[i]};
        const bool has_value = i + 1 < args.size();
        if (arg == "--screenshot" && has_value) screenshot_file = args[i + 1];
        if (arg == "--stress" && has_value) stress_bodies = std::atoi(args[i + 1]);
        if (arg == "--legacy-render") legacy_render = true;
        if (arg == "--blast") demo_blast = true;
    }
    const bool stress = stress_bodies > 0;
    int frame = 0;
    double render_ms_total = 0;

    // Vsync caps the frame rate at the display's refresh rate, which would hide the real
    // render cost, so the benchmark turns it off.
    unsigned int flags = FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE;
    if (!stress) flags |= FLAG_VSYNC_HINT;
    SetConfigFlags(flags);
    InitWindow(1440, 860, "Physics Engine Sandbox");
    rlImGuiSetup(true);                                                  // dark theme
    if (stress) ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NoMouse;  // panel ignores clicks too

    // GPU resources need the window's OpenGL context, so the renderer is created after
    // InitWindow and destroyed (reset) before CloseWindow.
    auto renderer = std::make_unique<sandbox::InstancedRenderer>();

    sandbox::OrbitCamera orbit;
    sandbox::Tools tools;
    sandbox::SpawnSettings settings = sandbox::object_presets()[0].settings;
    sandbox::AppState app;
    app.instanced = !legacy_render;

    phys::World world;
    if (stress) {
        world.clear();
        sandbox::add_floor(world);
        sandbox::build_grid(world, stress_bodies);
        app.paused = true;  // measure drawing only
    } else {
        sandbox::reset_scene(world);
    }

    phys::Real accumulator = 0;

    while (!WindowShouldClose()) {
        // ImGui tells us whether IT wants the mouse/keyboard (e.g. you're dragging a slider);
        // if so the 3D view must ignore that input.
        const ImGuiIO& io = ImGui::GetIO();
        // The stress benchmark ignores all input so a stray click or key can't change the scene
        // mid-measurement.
        const bool mouse_free = !stress && !io.WantCaptureMouse;
        const bool keys_free = !stress && !io.WantCaptureKeyboard;

        // ---- Keyboard shortcuts ----
        if (keys_free) {
            if (IsKeyPressed(KEY_ONE)) tools.tool = sandbox::Tool::Place;
            if (IsKeyPressed(KEY_TWO)) tools.tool = sandbox::Tool::Slingshot;
            if (IsKeyPressed(KEY_THREE)) tools.tool = sandbox::Tool::Grab;
            if (IsKeyPressed(KEY_FOUR)) tools.tool = sandbox::Tool::Explode;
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
        const auto render_start = std::chrono::steady_clock::now();
        BeginDrawing();
        ClearBackground(Color{235, 240, 245, 255});

        BeginMode3D(camera);
        if (app.instanced) {
            renderer->draw(world);  // one draw call per shape type
        } else {
            for (const phys::Body& b : world.bodies()) sandbox::draw_body(b);  // one per body
        }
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
        const std::chrono::duration<double, std::milli> render_time =
            std::chrono::steady_clock::now() - render_start;

        ++frame;
        if (stress) {
            // Skip the first 60 frames: shaders compile and buffers upload while warming up.
            if (frame > 60) render_ms_total += render_time.count();
            if (frame == 360) {
                const double avg = render_ms_total / 300.0;
                std::printf("STRESS %s bodies=%d avg_frame_ms=%.3f fps=%.1f\n",
                            app.instanced ? "instanced" : "legacy",
                            static_cast<int>(world.bodies().size()), avg, 1000.0 / avg);
                break;
            }
        }
        // --blast with --screenshot: set off an explosion between the tower and the pyramid
        // a moment before the picture, so the shockwave and flying debris are in shot.
        if (demo_blast && frame == 100) {
            tools.detonate(world, {-1, phys::Real(0.3), -3});
        }
        if (screenshot_file != nullptr && frame == (demo_blast ? 112 : 120)) {
            TakeScreenshot(screenshot_file);  // saved in the working directory
            break;
        }
    }

    if (stress && frame < 360) {
        std::printf("STRESS stopped early after %d frames (window closed)\n", frame);
    }
    renderer.reset();
    rlImGuiShutdown();
    CloseWindow();
    return 0;
}
