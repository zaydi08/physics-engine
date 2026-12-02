#include "ui.hpp"

#include <algorithm>
#include <cstddef>
#include <thread>

#include <imgui.h>

namespace sandbox {

namespace {

// Dear ImGui is an IMMEDIATE-MODE UI: there are no widget objects to create and keep around.
// Every frame you simply call ImGui::SliderFloat("Mass", &mass, ...); it draws the slider AND
// writes the new value straight into your variable if the user dragged it. The whole panel is
// just this function, re-run 60+ times a second. That's why it's so popular for engine tools.

void color_picker(const char* label, Color& c) {
    float rgb[3] = {static_cast<float>(c.r) / 255.0f, static_cast<float>(c.g) / 255.0f,
                    static_cast<float>(c.b) / 255.0f};
    if (ImGui::ColorEdit3(label, rgb)) {
        c.r = static_cast<unsigned char>(rgb[0] * 255.0f);
        c.g = static_cast<unsigned char>(rgb[1] * 255.0f);
        c.b = static_cast<unsigned char>(rgb[2] * 255.0f);
    }
}

void object_section(SpawnSettings& s) {
    // Presets fill in every setting at once.
    if (ImGui::BeginCombo("Preset", "Choose...")) {
        for (const ObjectPreset& preset : object_presets()) {
            if (ImGui::Selectable(preset.name)) s = preset.settings;
        }
        ImGui::EndCombo();
    }

    int shape = s.shape == ShapeKind::Sphere ? 0 : 1;
    ImGui::RadioButton("Sphere", &shape, 0);
    ImGui::SameLine();
    ImGui::RadioButton("Box", &shape, 1);
    s.shape = shape == 0 ? ShapeKind::Sphere : ShapeKind::Box;

    if (s.shape == ShapeKind::Sphere) {
        ImGui::SliderFloat("Radius (m)", &s.radius, 0.1f, 2.0f);
    } else {
        ImGui::SliderFloat("Width (m)", &s.size.x, 0.1f, 6.0f);
        ImGui::SliderFloat("Height (m)", &s.size.y, 0.1f, 6.0f);
        ImGui::SliderFloat("Depth (m)", &s.size.z, 0.1f, 6.0f);
    }
    // Logarithmic: equal slider distance from 0.1 to 1 kg as from 100 to 1000 kg.
    ImGui::SliderFloat("Mass (kg)", &s.mass, 0.1f, 1000.0f, "%.1f", ImGuiSliderFlags_Logarithmic);

    const Material& current = kMaterials[s.material];
    if (ImGui::BeginCombo("Material", current.name)) {
        for (std::size_t i = 0; i < kMaterials.size(); ++i) {
            if (ImGui::Selectable(kMaterials[i].name, i == s.material)) {
                s.material = i;
                s.color = kMaterials[i].color;
            }
        }
        ImGui::EndCombo();
    }
    ImGui::TextDisabled("bounce %.2f   friction %.2f", static_cast<double>(current.restitution),
                        static_cast<double>(current.friction));
    color_picker("Color", s.color);
}

void tool_section(SpawnSettings& s, Tools& tools) {
    int tool = static_cast<int>(tools.tool);
    ImGui::RadioButton("Place (1)", &tool, 0);
    ImGui::SameLine();
    ImGui::RadioButton("Slingshot (2)", &tool, 1);
    ImGui::RadioButton("Grab (3)", &tool, 2);  // second row: four buttons don't fit in one
    ImGui::SameLine();
    ImGui::RadioButton("Explode (4)", &tool, 3);
    if (tool != static_cast<int>(tools.tool)) {
        tools.release();
        tools.tool = static_cast<Tool>(tool);
    }

    switch (tools.tool) {
        case Tool::Place:
            ImGui::TextWrapped("Click a surface to drop the object there.");
            ImGui::SliderFloat("Drop height (m)", &s.drop_height, 0.0f, 10.0f);
            ImGui::DragFloat3("Velocity (m/s)", &s.velocity.x, 0.1f, -50.0f, 50.0f);
            ImGui::DragFloat3("Spin (rad/s)", &s.spin.x, 0.1f, -30.0f, 30.0f);
            break;
        case Tool::Slingshot:
            ImGui::TextWrapped(
                "Click a surface, drag BACK, release. The dots show the predicted flight.");
            ImGui::SliderFloat("Power (m/s per m)", &s.launch_power, 1.0f, 20.0f);
            ImGui::SliderFloat("Angle (deg)", &s.launch_angle, 0.0f, 80.0f);
            break;
        case Tool::Grab:
            ImGui::TextWrapped(
                "Click and hold an object to pick it up. Scroll to move it nearer or farther.");
            break;
        case Tool::Explode:
            ImGui::TextWrapped(
                "Click anywhere to detonate. The red ring shows the blast radius. Heavier "
                "objects fly less far; a blast beside an object also sets it spinning.");
            ImGui::SliderFloat("Radius (m)", &tools.explosion.radius, 1.0f, 20.0f);
            ImGui::SliderFloat("Strength (N*s)", &tools.explosion.impulse, 5.0f, 1000.0f, "%.0f",
                               ImGuiSliderFlags_Logarithmic);
            ImGui::SliderFloat("Upward lift", &tools.explosion.lift, 0.0f, 1.5f);
            break;
    }
}

void scene_section(phys::World& world, Tools& tools, const phys::Vec3& spot) {
    ImGui::TextDisabled("Built at the point the camera is looking at.");
    if (ImGui::Button("Tower")) build_tower(world, spot, 8);
    ImGui::SameLine();
    if (ImGui::Button("Pyramid")) build_pyramid(world, spot, 5);
    ImGui::SameLine();
    if (ImGui::Button("Dominoes")) build_dominoes(world, spot, 16);
    ImGui::SameLine();
    if (ImGui::Button("Brick wall")) build_wall(world, spot, 8, 6);
    if (ImGui::Button("Clear objects")) {
        tools.release();
        clear_objects(world);
    }
    ImGui::SameLine();
    if (ImGui::Button("Reset scene (R)")) {
        tools.release();
        reset_scene(world);
    }
    // Stress test: replaces everything with a big grid, to see how far rendering and
    // physics scale. Watch the FPS and ms/step readouts at the top of the panel.
    static int stress_count = 1000;
    ImGui::SetNextItemWidth(120.0f);
    ImGui::SliderInt("##stress", &stress_count, 100, 4000);
    ImGui::SameLine();
    if (ImGui::Button("Stress test")) {
        tools.release();
        clear_objects(world);
        build_grid(world, stress_count);
    }
}

void world_section(AppState& app, phys::World& world, OrbitCamera& orbit) {
    ImGui::Checkbox("Gravity", &app.gravity_on);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(140.0f);
    ImGui::SliderFloat("##g", &app.gravity_strength, 0.0f, 30.0f, "%.2f m/s^2");

    ImGui::Checkbox("Paused (P)", &app.paused);
    ImGui::SameLine();
    if (ImGui::Button("Step (N)")) app.step_once = true;
    ImGui::Checkbox("Show contacts (C)", &app.show_contacts);
    ImGui::SameLine();
    ImGui::Checkbox("Auto-orbit", &orbit.auto_orbit);
    ImGui::Checkbox("Instanced rendering", &app.instanced);
    ImGui::SetItemTooltip(
        "On: one GPU draw call per shape type, with lighting.\nOff: one call per body (the old "
        "way). Compare the FPS with a stress test.");
    bool sleeping = world.settings().sleep.enabled;
    if (ImGui::Checkbox("Sleeping", &sleeping)) {
        world.settings().sleep.enabled = sleeping;
        if (!sleeping) world.wake_all();
    }
    ImGui::SetItemTooltip(
        "Bodies that stay still for half a second stop being simulated until something\n"
        "touches them. Sleeping bodies are drawn darker. Big piles get much cheaper.");

    // Live solver tuning: watch what happens to a tall tower as you change these.
    phys::SolverSettings& solver = world.settings().solver;
    ImGui::SeparatorText("Solver");
    ImGui::SliderInt("Iterations", &solver.iterations, 1, 50);
    ImGui::Checkbox("Warm starting", &solver.warm_starting);
    ImGui::SetItemTooltip(
        "Start each step from last step's contact impulses instead of zero.\n"
        "Turn it off next to a tall tower and watch the stack start to sag and creep.");

    // Threads: 0 means one per CPU core. The result is identical for every setting (the
    // engine is deterministic), only the speed changes: watch "ms/step" at the top.
    const int cores = static_cast<int>(std::max(1U, std::thread::hardware_concurrency()));
    int threads = static_cast<int>(world.settings().threads);
    if (ImGui::SliderInt("Threads", &threads, 0, cores, threads == 0 ? "all cores" : "%d")) {
        world.settings().threads = static_cast<unsigned>(threads);
    }
    ImGui::SetItemTooltip(
        "Handing work to other cores costs time too, so the engine only splits up big\n"
        "scenes. Try it with a stress test of 2000+ bodies; small scenes won't change.");
    float baumgarte = static_cast<float>(solver.baumgarte);
    if (ImGui::SliderFloat("Baumgarte", &baumgarte, 0.0f, 1.0f)) {
        solver.baumgarte = static_cast<phys::Real>(baumgarte);
    }
    float slop = static_cast<float>(solver.slop);
    if (ImGui::SliderFloat("Slop (m)", &slop, 0.0f, 0.05f, "%.3f")) {
        solver.slop = static_cast<phys::Real>(slop);
    }
    float threshold = static_cast<float>(solver.restitution_threshold);
    if (ImGui::SliderFloat("Bounce threshold (m/s)", &threshold, 0.0f, 5.0f)) {
        solver.restitution_threshold = static_cast<phys::Real>(threshold);
    }
    float tolerance = static_cast<float>(solver.convergence_tolerance);
    if (ImGui::SliderFloat("Early-stop tolerance", &tolerance, 0.0f, 0.01f, "%.5f",
                           ImGuiSliderFlags_Logarithmic)) {
        solver.convergence_tolerance = static_cast<phys::Real>(tolerance);
    }
    ImGui::SetItemTooltip(
        "The solver stops its passes early once contacts change by less than this.\n"
        "0 = always run every iteration.");
    if (ImGui::Button("Restore solver defaults")) solver = phys::SolverSettings{};

    // Sleeping bodies ignore setting changes, so wake everything when gravity changes, or
    // a sleeping tower would hang in mid-air after gravity is switched back on.
    const phys::Vec3 gravity =
        app.gravity_on ? phys::Vec3{0, -static_cast<phys::Real>(app.gravity_strength), 0}
                       : phys::Vec3{};
    if (!(gravity == world.settings().gravity)) {
        world.settings().gravity = gravity;
        world.wake_all();
    }
}

}  // namespace

void draw_panel(AppState& app, SpawnSettings& settings, Tools& tools, phys::World& world,
                OrbitCamera& orbit, const phys::Vec3& scene_spot) {
    ImGui::SetNextWindowPos({10, 10}, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize({360, 0}, ImGuiCond_FirstUseEver);
    ImGui::Begin("Physics Sandbox");

    int asleep = 0;
    for (const phys::Body& b : world.bodies()) {
        if (!b.awake && b.inverse_mass > 0) ++asleep;
    }
    ImGui::Text("%d FPS   %d bodies (%d asleep)   %d contacts", GetFPS(),
                static_cast<int>(world.bodies().size()), asleep,
                static_cast<int>(world.contacts().size()));
    ImGui::Text("physics: %.2f ms/step   x%d steps/frame", static_cast<double>(app.step_ms),
                app.steps_last_frame);

    if (ImGui::CollapsingHeader("Tool", ImGuiTreeNodeFlags_DefaultOpen))
        tool_section(settings, tools);
    if (ImGui::CollapsingHeader("Object", ImGuiTreeNodeFlags_DefaultOpen)) object_section(settings);
    if (ImGui::CollapsingHeader("Scenes", ImGuiTreeNodeFlags_DefaultOpen))
        scene_section(world, tools, scene_spot);
    if (ImGui::CollapsingHeader("World")) world_section(app, world, orbit);
    if (ImGui::CollapsingHeader("Controls")) {
        ImGui::BulletText("Right-drag: orbit camera");
        ImGui::BulletText("Scroll: zoom (or move a grabbed object)");
        ImGui::BulletText("Middle-drag: pan");
        ImGui::BulletText("1 / 2 / 3 / 4: Place / Slingshot / Grab / Explode");
        ImGui::BulletText("P pause, N step, C contacts, R reset");
    }
    ImGui::End();
}

}  // namespace sandbox
