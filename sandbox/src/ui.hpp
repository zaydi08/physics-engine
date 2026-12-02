#pragma once

// The Dear ImGui control panel.

#include "camera.hpp"
#include "phys/world.hpp"
#include "scene.hpp"
#include "tools.hpp"

namespace sandbox {

/// App-level switches the panel can flip (the rest it edits in place).
struct AppState {
    bool paused{false};
    bool step_once{false};  // advance exactly one physics step while paused
    bool show_contacts{false};
    bool instanced{true};  // GPU-instanced drawing (fast) vs one draw call per body
    bool gravity_on{true};
    float gravity_strength{9.81f};
    float step_ms{0.0f};  // average time per physics step, for the stats readout
    int steps_last_frame{0};
};

/// Draws the panel and applies whatever the user changed. Call between rlImGuiBegin/End.
void draw_panel(AppState& app, SpawnSettings& settings, Tools& tools, phys::World& world,
                OrbitCamera& orbit, const phys::Vec3& scene_spot);

}  // namespace sandbox
