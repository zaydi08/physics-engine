#pragma once

// The mouse tools: click to place, slingshot launch, grab-and-drag, and explode.

#include <optional>
#include <vector>

#include <raylib.h>

#include "phys/forces.hpp"
#include "phys/world.hpp"
#include "scene.hpp"

namespace sandbox {

enum class Tool { Place, Slingshot, Grab, Explode };

/// Explode-tool settings, edited by the panel (float for the UI sliders).
struct ExplosionSettings {
    float radius{6.0f};    // metres
    float impulse{80.0f};  // N*s at the center
    float lift{0.3f};      // extra upward share
};

class Tools {
public:
    Tool tool{Tool::Place};
    ExplosionSettings explosion;

    /// Call once per frame, before stepping physics. Reads the mouse, spawns objects, starts
    /// and ends grabs. `mouse_free` is false while the mouse is over the UI panel.
    void update(phys::World& world, const SpawnSettings& settings, const Camera3D& camera,
                bool mouse_free);

    /// Call before EVERY physics step: applies the grab spring force. Forces only last one
    /// step, so with several steps per frame it must be re-applied each time.
    void apply_forces(phys::World& world) const;

    /// Draws the ghost preview, slingshot band and trajectory, or grab line (inside 3D mode).
    void draw(const phys::World& world, const SpawnSettings& settings) const;

    /// Sets off an explosion at `center` with the current settings, plus its visual effect.
    void detonate(phys::World& world, const phys::Vec3& center);

    /// True while dragging something; the camera then leaves the scroll wheel to the tool.
    [[nodiscard]] bool busy() const { return grabbed_.has_value() || aiming_; }

    /// Forget any grabbed body (call after the world is cleared or reset).
    void release() {
        grabbed_.reset();
        aiming_ = false;
    }

private:
    /// Where a new object would go for the current hover: on the surface under the mouse.
    [[nodiscard]] std::optional<phys::Vec3> placement(const SpawnSettings& settings) const;

    /// The launch velocity for the current slingshot drag.
    [[nodiscard]] phys::Vec3 launch_velocity(const SpawnSettings& settings) const;

    std::optional<phys::RayHit> hover_;  // what the mouse is pointing at
    Ray mouse_ray_{};

    // Slingshot state.
    bool aiming_{false};
    phys::Vec3 aim_start_{};    // where the object will be launched from
    phys::Vec3 aim_current_{};  // where the mouse is dragging, on the launch height plane

    // Explosion visual effects: each blast is drawn for a fraction of a second.
    struct Blast {
        phys::Vec3 center;
        float radius;
        float age;  // seconds since detonation
    };
    std::vector<Blast> blasts_;

    // Grab state.
    std::optional<phys::BodyId> grabbed_;
    phys::Vec3 grab_local_{};  // grabbed point in the body's own frame (moves with the body)
    phys::Real grab_distance_{};
    phys::Vec3 grab_target_{};  // where the mouse wants that point to be
};

}  // namespace sandbox
