#pragma once

#include <raylib.h>

namespace sandbox {

/// A camera that circles a target point, controlled with the mouse:
///   right-drag  orbit around the target
///   scroll      zoom in and out
///   middle-drag pan the target across the scene
/// Stored as angles + distance (spherical coordinates) rather than a position, because
/// orbiting is then just changing two angles.
class OrbitCamera {
public:
    /// `mouse_free` is false while the mouse is over the UI or busy with a tool.
    void update(bool mouse_free, bool allow_zoom);

    /// The raylib camera for the current angles.
    [[nodiscard]] Camera3D camera() const;

    bool auto_orbit{false};

private:
    Vector3 target_{0.0f, 1.5f, 0.0f};
    float yaw_{0.8f};     // radians around the vertical axis
    float pitch_{0.45f};  // radians above the horizon
    float distance_{22.0f};
};

}  // namespace sandbox
