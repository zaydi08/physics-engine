#include "camera.hpp"

#include <algorithm>
#include <cmath>

namespace sandbox {

namespace {

/// Unit vector from the target toward the camera for the given angles.
Vector3 orbit_direction(float yaw, float pitch) {
    return {std::cos(pitch) * std::cos(yaw), std::sin(pitch), std::cos(pitch) * std::sin(yaw)};
}

}  // namespace

void OrbitCamera::update(bool mouse_free, bool allow_zoom) {
    const Vector2 delta = GetMouseDelta();

    if (auto_orbit) yaw_ += 0.15f * GetFrameTime();

    if (mouse_free && IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
        yaw_ += delta.x * 0.006f;
        pitch_ = std::clamp(pitch_ + delta.y * 0.006f, 0.05f, 1.5f);  // never below the floor
    }
    if (mouse_free && allow_zoom) {
        distance_ = std::clamp(distance_ * (1.0f - GetMouseWheelMove() * 0.1f), 3.0f, 90.0f);
    }
    if (mouse_free && IsMouseButtonDown(MOUSE_BUTTON_MIDDLE)) {
        // Pan along the ground: "right" and "forward" relative to where the camera looks.
        const Vector3 dir = orbit_direction(yaw_, pitch_);
        // The camera looks along -dir, so right = (-dir) x up = (dir.z, 0, -dir.x).
        const Vector3 right{dir.z, 0.0f, -dir.x};
        const Vector3 forward{-dir.x, 0.0f, -dir.z};
        const float speed = distance_ * 0.0015f;
        target_.x += (-right.x * delta.x + forward.x * delta.y) * speed;
        target_.z += (-right.z * delta.x + forward.z * delta.y) * speed;
    }
}

Camera3D OrbitCamera::camera() const {
    const Vector3 dir = orbit_direction(yaw_, pitch_);
    return Camera3D{
        .position = {target_.x + dir.x * distance_, target_.y + dir.y * distance_,
                     target_.z + dir.z * distance_},
        .target = target_,
        .up = {0.0f, 1.0f, 0.0f},
        .fovy = 45.0f,
        .projection = CAMERA_PERSPECTIVE,
    };
}

}  // namespace sandbox
