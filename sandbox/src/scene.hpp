#pragma once

// What can be spawned (shapes, sizes, materials, presets) and ready-made scenes.

#include <array>
#include <cstddef>
#include <span>

#include <raylib.h>

#include "phys/world.hpp"

namespace sandbox {

/// A surface material: how bouncy and how grippy, plus the color it's drawn in.
struct Material {
    const char* name;
    float restitution;  // 0 = no bounce, 1 = perfectly elastic
    float friction;     // 0 = ice, ~1 = rubber
    Color color;
};

/// The materials offered in the panel. constexpr: the table is built at compile time and
/// costs nothing at startup.
inline constexpr std::array<Material, 5> kMaterials{{
    {"Wood", 0.30f, 0.60f, Color{176, 124, 74, 255}},
    {"Rubber", 0.85f, 0.95f, Color{205, 55, 55, 255}},
    {"Steel", 0.40f, 0.35f, Color{150, 160, 175, 255}},
    {"Ice", 0.10f, 0.03f, Color{165, 215, 245, 255}},
    {"Super ball", 0.95f, 0.50f, Color{255, 165, 0, 255}},
}};

enum class ShapeKind { Sphere, Box };

/// Everything the spawn tools need to build the next object. Kept in float (not phys::Real)
/// because it's edited by UI sliders, which work in float.
struct SpawnSettings {
    ShapeKind shape{ShapeKind::Box};
    float radius{0.5f};              // sphere
    Vector3 size{1.0f, 1.0f, 1.0f};  // box: full width, height, depth
    float mass{1.0f};                // kilograms
    std::size_t material{0};         // index into kMaterials
    Color color{kMaterials[0].color};

    // Click-to-place extras.
    float drop_height{0.0f};    // extra height above the surface it's placed on
    Vector3 velocity{0, 0, 0};  // initial velocity, m/s
    Vector3 spin{0, 0, 0};      // initial angular velocity, rad/s

    // Slingshot.
    float launch_power{5.0f};   // launch speed (m/s) per metre of drag
    float launch_angle{30.0f};  // degrees above horizontal
};

/// A named, ready-to-use SpawnSettings ("Bowling ball", "Crate", ...).
struct ObjectPreset {
    const char* name;
    SpawnSettings settings;
};

/// The presets shown in the panel.
[[nodiscard]] std::span<const ObjectPreset> object_presets();

/// Builds a body from the settings at `position`, with the material and color applied.
[[nodiscard]] phys::Body make_object(const SpawnSettings& settings, const phys::Vec3& position);

/// How far the object reaches from its center along unit direction `n` (unrotated). Used to
/// sit a new object exactly on top of the surface you clicked.
[[nodiscard]] phys::Real extent_along(const SpawnSettings& settings, const phys::Vec3& n);

// ---- Scenes ----

/// A big static box whose top face is at y = 0.
void add_floor(phys::World& world);

/// Clears everything and rebuilds the starting scene.
void reset_scene(phys::World& world);

/// Removes every body except the floor (static bodies are kept).
void clear_objects(phys::World& world);

void build_tower(phys::World& world, phys::Vec3 base, int height);
void build_pyramid(phys::World& world, phys::Vec3 base, int rows);
void build_dominoes(phys::World& world, phys::Vec3 start, int count);
void build_wall(phys::World& world, phys::Vec3 center, int columns, int rows);

/// `count` boxes and balls resting in a square grid around the origin, not touching each
/// other: the stress test for rendering and physics.
void build_grid(phys::World& world, int count);

// ---- Colors are stored in Body::user_data ----

[[nodiscard]] std::uint64_t pack_color(Color c);
[[nodiscard]] Color unpack_color(std::uint64_t data);

/// The color to draw a body in: its stored color, darker while it is asleep.
[[nodiscard]] Color display_color(const phys::Body& body);

}  // namespace sandbox
