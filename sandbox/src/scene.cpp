#include "scene.hpp"

#include <cmath>
#include <numbers>
#include <vector>

namespace sandbox {

namespace {

using phys::Real;
using phys::Vec3;

constexpr SpawnSettings box_preset(Vector3 size, float mass, std::size_t material) {
    SpawnSettings s;
    s.shape = ShapeKind::Box;
    s.size = size;
    s.mass = mass;
    s.material = material;
    s.color = kMaterials[material].color;
    return s;
}

constexpr SpawnSettings sphere_preset(float radius, float mass, std::size_t material) {
    SpawnSettings s;
    s.shape = ShapeKind::Sphere;
    s.radius = radius;
    s.mass = mass;
    s.material = material;
    s.color = kMaterials[material].color;
    return s;
}

// Material indices into kMaterials, named so the presets below read clearly.
constexpr std::size_t kWood = 0;
constexpr std::size_t kRubber = 1;
constexpr std::size_t kSteel = 2;  // used by the steel ball preset
constexpr std::size_t kIce = 3;
constexpr std::size_t kSuperBall = 4;

// Sizes are real-world-ish but scaled up so everything is easy to see and click.
constexpr std::array<ObjectPreset, 9> kPresets{{
    {"Crate", box_preset({1.0f, 1.0f, 1.0f}, 10.0f, kWood)},
    {"Plank", box_preset({3.0f, 0.2f, 0.6f}, 4.0f, kWood)},
    {"Domino", box_preset({0.2f, 1.0f, 0.5f}, 1.0f, kWood)},
    {"Brick", box_preset({1.0f, 0.5f, 0.5f}, 3.0f, kWood)},
    {"Ice block", box_preset({1.0f, 0.6f, 1.0f}, 5.0f, kIce)},
    {"Steel ball", sphere_preset(0.4f, 30.0f, kSteel)},
    {"Bowling ball", sphere_preset(0.45f, 7.0f, kRubber)},
    {"Beach ball", sphere_preset(0.7f, 0.3f, kRubber)},
    {"Super ball", sphere_preset(0.3f, 0.5f, kSuperBall)},
}};

/// The same color a little lighter or darker depending on `i`. There's no lighting in the
/// renderer, so neighbouring boxes of one color would merge into a single flat shape.
Color shade(Color c, int i) {
    constexpr float kFactors[4] = {1.0f, 0.86f, 1.1f, 0.94f};
    const float f = kFactors[i % 4];
    const auto scale = [f](unsigned char v) {
        return static_cast<unsigned char>(std::min(255.0f, static_cast<float>(v) * f));
    };
    return Color{scale(c.r), scale(c.g), scale(c.b), c.a};
}

// Scene colors, chosen so the different structures stand apart.
constexpr Color kTowerBlue{70, 115, 190, 255};
constexpr Color kPyramidSand{214, 170, 92, 255};
constexpr Color kDominoRed{200, 55, 60, 255};
constexpr Color kDominoCream{240, 232, 214, 255};
constexpr Color kBrickRed{170, 74, 52, 255};

void add_box(phys::World& world, const Vec3& half, Real mass, const Vec3& position,
             std::size_t material, Color color,
             const phys::Quat& orientation = phys::Quat::identity()) {
    phys::Body b = phys::make_body(phys::Box{half}, mass, position);
    b.orientation = orientation;
    b.restitution = static_cast<Real>(kMaterials[material].restitution);
    b.friction = static_cast<Real>(kMaterials[material].friction);
    b.user_data = pack_color(color);
    world.add_body(b);
}

}  // namespace

std::span<const ObjectPreset> object_presets() { return kPresets; }

phys::Body make_object(const SpawnSettings& s, const phys::Vec3& position) {
    const auto mass = static_cast<Real>(s.mass);
    phys::Body b = s.shape == ShapeKind::Sphere
                       ? phys::make_body(phys::Sphere{static_cast<Real>(s.radius)}, mass, position)
                       : phys::make_body(phys::Box{{static_cast<Real>(s.size.x) / 2,
                                                    static_cast<Real>(s.size.y) / 2,
                                                    static_cast<Real>(s.size.z) / 2}},
                                         mass, position);
    const Material& m = kMaterials[s.material];
    b.restitution = static_cast<Real>(m.restitution);
    b.friction = static_cast<Real>(m.friction);
    b.velocity = {static_cast<Real>(s.velocity.x), static_cast<Real>(s.velocity.y),
                  static_cast<Real>(s.velocity.z)};
    b.angular_velocity = {static_cast<Real>(s.spin.x), static_cast<Real>(s.spin.y),
                          static_cast<Real>(s.spin.z)};
    b.user_data = pack_color(s.color);
    return b;
}

phys::Real extent_along(const SpawnSettings& s, const phys::Vec3& n) {
    if (s.shape == ShapeKind::Sphere) return static_cast<Real>(s.radius);
    return (std::abs(n.x) * static_cast<Real>(s.size.x) +
            std::abs(n.y) * static_cast<Real>(s.size.y) +
            std::abs(n.z) * static_cast<Real>(s.size.z)) /
           2;
}

void add_floor(phys::World& world) {
    phys::Body floor = phys::make_body(phys::Box{{60, Real(0.5), 60}}, 0, {0, Real(-0.5), 0});
    floor.friction = Real(0.6);
    floor.restitution = Real(0.2);
    floor.user_data = pack_color(Color{215, 215, 215, 255});
    world.add_body(floor);
}

void reset_scene(phys::World& world) {
    world.clear();
    add_floor(world);
    build_tower(world, {-5, 0, -3}, 6);
    build_pyramid(world, {3, 0, -4}, 4);
    build_dominoes(world, {-6, 0, 4}, 14);
}

void clear_objects(phys::World& world) {
    // The World has no "remove one body" yet (it would invalidate BodyIds), so rebuild it
    // with only the static bodies.
    std::vector<phys::Body> keep;
    for (const phys::Body& b : world.bodies()) {
        if (b.inverse_mass <= 0) keep.push_back(b);
    }
    world.clear();
    for (const phys::Body& b : keep) world.add_body(b);
}

void build_tower(phys::World& world, phys::Vec3 base, int height) {
    for (int i = 0; i < height; ++i) {
        // Tiny gaps so the boxes settle onto each other instead of starting overlapped.
        const Real y = base.y + Real(0.5) + static_cast<Real>(i) * Real(1.01);
        add_box(world, {Real(0.5), Real(0.5), Real(0.5)}, 2, {base.x, y, base.z}, kWood,
                shade(kTowerBlue, i));
    }
}

void build_pyramid(phys::World& world, phys::Vec3 base, int rows) {
    for (int row = 0; row < rows; ++row) {
        const int count = rows - row;
        const Real y = base.y + Real(0.5) + static_cast<Real>(row) * Real(1.01);
        // Each row is shifted half a box inward so boxes sit across two below.
        const Real start = base.x - static_cast<Real>(count - 1) * Real(0.525);
        for (int i = 0; i < count; ++i) {
            add_box(world, {Real(0.5), Real(0.5), Real(0.5)}, 2,
                    {start + static_cast<Real>(i) * Real(1.05), y, base.z}, kWood,
                    shade(kPyramidSand, row + i));
        }
    }
}

void build_dominoes(phys::World& world, phys::Vec3 start, int count) {
    for (int i = 0; i < count; ++i) {
        const Vec3 position{start.x + static_cast<Real>(i) * Real(0.7), start.y + Real(0.5),
                            start.z};
        // Tip the first one forward so the chain starts by itself.
        const phys::Quat tilt =
            i == 0 ? phys::from_axis_angle(Vec3{0, 0, 1}, Real(-0.35)) : phys::Quat::identity();
        add_box(world, {Real(0.1), Real(0.5), Real(0.25)}, 1, position, kWood,
                i % 2 == 0 ? kDominoRed : kDominoCream, tilt);
    }
}

void build_wall(phys::World& world, phys::Vec3 center, int columns, int rows) {
    for (int row = 0; row < rows; ++row) {
        // Alternate rows are offset by half a brick, like a real wall.
        const Real offset = (row % 2 == 0) ? Real(0) : Real(0.5);
        const Real y = center.y + Real(0.25) + static_cast<Real>(row) * Real(0.505);
        for (int c = 0; c < columns; ++c) {
            const Real x =
                center.x +
                (static_cast<Real>(c) - static_cast<Real>(columns) / 2 + offset) * Real(1.01);
            add_box(world, {Real(0.5), Real(0.25), Real(0.25)}, 3, {x, y, center.z}, kWood,
                    shade(kBrickRed, row * 3 + c));
        }
    }
}

void build_grid(phys::World& world, int count) {
    const auto side = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count))));
    constexpr Real kSpacing = Real(1.5);
    const Real origin = -static_cast<Real>(side - 1) * kSpacing / 2;
    constexpr std::array<Color, 4> kPalette{kTowerBlue, kPyramidSand, kDominoRed, kBrickRed};
    for (int i = 0; i < count; ++i) {
        const Real x = origin + static_cast<Real>(i % side) * kSpacing;
        const Real z = origin + static_cast<Real>(i / side) * kSpacing;
        const Color color = shade(kPalette[static_cast<std::size_t>(i) % kPalette.size()], i / 4);
        if (i % 3 == 0) {
            phys::Body ball = phys::make_body(phys::Sphere{Real(0.4)}, 1, {x, Real(0.4), z});
            ball.user_data = pack_color(color);
            world.add_body(ball);
        } else {
            add_box(world, {Real(0.5), Real(0.5), Real(0.5)}, 1, {x, Real(0.5), z}, kWood, color);
        }
    }
}

std::uint64_t pack_color(Color c) {
    // Bit 32 marks "a color is stored", so a black color is not mistaken for "no data".
    return (std::uint64_t{1} << 32) | (std::uint64_t{c.r} << 24) | (std::uint64_t{c.g} << 16) |
           (std::uint64_t{c.b} << 8) | std::uint64_t{c.a};
}

Color unpack_color(std::uint64_t data) {
    if ((data >> 32) == 0) return DARKBLUE;  // nothing stored
    return Color{static_cast<unsigned char>(data >> 24), static_cast<unsigned char>(data >> 16),
                 static_cast<unsigned char>(data >> 8), static_cast<unsigned char>(data)};
}

Color display_color(const phys::Body& body) {
    const Color c = unpack_color(body.user_data);
    if (body.awake || body.inverse_mass <= 0) return c;
    // Asleep: darker and slightly bluish, so resting piles visibly "switch off".
    return Color{static_cast<unsigned char>(c.r * 55 / 100),
                 static_cast<unsigned char>(c.g * 55 / 100),
                 static_cast<unsigned char>(std::min(255, c.b * 65 / 100 + 20)), c.a};
}

}  // namespace sandbox
