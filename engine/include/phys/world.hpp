#pragma once

#include <span>
#include <vector>

#include "phys/body.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

class World {
public:
    struct Settings {
        Vec3 gravity{0.0f, -9.81f, 0.0f};
        float ground_height{0.0f};
    };

    World() = default;
    explicit World(const Settings& settings) : settings_{settings} {}

    BodyId add_body(const Body& body);
    void clear() noexcept { bodies_.clear(); }

    /// Advances the simulation by `dt` seconds. Call with a fixed timestep.
    void step(float dt);

    [[nodiscard]] std::span<const Body> bodies() const noexcept { return bodies_; }
    [[nodiscard]] Body& body(BodyId id) { return bodies_.at(id); }
    [[nodiscard]] const Settings& settings() const noexcept { return settings_; }

private:
    Settings settings_{};
    std::vector<Body> bodies_;
};

}  // namespace phys
