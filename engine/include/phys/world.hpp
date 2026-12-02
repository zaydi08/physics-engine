#pragma once

#include <span>
#include <vector>

#include "phys/body.hpp"
#include "phys/config.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

class World {
public:
    struct Settings {
        Vec3 gravity{Real(0), Real(-9.81), Real(0)};
        Real ground_height{Real(0)};
    };

    World() = default;
    explicit World(const Settings& settings) : settings_{settings} {}

    BodyId add_body(const Body& body);
    void clear() noexcept { bodies_.clear(); }

    /// Advances the simulation by `dt` seconds. Call with a fixed timestep.
    void step(Real dt);

    [[nodiscard]] std::span<const Body> bodies() const noexcept { return bodies_; }
    [[nodiscard]] Body& body(BodyId id) { return bodies_.at(id); }
    [[nodiscard]] const Settings& settings() const noexcept { return settings_; }
    /// Mutable access, e.g. to toggle gravity from the sandbox.
    [[nodiscard]] Settings& settings() noexcept { return settings_; }

private:
    Settings settings_{};
    std::vector<Body> bodies_;
};

}  // namespace phys
