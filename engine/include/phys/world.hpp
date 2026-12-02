#pragma once

#include <span>
#include <vector>

#include "phys/body.hpp"
#include "phys/config.hpp"
#include "phys/contact.hpp"
#include "phys/math/vec3.hpp"
#include "phys/solver.hpp"

namespace phys {

class World {
public:
    struct Settings {
        Vec3 gravity{Real(0), Real(-9.81), Real(0)};
        SolverSettings solver{};
    };

    World() = default;
    explicit World(const Settings& settings) : settings_{settings} {}

    BodyId add_body(const Body& body);
    void clear() noexcept {
        bodies_.clear();
        contacts_.clear();
    }

    /// Advances the simulation by `dt` seconds. Call with a fixed timestep.
    ///
    /// One step, in order:
    ///   1. forces and gravity change velocities (and spin)
    ///   2. detect_contacts() finds every touching pair
    ///   3. the solver adjusts velocities so contacts push apart, bounce and grip
    ///   4. velocities move the bodies (and turn them)
    /// Solving BEFORE moving is what keeps bodies from sinking into each other.
    void step(Real dt);

    /// Finds every touching pair of bodies and stores their contacts (see contacts()).
    /// Checks all pairs, O(n^2), with the cheap AABB test first. That's fine for hundreds of
    /// bodies; Milestone 5 replaces it with a broad phase. step() calls this itself.
    void detect_contacts();

    /// The contacts found during the most recent step().
    [[nodiscard]] std::span<const Manifold> contacts() const noexcept { return contacts_; }

    [[nodiscard]] std::span<const Body> bodies() const noexcept { return bodies_; }
    [[nodiscard]] Body& body(BodyId id) { return bodies_.at(id); }
    [[nodiscard]] const Settings& settings() const noexcept { return settings_; }
    /// Mutable access, e.g. to toggle gravity from the sandbox.
    [[nodiscard]] Settings& settings() noexcept { return settings_; }

private:
    Settings settings_{};
    std::vector<Body> bodies_;
    std::vector<Manifold> contacts_;
};

}  // namespace phys
