#pragma once

#include <array>
#include <cstddef>
#include <span>

#include "phys/body.hpp"
#include "phys/config.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

/// One point where two bodies touch.
struct Contact {
    Vec3 point{};   ///< Where, in world space.
    Real depth{0};  ///< How far the bodies overlap here (positive = overlapping).
};

/// Everything the solver (Milestone 4) needs to know about two touching bodies.
///
/// NORMAL CONVENTION (used everywhere in the engine): `normal` is a unit vector pointing
/// from body A toward body B. To separate the bodies you move B along +normal and A along
/// -normal.
///
/// Two touching boxes usually touch at SEVERAL points at once (a face resting on a face
/// touches at four corners). Stable stacking needs all of them, which is why a manifold
/// holds a small list, not a single point.
struct Manifold {
    BodyId a{};  ///< Filled in by World::detect_contacts.
    BodyId b{};
    Vec3 normal{};

    static constexpr std::size_t kMaxContacts = 8;
    std::array<Contact, kMaxContacts> contacts{};
    std::size_t count{0};

    void add(const Vec3& point, Real depth) noexcept {
        if (count < kMaxContacts) {
            contacts[count++] = Contact{point, depth};
        }
    }

    /// The contacts actually in use (the first `count` entries).
    [[nodiscard]] std::span<const Contact> points() const noexcept {
        return std::span<const Contact>{contacts.data(), count};
    }
};

}  // namespace phys
