#pragma once

#include <span>

#include "phys/body.hpp"
#include "phys/config.hpp"
#include "phys/contact.hpp"

namespace phys {

/// Knobs for the contact solver. The defaults are typical values used by real engines.
struct SolverSettings {
    /// How many passes over all contacts per step. Each pass fixes one contact at a time,
    /// which slightly disturbs its neighbours; more passes = more accurate stacks, more cost.
    int iterations{10};

    /// Baumgarte factor: the fraction of any overlap removed per step (0.1-0.3 is typical).
    /// Higher fixes sinking faster but adds energy (bouncy, jittery stacks).
    Real baumgarte{Real(0.2)};

    /// Overlap we tolerate without correcting (metres). A little slop stops resting bodies
    /// from being pushed in and out every step, which is the main source of jitter.
    Real slop{Real(0.005)};

    /// Approach speed (m/s) below which bodies don't bounce. Without it, a box resting on
    /// the floor would bounce on every tiny gravity-induced approach and never settle.
    Real restitution_threshold{Real(1)};
};

/// Changes the velocities of `bodies` so that the contacts in `manifolds` are respected:
/// no sinking into each other, bouncing according to restitution, and friction resisting
/// sliding. Positions are NOT changed here; World::step integrates them afterwards.
///
/// `manifolds[i].a` and `.b` are indices into `bodies`.
void solve_contacts(std::span<Body> bodies, std::span<const Manifold> manifolds, Real dt,
                    const SolverSettings& settings);

}  // namespace phys
