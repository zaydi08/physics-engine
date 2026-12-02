#pragma once

#include "phys/body.hpp"
#include "phys/config.hpp"

namespace phys {

/// Advances ONLY the angular part of a body (spin and orientation) by `dt` seconds.
/// World::step calls this once per body per step, right after the linear update.
/// Implemented in src/dynamics.cpp. This is YOUR function #4: see the TODO there.
void integrate_angular(Body& body, Real dt);

}  // namespace phys
