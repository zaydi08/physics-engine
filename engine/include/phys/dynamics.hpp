#pragma once

#include "phys/body.hpp"
#include "phys/config.hpp"

namespace phys {

/// Updates ONLY the spin: angular_velocity += angular acceleration * dt, where the
/// acceleration comes from the body's torque and the gyroscopic term.
void integrate_angular_velocity(Body& body, Real dt);

/// Updates ONLY the orientation, turning the body by its current angular velocity for dt.
void integrate_orientation(Body& body, Real dt);

/// Both of the above, in order (spin first, then turn). Used when nothing needs to happen in
/// between; World::step calls the two halves separately so the contact solver can adjust
/// the spin in the middle.
void integrate_angular(Body& body, Real dt);

}  // namespace phys
