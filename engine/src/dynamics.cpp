#include "phys/dynamics.hpp"

namespace phys {

// ============================================================================
//  YOUR TURN #4: make bodies spin. Tests: tests/test_dynamics.cpp.
//
//  THE PHYSICS (this is Newton's second law, but for rotation):
//      linear:   acceleration         a = F / m
//      angular:  angular acceleration alpha = I^-1 * (torque - omega x (I * omega))
//
//  The extra term, omega x (I * omega), is the GYROSCOPIC term. It is why a thrown book
//  wobbles, why a spinning top resists tipping, and why a tennis racket flips when spun
//  around its middle axis (try it! this is the "Dzhanibekov effect"). Without it, spin
//  would always stay perfectly steady. With no torque at all, it is the ONLY thing that
//  changes omega.
//
//  STEPS (all in WORLD space, which is how orientation and angular_velocity are stored):
//   1. Get the world-space inertia and its inverse for the current orientation:
//          const Mat3 inertia_world = rotate_inertia(body.inertia, body.orientation);
//          const Mat3 inverse_inertia_world =
//              rotate_inertia(body.inverse_inertia, body.orientation);
//   2. Angular momentum:        const Vec3 L = inertia_world * body.angular_velocity;
//   3. Gyroscopic torque:       const Vec3 gyro = cross(body.angular_velocity, L);
//   4. Angular acceleration:    const Vec3 alpha = inverse_inertia_world * (body.torque - gyro);
//   5. Update the spin:         body.angular_velocity += alpha * dt;
//   6. Update the orientation using your quaternion function, with the NEW spin:
//          body.orientation = integrate(body.orientation, body.angular_velocity, dt);
//
//  Same order as the linear code in World::step: velocity first, then position/orientation
//  using the new velocity ("semi-implicit Euler", it's more stable than the other order).
//
//  Do NOT clear body.torque here: World::step does that after every body has been updated.
//  Static bodies never reach this function (World::step skips them).
// ============================================================================
void integrate_angular(Body& body, Real dt) {
    const Mat3 inertia_world = rotate_inertia(body.inertia, body.orientation);
    const Mat3 inverse_inertia_world = rotate_inertia(body.inverse_inertia, body.orientation);
    const Vec3 L = inertia_world * body.angular_velocity;
    const Vec3 gyro = cross(body.angular_velocity, L);
    const Vec3 alpha = inverse_inertia_world * (body.torque - gyro);
    body.angular_velocity += alpha * dt;
    body.orientation = integrate(body.orientation, body.angular_velocity, dt);
}

}  // namespace phys
