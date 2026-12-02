#include "phys/dynamics.hpp"

namespace phys {

// ============================================================================
//  Rotational motion (written by the project author in Milestone 2, split in two in
//  Milestone 4 so the contact solver can change the spin between the two halves).
//
//  THE PHYSICS (Newton's second law for rotation):
//      angular acceleration  alpha = I^-1 * (torque - omega x (I * omega))
//
//  The omega x (I * omega) part is the GYROSCOPIC term. It is why a thrown book wobbles and
//  why a tennis racket spun about its middle axis flips (the Dzhanibekov effect). With no
//  torque at all, it is the only thing that changes omega.
// ============================================================================

void integrate_angular_velocity(Body& body, Real dt) {
    const Mat3 inertia_world = rotate_inertia(body.inertia, body.orientation);
    const Mat3 inverse_inertia_world = rotate_inertia(body.inverse_inertia, body.orientation);
    const Vec3 L = inertia_world * body.angular_velocity;  // angular momentum
    const Vec3 gyro = cross(body.angular_velocity, L);
    const Vec3 alpha = inverse_inertia_world * (body.torque - gyro);
    body.angular_velocity += alpha * dt;
}

void integrate_orientation(Body& body, Real dt) {
    body.orientation = integrate(body.orientation, body.angular_velocity, dt);
}

void integrate_angular(Body& body, Real dt) {
    // Same order as the linear motion: velocity first, then position using the NEW velocity
    // (semi-implicit Euler, which is more stable than the other order).
    integrate_angular_velocity(body, dt);
    integrate_orientation(body, dt);
}

}  // namespace phys
