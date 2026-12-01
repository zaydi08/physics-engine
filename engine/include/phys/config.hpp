#pragma once

namespace phys {

/// The scalar type the engine simulates with. Chosen at configure time:
///   cmake --preset debug                              -> float  (default, faster)
///   cmake --preset debug -DPHYS_DOUBLE_PRECISION=ON   -> double (more precise)
/// The math templates (Vec3T, QuatT, ...) work with either; the engine uses Real.
#ifdef PHYS_DOUBLE_PRECISION
using Real = double;
#else
using Real = float;
#endif

}  // namespace phys
