#pragma once

#include <numbers>
#include <variant>

#include "phys/config.hpp"
#include "phys/math/vec3.hpp"

namespace phys {

/// A ball. Centered on the body's position.
struct Sphere {
    Real radius{Real(0.5)};
};

/// A rectangular box, centered on the body's position. `half_extents` are the distances from
/// the center to each face, so the full size is 2 * half_extents. (Half sizes are what
/// collision code wants, which is why we store them instead of full widths.)
struct Box {
    Vec3 half_extents{Real(0.5), Real(0.5), Real(0.5)};
};

/// A body's shape: EXACTLY ONE of the listed types, stored right inside the object.
///
/// WHY std::variant and not a base class with virtual functions:
///   * No heap allocation and no pointer to chase: a Body (and its Shape) sits in one
///     contiguous block of memory, which is much friendlier to the CPU cache. That matters
///     when you have 100,000 bodies.
///   * The compiler FORCES you to handle every shape: adding a Capsule later makes every
///     std::visit that forgot it fail to compile, instead of failing at runtime.
/// Cost: every shape takes as much space as the largest one (here: the Box), and adding a
/// shape means touching each visit. That's the tradeoff we chose.
using Shape = std::variant<Sphere, Box>;

/// Helper that glues several lambdas into ONE callable object, so std::visit can pick the
/// right lambda for whichever shape is inside the variant. You'll see this "overloaded"
/// idiom in lots of modern C++ code. How it works:
///   * `struct Overloaded : Ts...`        inherit from every lambda's type at once
///   * `using Ts::operator()...;`         expose all their call operators as overloads
/// (C++20 deduces the template arguments from the lambdas automatically.)
template <class... Ts>
struct Overloaded : Ts... {
    using Ts::operator()...;
};

/// WORKED EXAMPLE of std::visit: volume of a shape.
///
/// std::visit(callable, variant) looks at which type the variant currently holds and calls
/// the matching overload of `callable` with it. If a shape type is missing from the lambdas,
/// this does not compile: a built-in "did you forget a case?" check.
[[nodiscard]] inline Real volume(const Shape& shape) {
    return std::visit(Overloaded{
                          [](const Sphere& s) {
                              // (4/3) * pi * r^3
                              return Real(4) / Real(3) * std::numbers::pi_v<Real> * s.radius *
                                     s.radius * s.radius;
                          },
                          [](const Box& b) {
                              // width * height * depth, where each full size is twice the half size
                              return Real(8) * b.half_extents.x * b.half_extents.y *
                                     b.half_extents.z;
                          },
                      },
                      shape);
}

}  // namespace phys
