#include "phys/broad_phase.hpp"

#include <algorithm>
#include <numeric>

namespace phys {

namespace {

/// Component by index (0 = x, 1 = y, 2 = z).
Real component(const Vec3& v, std::size_t i) noexcept {
    return i == 0 ? v.x : (i == 1 ? v.y : v.z);
}

/// The axis along which the AABB centers are most spread out (largest variance).
std::size_t widest_axis(std::span<const AABB> boxes) noexcept {
    Vec3 sum{};
    Vec3 sum2{};
    for (const AABB& box : boxes) {
        const Vec3 c = (box.min + box.max) * Real(0.5);
        sum += c;
        sum2 += Vec3{c.x * c.x, c.y * c.y, c.z * c.z};
    }
    const auto n = static_cast<Real>(boxes.size());
    // variance = E[c^2] - E[c]^2 (multiplied through by n to skip two divisions)
    const Vec3 var = sum2 - Vec3{sum.x * sum.x, sum.y * sum.y, sum.z * sum.z} * (Real(1) / n);
    if (var.y > var.x && var.y >= var.z) return 1;
    if (var.z > var.x) return 2;
    return 0;
}

}  // namespace

void SweepAndPrune::find_pairs(std::span<const AABB> boxes, std::span<const Body> bodies,
                               std::vector<BodyPair>& pairs) {
    pairs.clear();
    const std::size_t n = boxes.size();
    if (n < 2) {
        order_.clear();
        return;
    }

    const std::size_t axis = widest_axis(boxes);
    const auto key = [&](BodyId id) { return component(boxes[id].min, axis); };

    if (order_.size() != n || axis != axis_) {
        // Bodies were added/removed or the axis changed: last step's order is useless,
        // so start over with 0, 1, 2, ... and a full std::sort.
        order_.resize(n);
        std::iota(order_.begin(), order_.end(), BodyId{0});
        std::ranges::sort(order_, {}, key);  // C++20 ranges: sort BY a projection
        axis_ = axis;
    } else {
        // Nearly sorted already: insertion sort. Each body only slides back a few slots.
        for (std::size_t i = 1; i < n; ++i) {
            const BodyId id = order_[i];
            const Real k = key(id);
            std::size_t j = i;
            while (j > 0 && key(order_[j - 1]) > k) {
                order_[j] = order_[j - 1];
                --j;
            }
            order_[j] = id;
        }
    }

    // Sweep.
    for (std::size_t i = 0; i < n; ++i) {
        const BodyId ia = order_[i];
        const AABB& a = boxes[ia];
        const Real end = component(a.max, axis);
        const bool a_static = bodies[ia].inverse_mass <= Real(0);
        for (std::size_t j = i + 1; j < n; ++j) {
            const BodyId ib = order_[j];
            if (component(boxes[ib].min, axis) > end) {
                break;  // sorted: every later box starts even further along
            }
            if (a_static && bodies[ib].inverse_mass <= Real(0)) {
                continue;  // two static bodies never need to be resolved
            }
            if (overlaps(a, boxes[ib])) {
                pairs.push_back(ia < ib ? BodyPair{ia, ib} : BodyPair{ib, ia});
            }
        }
    }

    std::ranges::sort(pairs);  // uses BodyPair's defaulted <=>: by a, then b
}

}  // namespace phys
