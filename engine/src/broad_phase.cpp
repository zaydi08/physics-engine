#include "phys/broad_phase.hpp"

#include <algorithm>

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

/// Insertion sort of `order` by `key`: ~O(n) when the order is already nearly right.
template <class Key>
void insertion_sort(std::vector<BodyId>& order, Key key) {
    for (std::size_t i = 1; i < order.size(); ++i) {
        const BodyId id = order[i];
        const Real k = key(id);
        std::size_t j = i;
        while (j > 0 && key(order[j - 1]) > k) {
            order[j] = order[j - 1];
            --j;
        }
        order[j] = id;
    }
}

}  // namespace

void SweepAndPrune::rebuild(std::span<const AABB> boxes, std::span<const std::uint8_t> active) {
    const auto key = [&](BodyId id) { return component(boxes[id].min, axis_); };
    active_order_.clear();
    inactive_order_.clear();
    for (BodyId i = 0; i < boxes.size(); ++i) {
        (active[i] != 0 ? active_order_ : inactive_order_).push_back(i);
    }
    std::ranges::sort(active_order_, {}, key);  // C++20 ranges: sort BY a projection
    std::ranges::sort(inactive_order_, {}, key);
    inactive_min_.resize(inactive_order_.size());
    for (std::size_t k = 0; k < inactive_order_.size(); ++k) {
        inactive_min_[k] = key(inactive_order_[k]);
    }
    was_active_.assign(active.begin(), active.end());
}

void SweepAndPrune::find_pairs(std::span<const AABB> boxes, std::span<const std::uint8_t> active,
                               bool inactive_moved, std::vector<BodyPair>& pairs) {
    pairs.clear();
    const std::size_t n = boxes.size();
    if (n < 2) {
        active_order_.clear();
        inactive_order_.clear();
        inactive_min_.clear();
        was_active_.assign(active.begin(), active.end());
        return;
    }

    // Membership changes (sleep/wake/new bodies) or a new axis: rebuild both lists. That's
    // O(n log n), but only on the steps where something changed; otherwise only the active
    // list is touched.
    const std::size_t axis = widest_axis(boxes);
    const bool membership_changed =
        !std::ranges::equal(std::span<const std::uint8_t>{was_active_}, active);
    if (membership_changed || inactive_moved || axis != axis_) {
        axis_ = axis;
        rebuild(boxes, active);
    } else {
        insertion_sort(active_order_, [&](BodyId id) { return component(boxes[id].min, axis_); });
    }
    if (active_order_.empty()) {
        return;  // everything static or asleep: nothing can collide
    }

    const auto lo = [&](BodyId id) { return component(boxes[id].min, axis_); };
    const auto hi = [&](BodyId id) { return component(boxes[id].max, axis_); };
    const auto add = [&](BodyId a, BodyId b) {
        pairs.push_back(a < b ? BodyPair{a, b} : BodyPair{b, a});
    };

    active_min_.resize(active_order_.size());
    for (std::size_t k = 0; k < active_order_.size(); ++k) {
        active_min_[k] = lo(active_order_[k]);
    }

    // 1. Active vs active: the classic sweep over the active list.
    for (std::size_t i = 0; i < active_order_.size(); ++i) {
        const BodyId ia = active_order_[i];
        const Real end = hi(ia);
        for (std::size_t j = i + 1; j < active_order_.size() && active_min_[j] <= end; ++j) {
            if (overlaps(boxes[ia], boxes[active_order_[j]])) add(ia, active_order_[j]);
        }
    }

    // 2. Active vs inactive. Each overlapping pair is found exactly once, from whichever box
    //    starts first along the axis (ties go to the active box):
    //    a) for each ACTIVE box, inactive boxes that start at or after it and before its end;
    //    b) for each INACTIVE box, active boxes that start strictly after it, before its end.
    for (const BodyId ia : active_order_) {
        const auto first = std::ranges::lower_bound(inactive_min_, lo(ia));
        const Real end = hi(ia);
        for (auto k = static_cast<std::size_t>(first - inactive_min_.begin());
             k < inactive_order_.size() && inactive_min_[k] <= end; ++k) {
            if (overlaps(boxes[ia], boxes[inactive_order_[k]])) add(ia, inactive_order_[k]);
        }
    }
    // An inactive box can only reach an active one if it starts before the last active end.
    Real active_end = lo(active_order_.front());
    for (const BodyId ia : active_order_) active_end = std::max(active_end, hi(ia));
    for (std::size_t k = 0; k < inactive_order_.size() && inactive_min_[k] <= active_end; ++k) {
        const BodyId ib = inactive_order_[k];
        const auto first = std::ranges::upper_bound(active_min_, inactive_min_[k]);
        const Real end = hi(ib);
        for (auto j = static_cast<std::size_t>(first - active_min_.begin());
             j < active_order_.size() && active_min_[j] <= end; ++j) {
            if (overlaps(boxes[ib], boxes[active_order_[j]])) add(ib, active_order_[j]);
        }
    }

    std::ranges::sort(pairs);  // uses BodyPair's defaulted <=>: by a, then b
}

}  // namespace phys
