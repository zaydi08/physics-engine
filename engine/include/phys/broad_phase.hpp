#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "phys/aabb.hpp"
#include "phys/body.hpp"
#include "phys/config.hpp"

namespace phys {

/// Two bodies whose bounding boxes overlap, so the narrow phase (collide) should test them.
/// Always stored with a < b.
struct BodyPair {
    BodyId a{};
    BodyId b{};

    friend constexpr auto operator<=>(const BodyPair&, const BodyPair&) = default;
};

// ============================================================================
//  SORT AND SWEEP (a.k.a. sweep and prune)
//
//  Project every AABB onto one axis, say x, giving an interval [min.x, max.x]. Sort the
//  boxes by min.x. Now walk the sorted list: for box i, only the boxes that come AFTER it
//  and start before i ends (min.x <= i.max.x) can overlap it on x. As soon as one starts
//  past i's end, every later one does too (they are sorted), so we stop. Only those
//  candidates get the full 3-axis overlap test.
//
//  ACTIVE vs INACTIVE. Two bodies that both can't move (static, or asleep) never need a
//  collision test, so they never need to be paired. The bodies are split into two sorted
//  lists:
//    * ACTIVE   (dynamic and awake): re-sorted and swept every step, as above.
//    * INACTIVE (static or asleep): never paired with each other. Their boxes don't move,
//               so their list stays sorted and is rebuilt only when a body joins or leaves
//               it (falls asleep, wakes up, is added, or is teleported).
//  Active-vs-inactive pairs come from binary searches into the other list. A scene where
//  everything sleeps therefore costs almost nothing here, however many bodies it has.
//
//  Two more tricks:
//    * TEMPORAL COHERENCE. Bodies barely move in 1/120 s, so last step's sorted order is
//      almost right. Insertion sort on nearly-sorted data is ~O(n) (each element only moves
//      a few places), faster than std::sort's O(n log n). So we keep the order between steps.
//    * Pick the axis with the most SPREAD (variance of AABB centers). Bodies spread along
//      that axis overlap least on it, which keeps the candidate lists short.
// ============================================================================
class SweepAndPrune {
public:
    /// Fills `pairs` with every pair of overlapping boxes where at least one body is active
    /// (`active[i] != 0`), sorted by (a, b). Sorting the pairs makes the contact order, and so
    /// the solver's results, deterministic and independent of the sort along the axis.
    ///
    /// `inactive_moved`: set it when an inactive body's box changed since the last call
    /// (e.g. a static body was teleported); changes in WHICH bodies are active are detected
    /// automatically.
    void find_pairs(std::span<const AABB> boxes, std::span<const std::uint8_t> active,
                    bool inactive_moved, std::vector<BodyPair>& pairs);

private:
    void rebuild(std::span<const AABB> boxes, std::span<const std::uint8_t> active);

    std::vector<BodyId> active_order_;    // active bodies, sorted by min along axis_
    std::vector<BodyId> inactive_order_;  // inactive bodies, sorted by min along axis_
    // The sort keys copied into their own contiguous arrays, so binary searches read
    // consecutive memory instead of jumping around the AABB array.
    std::vector<Real> active_min_;
    std::vector<Real> inactive_min_;
    std::vector<std::uint8_t> was_active_;  // membership at the last call
    std::size_t axis_{0};
};

}  // namespace phys
