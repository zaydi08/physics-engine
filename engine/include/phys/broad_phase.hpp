#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "phys/aabb.hpp"
#include "phys/body.hpp"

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
//  Cost: sort + (number of x-overlaps) instead of n^2/2 pair tests.
//
//  Two C++ / performance tricks used here:
//    * TEMPORAL COHERENCE. Bodies barely move in 1/120 s, so last step's sorted order is
//      almost right. Insertion sort on nearly-sorted data is ~O(n) (each element only moves
//      a few places), faster than std::sort's O(n log n). So we keep the order between steps.
//    * Pick the axis with the most SPREAD (variance of AABB centers). Bodies spread along
//      that axis overlap least on it, which keeps the candidate lists short.
// ============================================================================
class SweepAndPrune {
public:
    /// Fills `pairs` with every pair of overlapping boxes, at least one of them dynamic,
    /// sorted by (a, b). Sorting the pairs makes the contact order, and therefore the
    /// solver's results, exactly the same as the old all-pairs loop: deterministic and
    /// independent of how bodies happened to be sorted along the axis.
    void find_pairs(std::span<const AABB> boxes, std::span<const Body> bodies,
                    std::vector<BodyPair>& pairs);

private:
    std::vector<BodyId> order_;  // body indices, sorted by min along axis_
    std::size_t axis_{0};
};

}  // namespace phys
