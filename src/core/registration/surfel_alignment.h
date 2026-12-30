#pragma once

#include "common/eigen_types.h"

#include <vector>

namespace lightning::registration {

using Points = std::vector<Vec3f>;

// All poses transform source points to the target frame. The initial rotation is
// only a proposal. Gravity defines the search axes, not a 2D pose constraint.
struct Search {
    SE3 initial;
    Vec3d origin = Vec3d::Zero();
    Vec3d up = Vec3d::UnitZ();
    double radius = 0;    // extra horizontal search around origin, in meters
    double yaw = 0;       // angular half-width about the initial rotation, radians
    double altitude = 0;  // additional vertical search around origin in meters
    int hypotheses = 5;
    bool inspect_ambiguity = true;
};

struct Alignment {
    SE3 pose;
    double coverage = 0;
    double median = 0;
    double support = 0;
    double alternative = 0;
    double information = 0;
    int used = 0;
    int tested = 0;
    bool valid = false;
    int broad_used = 0, broad_tested = 0;
    double broad_support = 0.;
};

// Correspondence fitting never sees the held-out fifth of the source. Degenerate
// surface layouts and competing basins are reported instead of forcing a match.
// An optional disjoint region can veto the selected pose. It cannot
// generate, refine or rank candidates.
Alignment Align(const Points &target, const Points &source, const Search &search, const Points &reserve = {});

Alignment AlignMoving(const Points &target, const Points &source, const Search &request, const Points &reserve,
                      const SE3 &expected, double missing, double elapsed);

// Compare two *fixed* poses on scans reserved from both correspondence
// fitting and proposal selection. A point is informative only to the extent
// that the change moves it along an observed normal.
struct Verification {
    double previous = 0;
    double proposed = 0;
    double sensitivity = 0;
    int matched = 0;

    bool Improves() const {
        return matched >= 40 && sensitivity >= 16. && proposed > previous * 1.05 &&
               proposed - previous > .025 * sensitivity;
    }
};

Verification Compare(const Points &target, const Points &source, const SE3 &prior, const SE3 &proposal);

}  // namespace lightning::registration
