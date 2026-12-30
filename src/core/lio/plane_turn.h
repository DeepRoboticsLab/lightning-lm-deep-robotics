#pragma once

#include "common/point_def.h"
#include <optional>

namespace lightning::lio {

// A relative rotation of an unobserved sweep, in the provisional terminal
// IMU frame. A single plane constrains only changes in its normal. There
// is no assumed world direction, height, or rotation about that normal.
struct PlaneTurn {
    static constexpr double max_range = 2.5;
    Vec3d turn, bend;
    SE3 prior;

    // The normal supplies a change of tilt, not a full rotation. For a
    // change of speed in the same direction, keep the map-based search.
    // Use the new shape only when both sides of a reversal exceed the
    // registration uncertainty along the observed correction direction.
    bool Reverses(const Vec3d &coast) const {
        constexpr double sigma = .02;  // Same angular scale as ImuProcess::AnchorWeight.
        const double magnitude = turn.norm();
        if (magnitude <= 2. * sigma) return false;
        const double before = coast.dot(turn) / magnitude;
        return before < -sigma && before + magnitude > sigma;
    }

    SO3 At(double a) const { return SO3::exp(a * (turn + (a - 1.) * bend)); }
    SE3 Correct(const SE3 &knot, double a) const {
        if (a <= 0.) return knot;
        return prior * SE3(At(a), Vec3d::Zero()) * prior.inverse() * knot;
    }

    static std::optional<PlaneTurn> Estimate(const PointCloudType &cloud, const PointCloudType &sample,
                                             const SE3 &sensor, const SE3 &prior, double end_ms, double span_ms);
};

}  // namespace lightning::lio
