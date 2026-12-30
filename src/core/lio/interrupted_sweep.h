#pragma once

#include <optional>
#include "core/lio/gap_motion.hpp"
#include "core/lio/laser_mapping.h"
#include "core/lio/plane_turn.h"

namespace lightning::lio {

// A short, partially observed trajectory between accepted states. Only the
// working point sample can change before the caller accepts the filter step.
class InterruptedSweep {
   public:
    InterruptedSweep(LaserMapping::IVoxType &map, ImuProcess &imu, const NavState &prior, double begin,
                     double missing, PointCloudType &sample, std::vector<double> &weights,
                     const PointCloudType &dense);

    // A skipped scan can contribute a long extrapolation before any of
    // the current rays. In that case the missing turn is largely a common
    // pose error, not an observable change across this sweep.
    static constexpr double min_span = .018;
    static bool GapBeforeRays(const ImuProcess &imu, double first_ray, double missing);

    const SO3 *Seed() const { return seed_ ? &*seed_ : nullptr; }
    const SE3 &Origin() const { return origin_; }
    int FittedPrefix() const { return fitted_prefix_; }

    // After verification only. Correct both representations of the scan
    // and the cached IMU poses used by overlapping acquisitions.
    void Commit(const NavState &result, PointCloudType &full, PointCloudType &sample);

   private:
    double FirstWeight(double stamp) const;
    double LastWeight(double stamp) const;
    void ApplyShape(PointCloudType &cloud) const;

    ImuProcess &imu_;
    double begin_, missing_;
    double anchor_ = 0.;
    SE3 origin_, sensor_;
    std::optional<GapMotion> middle_;
    std::optional<PlaneTurn> turn_;
    std::optional<SO3> seed_;
    int fitted_prefix_ = 0;
};

}  // namespace lightning::lio
