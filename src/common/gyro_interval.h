#pragma once
#include "common/eigen_types.h"

namespace lightning {

// The previous and current LiDAR state times bound this independent
// integration. A zero duration means there was no continuous gyro coverage.
struct GyroInterval {
    SO3 rotation;
    double duration = 0.;
    // A complete correction interval can disappear between consecutive
    // packets. Track the measured break separately from a long keyframe span.
    static constexpr double interruption = .15;
    bool interrupted = false;
};
}  // namespace lightning
