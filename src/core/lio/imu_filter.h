#pragma once

#include "common/imu.h"

namespace lightning {

// A quadruped's body rates can change rapidly. Only suppress an isolated impulse
// bracketed by mutually consistent measurements. A causal slew limiter removes
// integrated angle and makes the result depend on scan boundaries.
class IMUFilter {
   public:
    static IMU Filter(const IMU& before, const IMU& current, const IMU& after) {
        const double left = current.timestamp - before.timestamp;
        const double right = after.timestamp - current.timestamp;
        if (left <= 0 || right <= 0 || left > 0.015 || right > 0.015) return current;
        IMU result = current;
        const Vec3d chord = after.angular_velocity - before.angular_velocity;
        const Vec3d middle = before.angular_velocity + (left / (left + right)) * chord;
        if (chord.norm() < 0.5 && (middle - current.angular_velocity).norm() > 6.0) {
            result.angular_velocity = middle;
        }
        return result;
    }
};

}  // namespace lightning
