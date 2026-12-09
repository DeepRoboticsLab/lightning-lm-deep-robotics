//
// Zero-lag IMU sanity guard preserving full high-dynamic quadruped turning,
// free-fall, and landing impulse kinematics without phase lag or impulse clipping.
//

#ifndef LIGHTNING_IMU_FILTER_H
#define LIGHTNING_IMU_FILTER_H

#include "common/eigen_types.h"
#include "common/imu.h"

#include <algorithm>
#include <cmath>

namespace lightning {

class IMUFilter {
   private:
    struct Config {
        int median_window_size = 5;    // API compatibility
        double rate_limit = 200.0;     // API compatibility
        double spike_threshold = 6.0;  // API compatibility
        // Hardware saturation / corrupted-packet sanity ceilings (well above
        // real quadruped step-down impacts up to ~9g and ~6 rad/s body rebounds).
        double max_gyro_abs = 35.0;    // rad/s (~2000 deg/s MEMS full-scale)
        double max_acc_norm = 160.0;   // m/s^2 (~16g MEMS full-scale)
    } config_;

    IMU prev_filtered_;

   public:
    IMUFilter() { prev_filtered_.timestamp = -1; }

    void SetMedianWindowSize(int size) {
        if (size >= 3 && size % 2 == 1) {
            config_.median_window_size = size;
        }
    }

    void SetRateLimit(double limit) { config_.rate_limit = std::abs(limit); }

    void SetSpikeThreshold(double threshold) { config_.spike_threshold = threshold; }

    IMU Filter(const IMU &raw_data) {
        IMU filtered = raw_data;

        const bool has_prev = prev_filtered_.timestamp > 0.0;

        if (!filtered.angular_velocity.allFinite() ||
            filtered.angular_velocity.cwiseAbs().maxCoeff() > config_.max_gyro_abs) {
            filtered.angular_velocity = has_prev ? prev_filtered_.angular_velocity : Vec3d::Zero();
        }

        if (!filtered.linear_acceleration.allFinite() ||
            filtered.linear_acceleration.norm() > config_.max_acc_norm) {
            filtered.linear_acceleration =
                has_prev ? prev_filtered_.linear_acceleration : Vec3d(0.0, 0.0, 9.81);
        }

        prev_filtered_ = filtered;
        return filtered;
    }
};

}  // namespace lightning

#endif  // LIGHTNING_IMU_FILTER_H
