//
// Created by user on 2026/3/18.
//

#ifndef LIGHTNING_IMU_FILTER_H
#define LIGHTNING_IMU_FILTER_H

#include "common/eigen_types.h"
#include "common/imu.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

namespace lightning {

/**
 * Spike-only IMU guard.
 *
 * Rejects non-finite readings and isolated non-physical angular-velocity spikes
 * without applying low-pass moving-average lag or low slew-rate clipping to
 * genuine robot dynamics.
 */
class IMUFilter {
   private:
    struct Config {
        int median_window_size = 5;     // Rolling window for spike MAD estimate
        double rate_limit = 2500.0;     // Physical angular-acceleration glitch guard (rad/s^2)
        double max_gyro_abs = 35.0;     // Physical MEMS full-scale bound (~2000 deg/s)
        double spike_threshold = 15.0;  // MAD multiplier for isolated telemetry spike rejection
        double min_mad_floor = 0.25;    // Floor (rad/s) so quiet-to-turn transitions never trigger
    } config_;

    std::deque<double> gyro_x_history_;
    std::deque<double> gyro_y_history_;
    std::deque<double> gyro_z_history_;

    IMU prev_filtered_;

   public:
    IMUFilter() { prev_filtered_.timestamp = -1.0; }

    void Reset() {
        gyro_x_history_.clear();
        gyro_y_history_.clear();
        gyro_z_history_.clear();
        prev_filtered_ = IMU();
        prev_filtered_.timestamp = -1.0;
    }

    void SetMedianWindowSize(int size) {
        if (size >= 3 && size % 2 == 1) {
            config_.median_window_size = size;
        }
    }

    void SetRateLimit(double limit) { config_.rate_limit = std::abs(limit); }

    void SetSpikeThreshold(double threshold) { config_.spike_threshold = threshold; }

    IMU Filter(const IMU &raw_data) {
        // Never double-filter an already processed sample or non-increasing timestamp.
        if (prev_filtered_.timestamp > 0.0 && raw_data.timestamp <= prev_filtered_.timestamp) {
            return raw_data;
        }

        IMU filtered = raw_data;

        // Guard non-finite measurements.
        if (!filtered.angular_velocity.allFinite()) {
            filtered.angular_velocity =
                prev_filtered_.timestamp > 0.0 ? prev_filtered_.angular_velocity : Vec3d::Zero();
        }
        if (!filtered.linear_acceleration.allFinite()) {
            filtered.linear_acceleration =
                prev_filtered_.timestamp > 0.0 ? prev_filtered_.linear_acceleration : Vec3d(0.0, 0.0, 9.81);
        }

        const double dt = (prev_filtered_.timestamp > 0.0) ? (raw_data.timestamp - prev_filtered_.timestamp) : -1.0;

        filtered.angular_velocity.x() =
            filterSpikeAxis(filtered.angular_velocity.x(), prev_filtered_.angular_velocity.x(), gyro_x_history_, dt);
        filtered.angular_velocity.y() =
            filterSpikeAxis(filtered.angular_velocity.y(), prev_filtered_.angular_velocity.y(), gyro_y_history_, dt);
        filtered.angular_velocity.z() =
            filterSpikeAxis(filtered.angular_velocity.z(), prev_filtered_.angular_velocity.z(), gyro_z_history_, dt);

        pushHistory(gyro_x_history_, filtered.angular_velocity.x());
        pushHistory(gyro_y_history_, filtered.angular_velocity.y());
        pushHistory(gyro_z_history_, filtered.angular_velocity.z());

        prev_filtered_ = filtered;
        return filtered;
    }

   private:
    void pushHistory(std::deque<double> &history, double v) {
        history.push_back(v);
        const size_t max_history = static_cast<size_t>(std::max(config_.median_window_size, 9));
        while (history.size() > max_history) {
            history.pop_front();
        }
    }

    double filterSpikeAxis(double raw_value, double prev_value, const std::deque<double> &history, double dt) {
        const bool exceeds_abs = std::abs(raw_value) > config_.max_gyro_abs;
        const bool exceeds_rate =
            (dt > 1e-4 && dt < 0.1 && prev_filtered_.timestamp > 0.0) &&
            (std::abs(raw_value - prev_value) > config_.rate_limit * dt);

        if (!exceeds_abs && !exceeds_rate) {
            return raw_value;
        }

        if (static_cast<int>(history.size()) < config_.median_window_size) {
            return exceeds_abs ? prev_value : raw_value;
        }

        std::vector<double> win(history.end() - config_.median_window_size, history.end());
        auto mid_it = win.begin() + win.size() / 2;
        std::nth_element(win.begin(), mid_it, win.end());
        const double median = *mid_it;

        std::vector<double> abs_dev(win.size());
        for (size_t i = 0; i < win.size(); ++i) {
            abs_dev[i] = std::abs(win[i] - median);
        }
        auto mad_it = abs_dev.begin() + abs_dev.size() / 2;
        std::nth_element(abs_dev.begin(), mad_it, abs_dev.end());
        const double mad = std::max(*mad_it * 1.4826, config_.min_mad_floor);

        if (exceeds_abs || std::abs(raw_value - median) > config_.spike_threshold * mad) {
            return median;
        }
        return raw_value;
    }
};
}  // namespace lightning

#endif  // LIGHTNING_IMU_FILTER_H
