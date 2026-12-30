//
// Created by user on 2026/3/18.
//

#ifndef LIGHTNING_IMU_FILTER_H
#define LIGHTNING_IMU_FILTER_H

#include "common/eigen_types.h"
#include "common/imu.h"

#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

namespace lightning {

/**
 * Zero-lag gyro glitch/spike guard.
 *
 * Replaces only non-finite values or isolated extreme glitches against the
 * recent sliding median while passing legitimate agile robot rotations
 * through unaltered. There is no slew-rate clipping and no moving-average
 * phase lag that would desynchronize gyro from raw linear acceleration.
 */
class IMUFilter {
   private:
    struct Config {
        int median_window_size = 5;    // Odd sliding window for median reference
        double spike_threshold = 8.0;  // Adaptive dispersion multiplier for glitch detection
        double min_spike_jump = 6.0;   // Minimum jump (rad/s) above median to count as a spike
        double max_abs_gyro = 15.0;    // Physical sanity ceiling (rad/s)
        bool enable_adaptive = true;   // Scale threshold by running dispersion
    } config_;

    std::deque<double> gyro_x_history_;
    std::deque<double> gyro_y_history_;
    std::deque<double> gyro_z_history_;

    IMU prev_filtered_;

    double gyro_mean_[3] = {0};
    double gyro_std_[3] = {0};
    int sample_count_ = 0;

   public:
    IMUFilter() { prev_filtered_.timestamp = -1; }

    void SetMedianWindowSize(int size) {
        if (size >= 3 && size % 2 == 1) {
            config_.median_window_size = size;
        }
    }

    void SetSpikeThreshold(double threshold) { config_.spike_threshold = std::abs(threshold); }

    void Reset() {
        gyro_x_history_.clear();
        gyro_y_history_.clear();
        gyro_z_history_.clear();
        prev_filtered_.timestamp = -1;
        for (int i = 0; i < 3; ++i) {
            gyro_mean_[i] = 0.0;
            gyro_std_[i] = 0.0;
        }
        sample_count_ = 0;
    }

    IMU Filter(const IMU &raw_data) {
        IMU filtered = raw_data;  // only angular_velocity is guarded; acceleration stays raw

        filtered.angular_velocity.x() = processAxis(raw_data.angular_velocity.x(), gyro_x_history_, 0);
        filtered.angular_velocity.y() = processAxis(raw_data.angular_velocity.y(), gyro_y_history_, 1);
        filtered.angular_velocity.z() = processAxis(raw_data.angular_velocity.z(), gyro_z_history_, 2);

        updateBuffer(filtered);
        updateStatistics(filtered);
        prev_filtered_ = filtered;
        return filtered;
    }

   private:
    double medianOf(const std::deque<double> &history) const {
        if (history.empty()) {
            return 0.0;
        }
        const int n = std::min(static_cast<int>(history.size()), config_.median_window_size);
        std::vector<double> window(history.end() - n, history.end());
        std::nth_element(window.begin(), window.begin() + window.size() / 2, window.end());
        return window[window.size() / 2];
    }

    double processAxis(double raw_value, const std::deque<double> &history, int axis_idx) const {
        if (!std::isfinite(raw_value)) {
            return medianOf(history);
        }
        if (std::abs(raw_value) > config_.max_abs_gyro) {
            return medianOf(history);
        }

        if (static_cast<int>(history.size()) >= config_.median_window_size && sample_count_ > 100) {
            const double median = medianOf(history);
            const double diff = std::abs(raw_value - median);

            double threshold = config_.min_spike_jump;
            if (config_.enable_adaptive && gyro_std_[axis_idx] > 0.0) {
                threshold = std::max(threshold, config_.spike_threshold * gyro_std_[axis_idx]);
            }

            if (diff > threshold) {
                LOG(INFO) << "zero-lag imu spike guard: axis=" << axis_idx << " diff=" << diff
                          << " threshold=" << threshold << " raw=" << raw_value << " -> median=" << median;
                return median;
            }
        }
        return raw_value;
    }

    void updateBuffer(const IMU &data) {
        gyro_x_history_.push_back(data.angular_velocity.x());
        gyro_y_history_.push_back(data.angular_velocity.y());
        gyro_z_history_.push_back(data.angular_velocity.z());

        const int max_history = std::max(config_.median_window_size, 10);
        while (static_cast<int>(gyro_x_history_.size()) > max_history) {
            gyro_x_history_.pop_front();
            gyro_y_history_.pop_front();
            gyro_z_history_.pop_front();
        }
    }

    void updateStatistics(const IMU &data) {
        constexpr double alpha = 0.01;
        if (sample_count_ == 0) {
            for (int i = 0; i < 3; ++i) {
                gyro_mean_[i] = data.angular_velocity[i];
                gyro_std_[i] = 0.1;
            }
        } else {
            for (int i = 0; i < 3; ++i) {
                gyro_mean_[i] = (1.0 - alpha) * gyro_mean_[i] + alpha * data.angular_velocity[i];
                gyro_std_[i] = (1.0 - alpha) * gyro_std_[i] + alpha * std::abs(data.angular_velocity[i] - gyro_mean_[i]);
            }
        }
        sample_count_++;
    }
};
}  // namespace lightning

#endif  // LIGHTNING_IMU_FILTER_H
