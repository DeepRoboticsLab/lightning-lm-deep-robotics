//
// Created by user on 2026/3/18.
//

#ifndef LIGHTNING_IMU_FILTER_H
#define LIGHTNING_IMU_FILTER_H

#include "common/eigen_types.h"
#include "common/imu.h"

#include <deque>

namespace lightning {

class IMUFilter {
   private:
    // 配置参数
    struct Config {
        int median_window_size = 5;    // 中值滤波窗口大小
        int moving_avg_window = 3;     // 移动平均窗口
        double rate_limit = 3.0;       // 角速度变化率限制 (rad/s²)
        double spike_threshold = 3.0;  // 毛刺检测阈值 (标准差倍数)
        bool enable_adaptive = true;   // 启用自适应滤波
    } config_;

    // 数据缓冲区
    std::deque<IMU> buffer_;
    std::deque<double> gyro_x_history_;
    std::deque<double> gyro_y_history_;
    std::deque<double> gyro_z_history_;

    // 上一帧滤波后的值
    IMU prev_filtered_;

    // 统计信息
    double gyro_mean_[3] = {0};
    double gyro_std_[3] = {0};
    int sample_count_ = 0;

   public:
    IMUFilter() { prev_filtered_.timestamp = -1; }

    // 设置滤波参数
    void SetMedianWindowSize(int size) {
        if (size >= 3 && size % 2 == 1) {
            config_.median_window_size = size;
        }
    }

    void SetRateLimit(double limit) { config_.rate_limit = std::abs(limit); }

    void SetSpikeThreshold(double threshold) { config_.spike_threshold = threshold; }

    // 主滤波函数
    IMU Filter(const IMU &raw_data) {
        IMU filtered = raw_data;

        // 1. 更新缓冲区
        updateBuffer(raw_data);

        // 2. 单点尖刺保护（保留动态转向角速度，避免 rate_limit 削峰与均值相位滞后）
        filtered.angular_velocity.x() = processAxis(raw_data.angular_velocity.x(), gyro_x_history_, 0);
        filtered.angular_velocity.y() = processAxis(raw_data.angular_velocity.y(), gyro_y_history_, 1);
        filtered.angular_velocity.z() = processAxis(raw_data.angular_velocity.z(), gyro_z_history_, 2);

        // 3. 更新统计信息（用于自适应尖刺阈值）
        updateStatistics(filtered);

        prev_filtered_ = filtered;
        return filtered;
    }

   private:
    // 处理单个轴的数据：仅剔除显著高于动态范围的单点尖刺
    double processAxis(double raw_value, std::deque<double> &history, int axis_idx) {
        if (history.size() >= config_.median_window_size && sample_count_ > 20) {
            return detectAndRemoveSpike(raw_value, history, axis_idx);
        }
        return raw_value;
    }

    // 更新缓冲区
    void updateBuffer(const IMU &data) {
        // 更新各轴历史数据
        gyro_x_history_.push_back(data.angular_velocity.x());
        gyro_y_history_.push_back(data.angular_velocity.y());
        gyro_z_history_.push_back(data.angular_velocity.z());

        // 限制历史数据长度
        int max_history = std::max({config_.median_window_size, config_.moving_avg_window, 10});
        while (gyro_x_history_.size() > max_history) {
            gyro_x_history_.pop_front();
            gyro_y_history_.pop_front();
            gyro_z_history_.pop_front();
        }
    }

    // 毛刺检测与替换
    double detectAndRemoveSpike(double value, std::deque<double> &history, int axis_idx) {
        if (history.size() < config_.median_window_size) {
            return value;
        }

        // 计算当前窗口的中位数
        std::vector<double> window(history.end() - config_.median_window_size, history.end());
        std::nth_element(window.begin(), window.begin() + window.size() / 2, window.end());
        double median = window[window.size() / 2];

        // 计算与中位数的偏差
        double diff = std::abs(value - median);

        // 稳健自适应尖刺阈值：仅拦截单点极端毛刺，不截断正常急转弯
        double threshold = std::max(6.0, 8.0 * gyro_std_[axis_idx]);

        // 如果是毛刺，用中位数替换
        if (diff > threshold) {
            LOG_EVERY_N(INFO, 50) << "find imu spike: " << diff << ", " << threshold;
            return median;
        }

        return value;
    }

    // 中值滤波
    double medianFilter(double value, std::deque<double> &history) {
        if (history.size() < config_.median_window_size) {
            return value;
        }

        // 取最近N个值进行中值滤波
        std::vector<double> window(history.end() - config_.median_window_size, history.end());
        std::nth_element(window.begin(), window.begin() + window.size() / 2, window.end());
        return window[window.size() / 2];
    }

    // 移动平均
    double movingAverage(double value, std::deque<double> &history) {
        if (history.size() < config_.moving_avg_window) {
            return value;
        }

        double sum = 0;
        auto it = history.end() - config_.moving_avg_window;
        for (; it != history.end(); ++it) {
            sum += *it;
        }
        return sum / config_.moving_avg_window;
    }

    // 速率限制
    double rateLimit(double current, double previous, double dt) {
        double max_change = config_.rate_limit * dt;
        double diff = current - previous;

        if (std::abs(diff) > max_change) {
            return previous + (diff > 0 ? max_change : -max_change);
        }
        return current;
    }

    // 更新统计信息
    void updateStatistics(const IMU &data) {
        const double alpha = 0.01;  // 指数移动平均系数

        if (sample_count_ == 0) {
            gyro_mean_[0] = data.angular_velocity[0];
            gyro_mean_[1] = data.angular_velocity[1];
            gyro_mean_[2] = data.angular_velocity[2];
            gyro_std_[0] = 0.1;  // 初始值
            gyro_std_[1] = 0.1;
            gyro_std_[2] = 0.1;
        } else {
            // 更新均值
            double prev_mean[3] = {gyro_mean_[0], gyro_mean_[1], gyro_mean_[2]};
            gyro_mean_[0] = (1 - alpha) * gyro_mean_[0] + alpha * data.angular_velocity[0];
            gyro_mean_[1] = (1 - alpha) * gyro_mean_[1] + alpha * data.angular_velocity[1];
            gyro_mean_[2] = (1 - alpha) * gyro_mean_[2] + alpha * data.angular_velocity[2];

            // 更新标准差
            gyro_std_[0] = (1 - alpha) * gyro_std_[0] + alpha * std::abs(data.angular_velocity[0] - gyro_mean_[0]);
            gyro_std_[1] = (1 - alpha) * gyro_std_[1] + alpha * std::abs(data.angular_velocity[1] - gyro_mean_[1]);
            gyro_std_[2] = (1 - alpha) * gyro_std_[2] + alpha * std::abs(data.angular_velocity[2] - gyro_mean_[2]);
        }

        sample_count_++;
    }
};
}  // namespace lightning

#endif  // LIGHTNING_IMU_FILTER_H
