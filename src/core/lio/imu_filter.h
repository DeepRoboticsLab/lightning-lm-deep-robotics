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

class IMUFilter {
   private:
    // 配置参数
    struct Config {
        int median_window_size = 5;    // 中值滤波窗口大小
        int moving_avg_window = 3;     // 移动平均窗口 (保留配置兼容性)
        double rate_limit = 3.0;       // 保留接口兼容性
        double spike_threshold = 3.0;  // 毛刺检测阈值 (标准差倍数)
        double min_spike_delta = 1.0;  // 最小毛刺门限 (rad/s)，避免误切正常步态/转向动态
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

    void Reset() {
        buffer_.clear();
        gyro_x_history_.clear();
        gyro_y_history_.clear();
        gyro_z_history_.clear();
        prev_filtered_ = IMU();
        prev_filtered_.timestamp = -1;
        for (int i = 0; i < 3; ++i) {
            gyro_mean_[i] = 0.0;
            gyro_std_[i] = 0.0;
        }
        sample_count_ = 0;
    }

    // 设置滤波参数
    void SetMedianWindowSize(int size) {
        if (size >= 3 && size % 2 == 1) {
            config_.median_window_size = size;
        }
    }

    void SetRateLimit(double limit) { config_.rate_limit = std::abs(limit); }

    void SetSpikeThreshold(double threshold) { config_.spike_threshold = threshold; }

    // 主滤波函数：仅抑制极端单点毛刺，不引入平滑相位滞后或低阈值角加速度限幅
    IMU Filter(const IMU &raw_data) {
        IMU filtered = raw_data;

        for (int i = 0; i < 3; ++i) {
            if (!std::isfinite(filtered.angular_velocity[i])) {
                filtered.angular_velocity[i] =
                    (prev_filtered_.timestamp > 0 && std::isfinite(prev_filtered_.angular_velocity[i]))
                        ? prev_filtered_.angular_velocity[i]
                        : 0.0;
            }
        }

        // 1. 更新缓冲区
        updateBuffer(filtered);

        // 2. 逐轴毛刺检测与替换（正常平滑角速度零滞后直通）
        filtered.angular_velocity.x() = processAxis(filtered.angular_velocity.x(), gyro_x_history_, 0);
        filtered.angular_velocity.y() = processAxis(filtered.angular_velocity.y(), gyro_y_history_, 1);
        filtered.angular_velocity.z() = processAxis(filtered.angular_velocity.z(), gyro_z_history_, 2);

        // 3. 更新统计信息（用于自适应阈值）
        updateStatistics(filtered);

        prev_filtered_ = filtered;
        return filtered;
    }

   private:
    // 处理单个轴的数据：仅在检测到显著毛刺时以窗口中位数替换，并修正历史尾部避免污染后续窗口
    double processAxis(double raw_value, std::deque<double> &history, int axis_idx) {
        if (history.size() >= static_cast<size_t>(config_.median_window_size) && sample_count_ > 20) {
            double filtered = detectAndRemoveSpike(raw_value, history, axis_idx);
            history.back() = filtered;
            return filtered;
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
        size_t max_history = static_cast<size_t>(std::max({config_.median_window_size, config_.moving_avg_window, 10}));
        while (gyro_x_history_.size() > max_history) {
            gyro_x_history_.pop_front();
            gyro_y_history_.pop_front();
            gyro_z_history_.pop_front();
        }
    }

    // 毛刺检测与替换（结合窗口 MAD 与运行标准差，保证最小门限防止误切正常转向/步态）
    double detectAndRemoveSpike(double value, std::deque<double> &history, int axis_idx) {
        if (history.size() < static_cast<size_t>(config_.median_window_size)) {
            return value;
        }

        // 计算当前窗口的中位数
        std::vector<double> window(history.end() - config_.median_window_size, history.end());
        std::nth_element(window.begin(), window.begin() + window.size() / 2, window.end());
        double median = window[window.size() / 2];

        // 计算窗口 MAD 估计稳健标准差
        std::vector<double> abs_dev(window.size());
        for (size_t i = 0; i < window.size(); ++i) {
            abs_dev[i] = std::abs(window[i] - median);
        }
        std::nth_element(abs_dev.begin(), abs_dev.begin() + abs_dev.size() / 2, abs_dev.end());
        double robust_sigma = 1.4826 * abs_dev[abs_dev.size() / 2];

        // 计算与中位数的偏差
        double diff = std::abs(value - median);

        // 自适应阈值，保留安全下限避免切掉真实机器人快速转向与足端冲击
        double sigma = std::max(gyro_std_[axis_idx], robust_sigma);
        double threshold = std::max(config_.spike_threshold * sigma, config_.min_spike_delta);

        // 如果是毛刺，用中位数替换
        if (diff > threshold) {
            LOG(INFO) << "find imu spike: " << diff << ", " << threshold;
            return median;
        }

        return value;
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
