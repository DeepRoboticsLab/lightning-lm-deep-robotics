#pragma once

#ifndef FASTER_LIO_IMU_PROCESSING_H
#define FASTER_LIO_IMU_PROCESSING_H

#include <glog/logging.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <iostream>
#include <vector>

#include "common/eigen_types.h"
#include "common/measure_group.h"
#include "common/point_def.h"
#include "core/lio/eskf.hpp"
#include "core/lio/imu_filter.h"
#include "core/lio/pose6d.h"
#include "utils/timer.h"

namespace lightning {

/// IMU处理类
class ImuProcess {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    ImuProcess();
    ~ImuProcess();

    void Reset();
    void SetExtrinsic(const Vec3d &transl, const Mat3d &rot);
    void SetGyrCov(const Vec3d &scaler);
    void SetAccCov(const Vec3d &scaler);
    void SetGyrBiasCov(const Vec3d &b_g);
    void SetAccBiasCov(const Vec3d &b_a);

    void Process(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &scan);

    // For short intervals bracketed by real samples preserve substepped
    // integration (up to one scan). Longer intervals need a motion prior.
    static constexpr double kMaxImuStep = 0.10;
    bool HadImuGap() const { return had_imu_gap_; }
    bool IsIMUInited() const { return imu_need_init_ == false; }
    void SetUseIMUFilter(bool enabled) { use_imu_filter_ = enabled; }
    bool UseIMUFilter() const { return use_imu_filter_; }
    void SetUsePhysicalMemsBounds(bool enabled) { use_physical_mems_bounds_ = enabled; }
    bool UsePhysicalMemsBounds() const { return use_physical_mems_bounds_; }

    double GetMeanAccNorm() const { return mean_acc_.norm(); }

    Eigen::Matrix<double, 12, 12> Q_;
    Vec3d cov_acc_;
    Vec3d cov_gyr_;
    Vec3d cov_acc_scale_;
    Vec3d cov_gyr_scale_;
    Vec3d cov_bias_gyr_;
    Vec3d cov_bias_acc_;

   private:
    void IMUInit(const MeasureGroup &meas, ESKF &kf_state, int &N);
    void UndistortPcl(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &pcl_out);

    static inline constexpr int max_init_count_ = 20;
    static inline constexpr double kPoseHistoryWindowSec = 0.6;

    PointCloudType::Ptr cur_pcl_un_ = nullptr;
    lightning::IMUPtr last_imu_ = nullptr;
    std::deque<lightning::IMUPtr> imu_queue_;

    // Rolling continuous IMU pose timeline (offset_time stores absolute timestamp in seconds)
    // so multi-LiDAR scans with negative per-point offsets relative to header.stamp are deskewed accurately.
    std::deque<Pose6D> pose_history_;
    Vec3d last_pred_pos_ = Vec3d::Zero();
    Mat3d last_pred_rot_ = Mat3d::Identity();
    bool has_last_pred_ = false;

    Mat3d R_lidar_imu_ = Mat3d::Identity();
    Vec3d t_lidar_mu_ = Vec3d::Zero();
    Vec3d mean_acc_ = Vec3d::Zero();
    Vec3d mean_gyr_ = Vec3d::Zero();
    Vec3d angvel_last_ = Vec3d::Zero();
    Vec3d acc_s_last_ = Vec3d::Zero();

    double last_lidar_end_time_ = 0.0;
    int init_iter_num_ = 1;
    bool had_imu_gap_ = false;
    bool b_first_frame_ = true;
    bool imu_need_init_ = true;

    bool use_imu_filter_ = true;
    bool use_physical_mems_bounds_ = false;
    IMUFilter filter_;
};

inline ImuProcess::ImuProcess() : b_first_frame_(true), imu_need_init_(true) {
    init_iter_num_ = 1;
    Q_.setZero();
    Q_.diagonal() << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5;
    cov_acc_ = Vec3d(0.1, 0.1, 0.1);
    cov_gyr_ = Vec3d(0.1, 0.1, 0.1);
    cov_bias_gyr_ = Vec3d(0.0001, 0.0001, 0.0001);
    cov_bias_acc_ = Vec3d(0.0001, 0.0001, 0.0001);
    mean_acc_ = Vec3d(0, 0, -1.0);
    mean_gyr_ = Vec3d(0, 0, 0);
    last_imu_.reset(new lightning::IMU());
}

inline ImuProcess::~ImuProcess() {}

inline void ImuProcess::Reset() {
    mean_acc_ = Vec3d(0, 0, -1.0);
    mean_gyr_ = Vec3d(0, 0, 0);
    angvel_last_.setZero();
    acc_s_last_.setZero();

    imu_need_init_ = true;
    init_iter_num_ = 1;
    imu_queue_.clear();
    pose_history_.clear();
    last_pred_pos_.setZero();
    last_pred_rot_.setIdentity();
    has_last_pred_ = false;
    last_lidar_end_time_ = 0.0;
    filter_.Reset();
    use_physical_mems_bounds_ = false;
    last_imu_.reset(new lightning::IMU());
    cur_pcl_un_.reset(new PointCloudType());
}

inline void ImuProcess::SetExtrinsic(const Vec3d &transl, const Mat3d &rot) {
    t_lidar_mu_ = transl;
    R_lidar_imu_ = rot;
}

inline void ImuProcess::SetGyrCov(const Vec3d &scaler) { cov_gyr_scale_ = scaler; }

inline void ImuProcess::SetAccCov(const Vec3d &scaler) { cov_acc_scale_ = scaler; }

inline void ImuProcess::SetGyrBiasCov(const Vec3d &b_g) { cov_bias_gyr_ = b_g; }

inline void ImuProcess::SetAccBiasCov(const Vec3d &b_a) { cov_bias_acc_ = b_a; }

inline void ImuProcess::IMUInit(const MeasureGroup &meas, ESKF &kf_state, int &N) {
    /** 1. initializing the gravity_, gyro bias, acc and gyro covariance
     ** 2. normalize the acceleration measurements to unit gravity_ **/

    Vec3d cur_acc, cur_gyr;

    if (b_first_frame_) {
        Reset();
        N = 1;
        b_first_frame_ = false;
        const auto &imu_acc = meas.imu_.front()->linear_acceleration;
        const auto &gyr_acc = meas.imu_.front()->angular_velocity;
        mean_acc_ = imu_acc;
        mean_gyr_ = gyr_acc;
    }

    for (const auto &imu : meas.imu_) {
        const auto &imu_acc = imu->linear_acceleration;
        const auto &gyr_acc = imu->angular_velocity;
        cur_acc = imu_acc;
        cur_gyr = gyr_acc;

        mean_acc_ += (cur_acc - mean_acc_) / N;
        mean_gyr_ += (cur_gyr - mean_gyr_) / N;

        cov_acc_ =
            cov_acc_ * (N - 1.0) / N + (cur_acc - mean_acc_).cwiseProduct(cur_acc - mean_acc_) * (N - 1.0) / (N * N);
        cov_gyr_ =
            cov_gyr_ * (N - 1.0) / N + (cur_gyr - mean_gyr_).cwiseProduct(cur_gyr - mean_gyr_) * (N - 1.0) / (N * N);

        N++;
    }

    auto init_state = kf_state.GetX();
    init_state.timestamp_ = meas.imu_.back()->timestamp;
    init_state.grav_ = S2(-mean_acc_ / mean_acc_.norm() * G_m_s2);
    init_state.bg_ = mean_gyr_;
    init_state.offset_t_lidar_ = t_lidar_mu_;
    init_state.offset_R_lidar_ = R_lidar_imu_;
    kf_state.ChangeX(init_state);

    auto init_P = kf_state.GetP();
    init_P.setIdentity();
    init_P(6, 6) = init_P(7, 7) = init_P(8, 8) = 0.00001;
    init_P(9, 9) = init_P(10, 10) = init_P(11, 11) = 0.00001;
    init_P(15, 15) = init_P(16, 16) = init_P(17, 17) = 0.0001;
    init_P(18, 18) = init_P(19, 19) = init_P(20, 20) = 0.001;
    init_P(21, 21) = init_P(22, 22) = 0.00001;
    kf_state.ChangeP(init_P);

    last_imu_ = std::make_shared<IMU>(*meas.imu_.back());
}

inline void ImuProcess::UndistortPcl(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &pcl_out) {
    /*** build local IMU sequence with last frame tail prepended (never mutating meas.imu_ in place) ***/
    std::vector<IMU> v_imu;
    v_imu.reserve(meas.imu_.size() + 1);
    v_imu.push_back(*last_imu_);
    for (const auto &imu : meas.imu_) {
        if (use_imu_filter_) {
            v_imu.push_back(filter_.Filter(*imu));
        } else {
            v_imu.push_back(*imu);
        }
    }

    const double &pcl_beg_time = meas.lidar_begin_time_;
    const double &pcl_end_time = meas.lidar_end_time_;

    /*** Anchor rolling IMU pose history to post-ESKF state at last_lidar_end_time_ ***/
    auto imu_state = kf_state.GetX();
    if (!pose_history_.empty() && has_last_pred_) {
        const Mat3d R_corr = imu_state.rot_.matrix() * last_pred_rot_.transpose();
        for (auto &hp : pose_history_) {
            hp.pos = R_corr * (hp.pos - last_pred_pos_) + imu_state.pos_;
            hp.rot = R_corr * hp.rot;
            hp.vel = R_corr * hp.vel;
            hp.acc = R_corr * hp.acc;
        }
        auto &back = pose_history_.back();
        back.pos = imu_state.pos_;
        back.rot = imu_state.rot_.matrix();
        back.vel = imu_state.vel_;
        back.acc = acc_s_last_;
        back.gyr = angvel_last_;
        back.offset_time = last_lidar_end_time_;
    } else {
        pose_history_.clear();
        const double t_anchor = (last_lidar_end_time_ > 0.0) ? last_lidar_end_time_ : v_imu.front().timestamp;
        pose_history_.emplace_back(t_anchor, acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_,
                                   imu_state.rot_.matrix());
    }

    /*** forward propagation at each IMU sample ***/
    Vec3d angvel_avr, acc_avr;
    double dt = 0.0;
    Vec3d acc = Vec3d::Zero();
    Vec3d gyro = Vec3d::Zero();
    bool has_valid_imu_step = false;

    const Vec3d eff_cov_gyr = use_physical_mems_bounds_ ? cov_gyr_.cwiseMin(0.001) : cov_gyr_;
    const Vec3d eff_cov_bg = use_physical_mems_bounds_ ? cov_bias_gyr_.cwiseMin(1e-6) : cov_bias_gyr_;
    const Vec3d eff_cov_ba = use_physical_mems_bounds_ ? cov_bias_acc_.cwiseMin(1e-5) : cov_bias_acc_;

    auto predict_substepped = [&](double total_dt, const Vec3d &gyro_in, const Vec3d &acc_in) {
        if (total_dt <= 1e-9) {
            return;
        }
        // Physical impact/saturation guard: hard mechanical shocks (> 2.2g) induce MEMS cross-axis
        // nonlinearity and aliasing; inflate accelerometer covariance and cap extreme impact spikes.
        Vec3d acc_use = acc_in;
        const double acc_norm = acc_in.norm();
        double acc_cov_scale = 1.0;
        if (acc_norm > 22.0) {
            const double excess = (acc_norm - 22.0) / 5.0;
            acc_cov_scale = 1.0 + excess * excess;
            if (acc_norm > 30.0) {
                acc_use *= (30.0 / acc_norm);
            }
        }
        Q_.block<3, 3>(0, 0).diagonal() = eff_cov_gyr;
        Q_.block<3, 3>(3, 3).diagonal() = cov_acc_ * acc_cov_scale;
        Q_.block<3, 3>(6, 6).diagonal() = eff_cov_bg;
        Q_.block<3, 3>(9, 9).diagonal() = eff_cov_ba;

        const int steps = total_dt > 0.025 ? static_cast<int>(std::ceil(total_dt / 0.01)) : 1;
        const double sub_dt = total_dt / steps;
        for (int s = 0; s < steps; ++s) {
            kf_state.Predict(sub_dt, Q_, gyro_in, acc_use);
        }
    };

    auto bridge_gap = [&](double end, const Vec3d& rate) {
        const double start = pose_history_.back().offset_time;
        const double duration = end - start;
        if (duration <= 0.0) return;
        had_imu_gap_ = true;
        has_valid_imu_step = false;
        LOG(WARNING) << "IMU coverage gap " << duration << " s, using motion prior";
        // Never integrate a single body-rate spike over a long outage. Split
        // near scan start to keep the deskew interpolation local in time.
        angvel_last_ = rate;
        acc_s_last_.setZero();
        auto advance = [&](double t) {
            kf_state.PredictGap(t - pose_history_.back().offset_time, angvel_last_);
            imu_state = kf_state.GetX();
            pose_history_.emplace_back(t, acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_,
                                       imu_state.rot_.matrix());
        };
        if (start < pcl_beg_time && pcl_beg_time < end) advance(pcl_beg_time);
        advance(end);
    };

    for (size_t i = 0; i + 1 < v_imu.size(); ++i) {
        const auto &head = v_imu[i];
        const auto &tail = v_imu[i + 1];

        if (tail.timestamp <= last_lidar_end_time_) {
            continue;
        }

        if (tail.timestamp - head.timestamp > kMaxImuStep &&
            (tail.timestamp - pose_history_.back().offset_time > kMaxImuStep ||
             pose_history_.back().offset_time - head.timestamp > kMaxImuStep)) {
            // Short outages can span a turn. Interpolate gyro only between
            // nearby samples, without integrating unobserved acceleration.
            const double span = tail.timestamp - head.timestamp;
            const double alpha = std::clamp((pose_history_.back().offset_time - head.timestamp) / span, 0.0, 1.0);
            Vec3d rate = Vec3d::Zero();
            if (span <= 0.5) {
                rate = (0.5 * (1 - alpha)) * head.angular_velocity +
                       (0.5 * (1 + alpha)) * tail.angular_velocity - kf_state.GetX().bg_;
                if (!rate.allFinite() || rate.norm() > 4.0) rate.setZero();
            }
            bridge_gap(tail.timestamp, rate);
            continue;  // Integrate the remaining, genuinely observed intervals.
        }

        angvel_avr = 0.5 * (head.angular_velocity + tail.angular_velocity);
        acc_avr = 0.5 * (head.linear_acceleration + tail.linear_acceleration);
        acc_avr = acc_avr * G_m_s2 / mean_acc_.norm();

        if (head.timestamp < last_lidar_end_time_) {
            dt = tail.timestamp - last_lidar_end_time_;
        } else {
            dt = tail.timestamp - head.timestamp;
        }

        if (dt <= 0.0) {
            continue;
        }

        acc = acc_avr;
        gyro = angvel_avr;
        has_valid_imu_step = true;

        predict_substepped(dt, gyro, acc);

        /* save the poses at each IMU measurement (using absolute timestamp in offset_time) */
        imu_state = kf_state.GetX();
        angvel_last_ = angvel_avr - imu_state.bg_;
        acc_s_last_ = imu_state.rot_ * (acc_avr - imu_state.ba_);
        for (int axis = 0; axis < 3; ++axis) {
            acc_s_last_[axis] += imu_state.grav_[axis];
        }
        if (kf_state.ConstantVelocity()) {
            acc_s_last_.setZero();
        }

        pose_history_.emplace_back(tail.timestamp, acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_,
                                   imu_state.rot_.matrix());
    }

    /*** calculate the pos and attitude prediction at the frame-end ***/
    const double t_last_prop = pose_history_.back().offset_time;
    if (pcl_end_time > t_last_prop) {
        dt = pcl_end_time - t_last_prop;
        if (dt <= kMaxImuStep && has_valid_imu_step) {
            predict_substepped(dt, gyro, acc);
            imu_state = kf_state.GetX();
            pose_history_.emplace_back(pcl_end_time, acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_,
                                       imu_state.rot_.matrix());
        } else {
            Vec3d rate = Vec3d::Zero();
            if (pcl_end_time - v_imu.back().timestamp <= kMaxImuStep && angvel_last_.norm() < 4.0)
                rate = angvel_last_;
            bridge_gap(pcl_end_time, rate);
        }
    }

    kf_state.SetTime(pcl_end_time);
    imu_state = kf_state.GetX();
    last_pred_pos_ = imu_state.pos_;
    last_pred_rot_ = imu_state.rot_.matrix();
    has_last_pred_ = true;

    last_imu_ = std::make_shared<IMU>(v_imu.back());
    last_lidar_end_time_ = std::max(last_lidar_end_time_, pcl_end_time);

    // Prune pose history outside the rolling window (always keep >= 2 entries for interpolation).
    while (pose_history_.size() > 2 && pose_history_[1].offset_time < pcl_end_time - kPoseHistoryWindowSec) {
        pose_history_.pop_front();
    }

    /*** sort point clouds by offset time ***/
    pcl_out = meas.scan_;
    std::sort(pcl_out->points.begin(), pcl_out->points.end(),
              [](const PointType &p1, const PointType &p2) { return p1.timestamp < p2.timestamp; });

    /*** undistort each lidar point (backward propagation over continuous absolute-time history) ***/
    if (pcl_out->empty() || pose_history_.size() < 2) {
        return;
    }

    const Mat3d R_end_inv = imu_state.rot_.inverse().matrix();
    const Mat3d off_R = imu_state.offset_R_lidar_.matrix();
    const Mat3d off_R_inv = imu_state.offset_R_lidar_.inverse().matrix();
    const Vec3d off_t = imu_state.offset_t_lidar_;

    size_t kp_idx = pose_history_.size() - 1;
    for (int pi = static_cast<int>(pcl_out->points.size()) - 1; pi >= 0; --pi) {
        auto &pt = pcl_out->points[pi];
        const double t_pt = pcl_beg_time + pt.timestamp * 1e-3;

        while (kp_idx > 1 && pose_history_[kp_idx - 1].offset_time > t_pt) {
            --kp_idx;
        }

        const auto &head = pose_history_[kp_idx - 1];
        const auto &tail = pose_history_[kp_idx];

        double dt_pt = t_pt - head.offset_time;
        if (dt_pt < 0.0) {
            dt_pt = 0.0;
        } else if (dt_pt > 0.1) {
            dt_pt = 0.1;
        }

        // Exact SO(3) exponential map (fixes 2x over-rotation from math::exp half-angle convention).
        const Mat3d R_i = head.rot * SO3::exp(tail.gyr * dt_pt).matrix();
        const Vec3d P_i(pt.x, pt.y, pt.z);
        const Vec3d T_ei = head.pos + head.vel * dt_pt + 0.5 * tail.acc * dt_pt * dt_pt - imu_state.pos_;
        const Vec3d p_compensate = off_R_inv * (R_end_inv * (R_i * (off_R * P_i + off_t) + T_ei) - off_t);

        pt.x = static_cast<float>(p_compensate(0));
        pt.y = static_cast<float>(p_compensate(1));
        pt.z = static_cast<float>(p_compensate(2));
    }
}

inline void ImuProcess::Process(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &scan) {
    // Earlier clouds may be owned by keyframes. Detach, never clear their points.
    scan.reset();
    had_imu_gap_ = false;
    if (!meas.scan_ || !std::isfinite(meas.lidar_end_time_) ||
        (last_lidar_end_time_ > 0 && meas.lidar_end_time_ <= last_lidar_end_time_)) return;
    if (imu_need_init_) {
        if (meas.imu_.empty()) return;
        /// The very first lidar frame
        IMUInit(meas, kf_state, init_iter_num_);

        imu_need_init_ = true;

        last_imu_ = std::make_shared<IMU>(*meas.imu_.back());

        auto imu_state = kf_state.GetX();
        if (init_iter_num_ > max_init_count_) {
            cov_acc_ *= pow(G_m_s2 / mean_acc_.norm(), 2);
            imu_need_init_ = false;

            cov_acc_ = cov_acc_scale_;
            cov_gyr_ = cov_gyr_scale_;
            LOG(INFO) << "imu init done, bg: " << imu_state.bg_.transpose() << ", ba: " << imu_state.ba_.transpose();
        } else {
            LOG(INFO) << "waiting for imu init ... " << init_iter_num_;
        }

        return;
    }

    Timer::Evaluate([&, this]() { UndistortPcl(meas, kf_state, scan); }, "Undistort Pcl");
}
}  // namespace lightning

#endif
