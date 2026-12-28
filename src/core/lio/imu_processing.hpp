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
#include "core/lio/scan_motion.h"
#include "core/lio/gravity_transport.h"
#include "core/lio/gap_rotation.h"
#include "core/lio/sweep_rotation.h"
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

    bool IsIMUInited() const { return imu_need_init_ == false; }
    void SetUseIMUFilter(bool enabled) { use_imu_filter_ = enabled; }
    bool UseIMUFilter() const { return use_imu_filter_; }

    void SetGravityTransport(bool active) { transport_ = active; }
    NavState Output(const NavState& s) const { return transport_ ? gravity_.Output(s) : s; }

    Vec3d TurningDisplacement() const { return displacement_; }
    double LastBridgedGap() const { return last_bridge_; }

    // A gap can end at an isolated sample, then resume across a second gap.
    // Keep one local measurement at the most recent LiDAR correction, rather
    // than trusting isolated gyro endpoints. Never inject an absolute heading.
    void SaveOrientation(const NavState& corrected) {
        if (transport_) {
            SO3 measured;
            const bool supported = last_imu_ && gap_rotation_.Confirmed(last_imu_->timestamp) &&
                                   corrected.timestamp_ - last_imu_->timestamp <= .025 &&
                                   MeasuredOrientation(corrected, measured);
            const bool recovery = coast_end_ > 0. && corrected.timestamp_ - coast_end_ <= .6;
            gravity_.Correct(corrected, supported ? &measured : nullptr, recovery);
        }
        const double dt = corrected.timestamp_ - last_fix_time_;
        have_rate_ = last_fix_time_ > 0 && dt >= .04 && dt <= .36;
        if (have_rate_) {
            scan_rate_ = (last_fix_.inverse() * corrected.rot_).log() / dt;
            have_rate_ = scan_rate_.allFinite() && scan_rate_.norm() < 5.;
        }
        // Keep the latest measured velocity in a body frame. Regular
        // position increments smooth out IMU velocity noise. Across a long
        // outage there is no observation of the terminal speed.
        if (last_fix_time_ > 0 && dt >= .04 && dt <= .36) {
            const SO3 mid = last_fix_ * SO3::exp(.5 * (last_fix_.inverse() * corrected.rot_).log());
            const Vec3d v = mid.inverse() * (corrected.pos_ - last_position_) / dt;
            if (v.allFinite() && v.norm() < 6.) body_speed_ += .28 * (v - body_speed_);
        }
        displacement_.setZero();
        last_position_ = corrected.pos_;
        last_fix_ = corrected.rot_;
        last_fix_time_ = corrected.timestamp_;
        anchor_time_ = MeasuredOrientation(corrected, anchor_) ? corrected.timestamp_ : -1.;
    }
    SO3 RotationSeed(const NavState& corrected, const NavState& prediction) const {
        SO3 now;
        if (anchor_time_ != corrected.timestamp_ || !MeasuredOrientation(prediction, now)) return prediction.rot_;
        const SO3 candidate = corrected.rot_ * anchor_.inverse() * now;
        const double diff = (prediction.rot_.inverse() * candidate).log().norm();
        // This only initializes registration. Held-out geometry must
        // independently improve over the original predicted pose.
        return diff > 0.02 && diff < 1.0 ? candidate : prediction.rot_;
    }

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

    PointCloudType::Ptr cur_pcl_un_ = nullptr;
    lightning::IMUPtr last_imu_ = nullptr;
    std::deque<lightning::IMUPtr> imu_queue_;

    ScanMotion motion_;
    GravityTransport gravity_;
    SweepRotation sweeps_;
    bool transport_ = false;
    GapRotation gap_rotation_;
    double anchor_time_ = -1.;
    SO3 anchor_;
    SO3 last_fix_;
    double last_fix_time_ = -1.;
    Vec3d last_position_ = Vec3d::Zero();
    Vec3d displacement_ = Vec3d::Zero();
    Vec3d body_speed_ = Vec3d::Zero();
    Vec3d scan_rate_ = Vec3d::Zero();
    bool have_rate_ = false;
    bool MeasuredOrientation(const NavState& s, SO3& value) const {
        if (use_imu_filter_ || !last_imu_ || !gap_rotation_.Recent(s.timestamp_)) return false;
        const IMU& m = *last_imu_;
        const double dt = s.timestamp_ - m.timestamp;
        if (!(dt >= 0 && dt <= 0.05) || !m.attitude.coeffs().allFinite() ||
            std::abs(m.attitude.squaredNorm() - 1) > 0.02) return false;
        value = SO3(m.attitude.normalized()) * SO3::exp((m.angular_velocity - s.bg_) * dt);
        return true;
    }
    double last_bridge_ = -1;
    double coast_end_ = -1.;
    Mat3d R_lidar_imu_ = Mat3d ::Identity();
    Vec3d t_lidar_mu_ = Vec3d ::Zero();
    Vec3d mean_acc_ = Vec3d::Zero();
    Vec3d mean_gyr_ = Vec3d::Zero();
    int init_iter_num_ = 1;
    bool b_first_frame_ = true;
    bool imu_need_init_ = true;

    bool use_imu_filter_ = true;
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


    imu_need_init_ = true;
    init_iter_num_ = 1;
    imu_queue_.clear();
    motion_ = ScanMotion{};
    gravity_ = GravityTransport{};
    sweeps_ = SweepRotation{};
    gap_rotation_ = {};
    anchor_time_ = last_fix_time_ = -1.;
    have_rate_ = false;
    last_bridge_ = -1;
    coast_end_ = -1.;
    body_speed_.setZero();
    displacement_.setZero();
    filter_ = IMUFilter{};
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
     ** 2. normalize the acceleration measurenments to unit gravity_ **/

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

    last_imu_ = meas.imu_.back();
}

inline void ImuProcess::UndistortPcl(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &pcl_out) {
    const double end = meas.lidar_end_time_;
    double cursor = kf_state.GetX().timestamp_;
    const double interval = end - cursor;
    if (!std::isfinite(end) || end <= cursor || (!meas.imu_.empty() && meas.imu_.back()->timestamp > end)) {
        LOG(WARNING) << "Reject inconsistent scan interval";
        return;
    }
    motion_.Start(cursor, kf_state.GetX().GetPose());
    Q_.block<3, 3>(0, 0).diagonal() = cov_gyr_;
    Q_.block<3, 3>(3, 3).diagonal() = cov_acc_;
    Q_.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_;
    Q_.block<3, 3>(9, 9).diagonal() = cov_bias_acc_;
    const double scale = G_m_s2 / mean_acc_.norm();
    const bool cv = kf_state.ConstantVelocity();
    if (transport_) sweeps_.Push(*meas.scan_, meas.lidar_begin_time_, end, kf_state.GetX());
    bool missing_tail = false;
    auto advance = [&](double target, const Vec3d& gyro, const Vec3d& acc, bool gap) {
        if (target <= cursor) return;
        // Avoid integrating a stale accelerometer over missing data. Preserve
        // 3-D velocity, use the endpoint gyro estimate, and resume at the tail.
        if (gap) {
            LOG(WARNING) << "IMU gap, coasting for " << target - cursor << " s";
            kf_state.SetConstantVelocity(true);
        }
        const Vec3d rate = gyro - kf_state.GetX().bg_;
        const double dt = target - cursor;
        if (transport_) gravity_.Advance(dt, gyro, acc, gap);
        // In addition to the filter's constant world velocity during
        // missing acceleration, form a body-motion hypothesis by integrating
        // the observed turns between corrections, including intermediate
        // bursts. This never modifies the ESKF prediction.
        if (!cv && !use_imu_filter_ && last_fix_time_ > 0 && target - last_fix_time_ <= 8.5) {
            const SO3 r = kf_state.GetX().rot_;
            if (gap) {
                for (int j = 0; j < 6; ++j) {
                    const auto mid = r * SO3::exp(rate * (dt * (j + .5) / 6.));
                    displacement_ += (dt / 6.) * (mid * body_speed_);
                }
            } else {
                displacement_ += dt * (r * body_speed_);
            }
        }
        // ESKF injects process noise proportional to dt squared. Preserve
        // velocity uncertainty without one large, poorly linearized step.
        const int steps = gap ? static_cast<int>(std::ceil(std::min(dt, 5.0) / 0.02)) : 1;
        for (int i = 0; i < steps; ++i) kf_state.Predict(dt / steps, Q_, gyro, acc);
        // Missing motion is more uncertain than a sequence of measured
        // samples. Integrate white acceleration uncertainty over the
        // whole unsupported interval, including position-velocity terms.
        if (transport_ && missing_tail) {
            constexpr double variance = .08;
            constexpr double turn = .0016;
            auto p = kf_state.GetP();
            for (int i = 0; i < 3; ++i) {
                p(i, i) += variance * dt * dt * dt / 3.;
                p(i, 12 + i) += variance * dt * dt / 2.;
                p(12 + i, i) += variance * dt * dt / 2.;
                p(12 + i, 12 + i) += variance * dt;
                p(3 + i, 3 + i) += turn * dt;
            }
            kf_state.ChangeP(p);
        }
        kf_state.SetTime(target);
        kf_state.SetConstantVelocity(cv);
        motion_.Append(target, kf_state.GetX().GetPose(), rate);
        cursor = target;
    };

    IMU head = *last_imu_;
    for (size_t j = 0; j < meas.imu_.size(); ++j) {
        const auto& raw = meas.imu_[j];
        if (raw->timestamp <= head.timestamp) continue;
        const bool gap = raw->timestamp - head.timestamp > 0.05;
        // A gap longer than a single admissible coasting step can also
        // straddle missing LiDAR frames. Test the first trusted return.
        if (raw->timestamp - head.timestamp > .16) coast_end_ = raw->timestamp;
        if (gap && use_imu_filter_) filter_ = IMUFilter{};
        const IMU tail = use_imu_filter_ ? filter_.Filter(*raw) : *raw;
        Vec3d gyro = 0.5 * (head.angular_velocity + tail.angular_velocity);
        const IMU* next = j + 1 < meas.imu_.size() ? meas.imu_[j + 1].get() : nullptr;
        if (gap && cursor - head.timestamp > 0.05) {
            // The intervening scans have already been tracked. A measured
            // rotation over the ENTIRE gap cannot be integrated a second time.
            gyro = tail.angular_velocity;
        } else if (!cv && !use_imu_filter_ && gap_rotation_.Observe(head, tail, kf_state.GetX().bg_, gyro, next)) {
            // The preceding scan may have ended a little past its last
            // sample. Subtract the part already integrated at that anchor.
            const double used = cursor - head.timestamp;
            const double left = tail.timestamp - cursor;
            if (used > 0 && left > 1e-6) {
                const Vec3d bias = kf_state.GetX().bg_;
                const SO3 full = SO3::exp((gyro - bias) * (tail.timestamp - head.timestamp));
                const SO3 consumed = SO3::exp((head.angular_velocity - bias) * used);
                gyro = (consumed.inverse() * full).log() / left + bias;
            }
            if (tail.timestamp - head.timestamp > 0.2) last_bridge_ = tail.timestamp;
            LOG(INFO) << "Bridged IMU gap with relative rotation";
        }
        advance(tail.timestamp, gyro,
                0.5 * scale * (head.linear_acceleration + tail.linear_acceleration), gap);
        head = tail;
    }
    last_imu_ = std::make_shared<IMU>(head);
    const double uncovered = end - head.timestamp;
    if (uncovered > 0.05) {
        // A fresh, contiguous LiDAR sweep can update the local map while
        // the IMU is silent. Use only short steps and recent measured motion.
        // Retain the last REAL IMU sample. No fabricated IMU enters a recording.
        if (cv || use_imu_filter_ || interval > .16 || !have_rate_ ||
            end - last_fix_time_ > .36 || uncovered > 6.) {
            LOG(WARNING) << "No inertial support at scan end, uncovered seconds: " << uncovered;
            return;
        }
        // Where a real sample falls inside the current interval, use
        // its fresher turn rate. Return to geometry once that sample ages.
        const Vec3d bias = kf_state.GetX().bg_;
        Vec3d gyro = uncovered <= .22 ? head.angular_velocity : scan_rate_ + bias;
        if (transport_ && meas.imu_.empty() && end - cursor > 1.e-9) {
            // A prediction without a gyro is not another angular measurement.
            // Integrate the decaying turn rate only over the outstanding time.
            const double time = end - cursor;
            const double age = std::max(0., uncovered - time);
            constexpr double tau = .12;
            const double measured = std::clamp(.04 - age, 0., time);
            const double first = std::max(0., age - .04);
            const double area = measured + tau * std::exp(-first / tau) * (-std::expm1((measured - time) / tau));
            gyro = bias + (head.angular_velocity - bias) * (area / time);
        }
        if (transport_ && meas.imu_.empty() && sweeps_.Estimate(kf_state.GetX(), end - cursor, gyro)) {
            LOG(INFO) << "Supported inter-sweep rotation at " << std::setprecision(17) << end;
        }
        LOG(INFO) << "LiDAR coasting, uncovered seconds: " << uncovered;
        // Do not classify a short, partially covered scan as a loss of
        // attitude. It can still be propagated from its own real samples.
        if (meas.imu_.empty()) coast_end_ = end;
        missing_tail = meas.imu_.empty();
        advance(end, gyro, Vec3d::Zero(), true);
    } else {
        advance(end, head.angular_velocity, scale * head.linear_acceleration, uncovered > 0.02);
    }
    pcl_out = meas.scan_;
    std::sort(pcl_out->points.begin(), pcl_out->points.end(),
              [](const PointType &a, const PointType &b) { return a.timestamp < b.timestamp; });
    const auto& x = kf_state.GetX();
    const auto lost = motion_.Deskew(*pcl_out, meas.lidar_begin_time_,
                                     SE3(x.offset_R_lidar_, x.offset_t_lidar_));
    if (lost) LOG(WARNING) << "Discarded unsupported deskew points: " << lost;
}

inline void ImuProcess::Process(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &scan) {
    scan.reset();  // Never return a previous (possibly keyframe-owned) cloud.
    if (!meas.scan_ || (meas.imu_.empty() && (imu_need_init_ || use_imu_filter_ || kf_state.ConstantVelocity()))) {
        LOG(WARNING) << "Missing cloud or IMU group";
        return;
    }

    if (imu_need_init_) {
        /// The very first lidar frame
        IMUInit(meas, kf_state, init_iter_num_);

        imu_need_init_ = true;

        last_imu_ = meas.imu_.back();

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
