#pragma once

#ifndef FASTER_LIO_IMU_PROCESSING_H
#define FASTER_LIO_IMU_PROCESSING_H

#include <glog/logging.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <iostream>
#include <limits>
#include <vector>

#include "common/eigen_types.h"
#include "common/measure_group.h"
#include "common/point_def.h"
#include "core/lio/eskf.hpp"
#include "core/lio/imu_filter.h"
#include "core/lio/gap_motion.hpp"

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

    void Process(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &scan, CloudPtr *proposal = nullptr);
    double AccScale() const { return S2::length_ / mean_acc_.norm(); }
    double MissingTime() const { return missing_time_; }
    double GapProgress(double stamp, double missing) const {
        if (!(missing > 0.)) return 1.;
        double after = 0;
        for (size_t i = history_.size(); i > 1 && history_[i - 1].time > stamp; --i) {
            const auto &k = history_[i - 1];
            if (k.unobserved) after += k.time - std::max(stamp, history_[i - 2].time);
        }
        return std::clamp(1. - after / missing, 0., 1.);
    }
    // Model a common registration error and an uncertain fraction of the
    // extrapolated turn. As the latter grows, constrain the sweep's start
    // more tightly and let the range observations estimate the rate.
    Vec3d PredictedTurn(double missing) const { return coast_rate_ * missing; }
    double AnchorWeight(double missing) const {
        const double turn = coast_rate_.norm() * missing;
        constexpr double pose_sigma = .02;
        const double relative = .3 * turn / pose_sigma;
        return 1. / (2. + relative * relative);
    }
    double CorrectionWeight(double stamp, double missing) const {
        const double a = GapProgress(stamp, missing);
        return a + (1. - a) * AnchorWeight(missing);
    }
    template <class Motion, class Weight>
    void CorrectKnots(const Motion &correction, const Weight &weight) {
        for (auto &k : history_) k.pose = correction.Correct(k.pose, weight(k.time));
    }
    // A short motion prior, never interpreted as an IMU observation.
    void SetMotionPrior(const Vec3d &rate, double missing = 0.) {
        // A finite difference of two scan poses includes both registration
        // errors. Instantaneously recycling it as a gyro can double a weak
        // update on the next view. Average only during interrupted motion.
        if (missing <= 0.) {
            coast_rate_ = rate;
            return;
        }
        const double gain = -std::expm1(-missing / .15);
        coast_rate_ += gain * (rate - coast_rate_);
    }
    static constexpr double max_sample_gap_ = 0.04;

    bool IsIMUInited() const { return imu_need_init_ == false; }
    void SetUseIMUFilter(bool enabled) { use_imu_filter_ = enabled; }
    bool UseIMUFilter() const { return use_imu_filter_; }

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

    void Coast(ESKF &kf, double end);
    struct Knot {
        double time;
        SE3 pose;
        bool unobserved = false;
    };
    std::deque<Knot> history_;
    double missing_time_ = 0;
    Vec3d coast_rate_ = Vec3d::Zero();
    lightning::IMUPtr last_imu_ = nullptr;

    Mat3d R_lidar_imu_ = Mat3d ::Identity();
    Vec3d t_lidar_mu_ = Vec3d ::Zero();
    Vec3d mean_acc_ = Vec3d::Zero();
    Vec3d mean_gyr_ = Vec3d::Zero();

    int init_iter_num_ = 1;
    bool b_first_frame_ = true;
    bool imu_need_init_ = true;

    bool use_imu_filter_ = true;
};

inline ImuProcess::ImuProcess() : b_first_frame_(true), imu_need_init_(true) {
    init_iter_num_ = 1;
    Q_.setZero();
    Q_.diagonal() << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5;
    cov_acc_scale_ = cov_acc_ = Vec3d(0.1, 0.1, 0.1);
    cov_gyr_scale_ = cov_gyr_ = Vec3d(0.1, 0.1, 0.1);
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
    b_first_frame_ = true;
    history_.clear();
    coast_rate_.setZero();
    missing_time_ = 0;

    imu_need_init_ = true;
    init_iter_num_ = 1;

    last_imu_.reset(new lightning::IMU());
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

        const Vec3d accel_delta = cur_acc - mean_acc_;
        mean_acc_ += accel_delta / N;
        mean_gyr_ += (cur_gyr - mean_gyr_) / N;

        cov_acc_ =
            cov_acc_ * (N - 1.0) / N + accel_delta.cwiseProduct(cur_acc - mean_acc_) / N;
        cov_gyr_ =
            cov_gyr_ * (N - 1.0) / N + (cur_gyr - mean_gyr_).cwiseProduct(cur_gyr - mean_gyr_) * (N - 1.0) / (N * N);

        N++;
    }

    if (!std::isfinite(mean_acc_.norm()) || mean_acc_.norm() < 1e-3) {
        LOG(WARNING) << "Cannot initialize gravity from zero acceleration";
        Reset();
        return;
    }
    auto init_state = kf_state.GetX();
    init_state.timestamp_ = meas.imu_.back()->timestamp;
    init_state.grav_ = S2(-mean_acc_ / mean_acc_.norm() * G_m_s2);
    constexpr double bias_var = 1.e-4;
    const double u = std::max(0., (mean_gyr_.norm() / std::sqrt(bias_var) - 1.) / 2.);
    const double u2 = u * u;
    init_state.bg_ = mean_gyr_ / (1. + u2 * u2);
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
    // Increase directional uncertainty only for a moving inertial start.
    // Weight follows the same continuous evidence as the gyro hypothesis.
    if (!kf_state.ConstantVelocity() && u2 > 0.) {
        const double motion = 1. - 1. / (1. + u2 * u2);
        const double variance = cov_acc_.sum() / (3. * mean_acc_.squaredNorm());
        const double inflation = std::clamp(variance, 1.e-5, .25) - 1.e-5;
        init_P(21, 21) = init_P(22, 22) = 1.e-5 + motion * inflation;
    }
    kf_state.ChangeP(init_P);

    last_imu_ = meas.imu_.back();
}

inline void ImuProcess::Coast(ESKF &kf, double end) {
    // No fictitious IMU sample. Propagate the velocity prior for a bounded
    // interval and marginalize unknown acceleration and angular rate. These
    // poses are proposals only; they cannot be used for mapping unverified.
    auto x = kf.GetX();
    const double dt = end - x.timestamp_;
    if (dt <= 0) return;
    const double span = std::min(dt, 2.0);
    // Preserve the observed body turn for short gaps. Extrapolation beyond
    // that is ambiguous and requires an independent scan-to-submap hypothesis.
    const double horizon = std::min(span, 0.65);
    const Vec3d prior = coast_rate_ * horizon;
    x.pos_ += span * x.vel_;
    x.rot_ = x.rot_ * SO3::exp(prior);
    x.timestamp_ = end;
    ESKF::CovType F = ESKF::CovType::Identity();
    F.block<3, 3>(0, 12) = Mat3d::Identity() * span;
    F.block<3, 3>(3, 3) = SO3::exp(-prior).matrix();
    ESKF::CovType P = F * kf.GetP() * F.transpose();
    const double var = 2.25 * span;
    P.block<3, 3>(0, 0).diagonal().array() += var * span * span / 3.0;
    P.block<3, 3>(0, 12).diagonal().array() += var * span / 2.0;
    P.block<3, 3>(12, 0).diagonal().array() += var * span / 2.0;
    P.block<3, 3>(12, 12).diagonal().array() += var;
    // A short extrapolation has a rate error plus uncertain angular
    // acceleration. Carry uncertainty in angular displacement, in radians.
    const double turn_var = span * span * (.04 + 16. * span * span + .09 * coast_rate_.squaredNorm());
    P.block<3, 3>(3, 3).diagonal().array() += std::min(.25 * span, turn_var);
    kf.ChangeX(x);
    kf.ChangeP(P);
    missing_time_ += dt;
    if (dt > max_sample_gap_) {
        LOG(WARNING) << "get abnormal dt: " << std::fixed << std::setprecision(9) << dt;
    } else {
        LOG(INFO) << "Uncovered IMU tail: " << dt;
    }
}

inline void ImuProcess::UndistortPcl(const MeasureGroup &meas, ESKF &kf, CloudPtr &output) {
    const double begin = meas.lidar_begin_time_;
    const double end = meas.lidar_end_time_;
    const auto &initial = kf.GetX();
    // Keep a short trajectory for delayed returns in overlapping dual-LiDAR
    // messages. Express old knots in the frame of the latest LiDAR correction.
    if (!history_.empty() && history_.back().time == initial.timestamp_) {
        const auto correction = initial.GetPose() * history_.back().pose.inverse();
        for (auto &k : history_) k.pose = correction * k.pose;
    } else {
        history_.clear();
        history_.push_back({initial.timestamp_, initial.GetPose()});
    }
    while (history_.size() > 1 && history_[1].time < initial.timestamp_ - 0.35) history_.pop_front();

    Q_.block<3, 3>(0, 0).diagonal() = cov_gyr_;
    Q_.block<3, 3>(3, 3).diagonal() = cov_acc_;
    Q_.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_;
    Q_.block<3, 3>(9, 9).diagonal() = cov_bias_acc_;

    const auto advance = [&](double to, const IMU &a, const IMU &b) {
        const double from = kf.GetX().timestamp_;
        if (to <= from) return;
        const double interval = b.timestamp - a.timestamp;
        const bool missing = interval > max_sample_gap_ || to - a.timestamp > max_sample_gap_ || to - from > max_sample_gap_;
        if (missing) {
            Coast(kf, to);
        } else {
            // Integrate only the overlap with [filter_time, scan_end]. The last
            // partial interval may be shorter than one IMU sampling period.
            const double alpha =
                interval > 0 ? std::clamp(((from - a.timestamp) + (to - a.timestamp)) / (2 * interval), 0.0, 1.0) : 0.0;
            const Vec3d w = a.angular_velocity + alpha * (b.angular_velocity - a.angular_velocity);
            const Vec3d acc = a.linear_acceleration + alpha * (b.linear_acceleration - a.linear_acceleration);
            kf.Predict(to - from, Q_, w, acc * AccScale());
            kf.SetTime(to);
        }
        history_.push_back({to, kf.GetX().GetPose(), missing});
    };
    IMU head = *last_imu_;
    for (size_t i = 0; i < meas.imu_.size(); ++i) {
        const auto &raw = *meas.imu_[i];
        if (raw.timestamp <= head.timestamp) continue;
        const IMU tail =
            use_imu_filter_ && i + 1 < meas.imu_.size() ? IMUFilter::Filter(head, raw, *meas.imu_[i + 1]) : raw;
        advance(std::min(tail.timestamp, end), head, tail);
        if (tail.timestamp > end) break;
        head = tail;
    }
    advance(end, head, head);
    last_imu_ = std::make_shared<IMU>(head);

    // Relate measured LiDAR poses directly. SO3::exp takes the full rotation
    // vector, unlike the helper that accepts a quaternion half-angle. This also
    // accounts for a nonzero lever arm during a pure rotation.
    const auto &state = kf.GetX();
    const SE3 extrinsic(state.offset_R_lidar_, state.offset_t_lidar_);
    const SE3 inv_end = (state.GetPose() * extrinsic).inverse();
    auto &pts = meas.scan_->points;
    const auto earlier = [](const PointType &a, const PointType &b) { return a.timestamp < b.timestamp; };
    // Keep simultaneous returns in acquisition order. A cloud containing
    // consecutive heads should give the same timed sample and validation
    // split as one formed by stably interleaving their firings.
    const auto split = std::is_sorted_until(pts.begin(), pts.end(), earlier);
    if (split != pts.end()) {
        if (std::is_sorted(split, pts.end(), earlier))
            std::inplace_merge(pts.begin(), split, pts.end(), earlier);
        else
            std::stable_sort(pts.begin(), pts.end(), earlier);
    }
    size_t j = 1, written = 0;
    Vec3d rotation = Vec3d::Zero();
    size_t last_j = 0;
    for (auto &p : pts) {
        const double time = begin + p.timestamp * 1e-3;
        if (time < history_.front().time - 1e-6 || time > end + 1e-6) continue;
        while (j + 1 < history_.size() && history_[j].time < time) ++j;
        const auto &left = history_[j - 1];
        const auto &right = history_[j];
        if (j != last_j) {
            rotation = (left.pose.so3().inverse() * right.pose.so3()).log();
            last_j = j;
        }
        const double u = std::clamp((time - left.time) / (right.time - left.time), 0.0, 1.0);
        const Vec3d point = extrinsic * p.getVector3fMap().cast<double>().eval();
        const Vec3d world = left.pose.so3() * (SO3::exp(u * rotation) * point) + left.pose.translation() +
                            u * (right.pose.translation() - left.pose.translation());
        p.getVector3fMap() = (inv_end * world).cast<float>();
        pts[written++] = p;
    }
    if (written != pts.size()) {
        LOG(WARNING) << "Point times outside available motion history: " << pts.size() - written;
        meas.scan_->resize(written);
    }
    if (written) output = meas.scan_;
}

inline void ImuProcess::Process(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &scan, CloudPtr *proposal) {
    scan.reset();
    if (proposal) proposal->reset();
    missing_time_ = 0;
    if (!meas.scan_ || meas.scan_->empty() || (meas.imu_.empty() && (!proposal || imu_need_init_))) return;
    if (!std::isfinite(meas.lidar_begin_time_) || !std::isfinite(meas.lidar_end_time_) ||
        meas.lidar_end_time_ < meas.lidar_begin_time_ ||
        (!imu_need_init_ && meas.lidar_end_time_ <= kf_state.GetX().timestamp_)) {
        LOG(WARNING) << "Invalid or non-advancing scan interval";
        return;
    }
    double previous = -std::numeric_limits<double>::infinity();
    for (const auto &imu : meas.imu_) {
        if (!imu || !std::isfinite(imu->timestamp) || !imu->angular_velocity.allFinite() ||
            !imu->linear_acceleration.allFinite() || imu->timestamp < previous) {
            LOG(WARNING) << "Invalid or unordered IMU packet";
            return;
        }
        previous = imu->timestamp;
    }
    for (const auto &p : meas.scan_->points) {
        if (!std::isfinite(p.timestamp) || !p.getVector3fMap().allFinite()) {
            LOG(WARNING) << "Nonfinite scan sample";
            return;
        }
    }
    if (imu_need_init_) {
        IMUInit(meas, kf_state, init_iter_num_);
        if (init_iter_num_ > max_init_count_) {
            imu_need_init_ = false;
            cov_acc_ = cov_acc_scale_;
            cov_gyr_ = cov_gyr_scale_;
            LOG(INFO) << "imu init done, bg: " << kf_state.GetX().bg_.transpose()
                      << ", ba: " << kf_state.GetX().ba_.transpose();
        } else {
            LOG(INFO) << "waiting for imu init ... " << init_iter_num_;
        }
        return;
    }
    CloudPtr cloud;
    Timer::Evaluate([&]() { UndistortPcl(meas, kf_state, cloud); }, "Undistort Pcl");
    if (missing_time_ == 0) scan = cloud;
    else if (proposal)
        *proposal = cloud;
}
}  // namespace lightning

#endif
