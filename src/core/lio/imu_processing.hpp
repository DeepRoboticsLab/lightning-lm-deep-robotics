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

    bool IsIMUInited() const { return imu_need_init_ == false; }
    void SetUseIMUFilter(bool enabled) { use_imu_filter_ = enabled; }
    bool UseIMUFilter() const { return use_imu_filter_; }

    double GetMeanAccNorm() const { return mean_acc_.norm(); }
    bool HasValidMeanAcc() const { return last_healthy_imu_cnt_ > 0; }
    int GetLastHealthyImuCount() const { return last_healthy_imu_cnt_; }
    Vec3d GetLastMeanAccBody() const { return last_mean_acc_body_; }
    double GetLastMeanGyroNorm() const { return last_mean_gyro_norm_; }
    double GetLastMaxImuGap() const { return last_max_imu_gap_; }
    bool HasInternalImuGap() const { return last_scan_internal_imu_gap_; }
    bool HadImuShock() const { return last_scan_had_shock_; }
    Vec3d GetInitGyrBias() const { return mean_gyr_; }
    bool HasStaticCalibratedGyro() const { return has_moved_since_init_ && pre_motion_static_scans_ >= 20; }
    void SetExternalOmega(const Vec3d &omega) { ext_omega_body_ = omega; }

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

    std::vector<Pose6D> imu_pose_;
    Mat3d R_lidar_imu_ = Mat3d ::Identity();
    Vec3d t_lidar_mu_ = Vec3d ::Zero();
    Vec3d mean_acc_ = Vec3d::Zero();
    Vec3d mean_gyr_ = Vec3d::Zero();
    Vec3d angvel_last_ = Vec3d ::Zero();
    Vec3d acc_s_last_ = Vec3d ::Zero();

    double last_lidar_end_time_ = 0;
    int init_iter_num_ = 1;
    bool b_first_frame_ = true;
    bool imu_need_init_ = true;

    bool use_imu_filter_ = true;
    IMUFilter filter_;

    Vec3d last_mean_acc_body_ = Vec3d::Zero();
    double last_mean_gyro_norm_ = 0.0;
    int last_healthy_imu_cnt_ = 0;
    double last_max_imu_gap_ = 0.0;
    bool last_scan_internal_imu_gap_ = false;
    bool last_scan_had_shock_ = false;
    int post_gap_imu_scans_ = 0;
    Vec3d ext_omega_body_ = Vec3d::Zero();
    bool has_moved_since_init_ = false;
    int pre_motion_static_scans_ = 0;
    std::deque<Vec3d> static_gyr_hist_;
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

    imu_need_init_ = true;
    init_iter_num_ = 1;
    imu_queue_.clear();
    imu_pose_.clear();
    last_imu_.reset(new lightning::IMU());
    cur_pcl_un_.reset(new PointCloudType());
    post_gap_imu_scans_ = 0;
    has_moved_since_init_ = false;
    pre_motion_static_scans_ = 0;
    static_gyr_hist_.clear();
    Q_.block<3, 3>(6, 6).diagonal().setConstant(1e-5);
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
    init_P(15, 15) = init_P(16, 16) = init_P(17, 17) = 1e-8;
    init_P(18, 18) = init_P(19, 19) = init_P(20, 20) = 1e-5;
    init_P(21, 21) = init_P(22, 22) = 0.00001;
    kf_state.ChangeP(init_P);

    last_imu_ = meas.imu_.back();
}

inline void ImuProcess::UndistortPcl(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &pcl_out) {
    last_mean_acc_body_.setZero();
    last_mean_gyro_norm_ = 0.0;
    last_healthy_imu_cnt_ = 0;
    last_max_imu_gap_ = 0.0;
    last_scan_internal_imu_gap_ = false;
    last_scan_had_shock_ = false;

    /*** add the imu_ of the last frame-tail to the of current frame-head ***/
    std::vector<IMU> v_imu;
    v_imu.reserve(meas.imu_.size() + 1);
    if (last_imu_ != nullptr) {
        v_imu.push_back(*last_imu_);
    }
    if (use_imu_filter_) {
        for (const auto &imu : meas.imu_) {
            v_imu.push_back(filter_.Filter(*imu));
        }
    } else {
        for (const auto &imu : meas.imu_) {
            v_imu.push_back(*imu);
        }
    }
    if (v_imu.size() < 2) {
        pcl_out = meas.scan_;
        return;
    }

    const double imu_end_time = v_imu.back().timestamp;

    const double &pcl_beg_time = meas.lidar_begin_time_;
    const double &pcl_end_time = meas.lidar_end_time_;

    /*** Initialize IMU pose ***/
    auto imu_state = kf_state.GetX();
    imu_pose_.clear();
    const double init_offs = (last_lidar_end_time_ > 0.0 && last_lidar_end_time_ < pcl_beg_time)
                                 ? (last_lidar_end_time_ - pcl_beg_time)
                                 : 0.0;
    imu_pose_.emplace_back(std::max(-0.5, init_offs), acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_,
                           imu_state.rot_.matrix());

    /*** forward propagation at each imu_ point ***/
    Vec3d angvel_avr, acc_avr, acc_imu, vel_imu, pos_imu;
    Mat3d R_imu;

    double dt = 0;
    Vec3d acc = Vec3d::Zero();
    Vec3d gyro = Vec3d::Zero();

    for (auto it_imu = v_imu.begin(); it_imu < (v_imu.end() - 1); it_imu++) {
        const auto &head = *(it_imu);
        const auto &tail = *(it_imu + 1);

        if (tail.timestamp < last_lidar_end_time_) {
            continue;
        }

        angvel_avr = .5 * (head.angular_velocity + tail.angular_velocity);
        acc_avr = .5 * (head.linear_acceleration + tail.linear_acceleration);

        acc_avr = acc_avr * G_m_s2 / mean_acc_.norm();  // - state_inout.ba;

        if (head.timestamp < last_lidar_end_time_) {
            dt = tail.timestamp - last_lidar_end_time_;
        } else {
            dt = tail.timestamp - head.timestamp;
        }

        acc = acc_avr;
        gyro = angvel_avr;

        if (dt > 0.1) {
            LOG(WARNING) << "get abnormal dt: " << dt;
            last_max_imu_gap_ = std::max(last_max_imu_gap_, dt);
            post_gap_imu_scans_ = 8;
            if (tail.timestamp > pcl_beg_time && head.timestamp < pcl_end_time && dt > 0.25) {
                last_scan_internal_imu_gap_ = true;
            }
            auto st = kf_state.GetX();
            auto cov = kf_state.GetP();
            const double cov_dt = std::min(dt, 2.0);
            if (dt <= 1.0) {
                const double dt_eff = (1.0 - std::exp(-dt * 1.25)) / 1.25;
                st.pos_ += st.vel_ * dt_eff;
                Vec3d omega_eff = Vec3d::Zero();
                double rot_dt = dt_eff;
                if (dt <= 0.50) {
                    const Vec3d w_gyro = angvel_avr - st.bg_;
                    if (w_gyro.norm() < 2.5) {
                        omega_eff = Vec3d(0.40 * w_gyro.x(), 0.40 * w_gyro.y(), w_gyro.z());
                        rot_dt = (dt <= 0.25) ? dt : (0.25 + 0.85 * (dt - 0.25));
                    }
                }
                if (omega_eff.norm() <= 1e-4) {
                    omega_eff = Vec3d(0.25 * ext_omega_body_.x(), 0.25 * ext_omega_body_.y(), ext_omega_body_.z());
                    rot_dt = dt_eff;
                }
                const double w_norm = omega_eff.norm();
                if (w_norm > 1e-4 && w_norm < 2.5) {
                    st.rot_ = st.rot_ * SO3::exp(omega_eff * rot_dt);
                }
                st.vel_ *= std::exp(-dt * 1.25);
                cov.block<3, 3>(0, 0).diagonal().array() += 0.35 * cov_dt;
                cov.block<3, 3>(3, 3).diagonal().array() += 0.03 * cov_dt;
                cov.block<3, 3>(12, 12).diagonal().array() += 0.50 * cov_dt;
            } else {
                st.vel_ *= std::exp(-dt * 2.0);
                angvel_last_.setZero();
                acc_s_last_.setZero();
                cov.block<3, 3>(0, 0).diagonal().array() += 0.50 * cov_dt;
                cov.block<3, 3>(3, 3).diagonal().array() += 0.05 * cov_dt;
                cov.block<3, 3>(12, 12).diagonal().array() += 0.50 * cov_dt;
            }
            st.timestamp_ = tail.timestamp;
            for (int b : {15, 18}) {
                const Vec3d diag_b = cov.block<3, 3>(b, b).diagonal();
                cov.middleRows<3>(b).setZero();
                cov.middleCols<3>(b).setZero();
                cov.block<3, 3>(b, b).diagonal() = diag_b;
            }
            kf_state.ChangeX(st);
            kf_state.ChangeP(cov);
            if (tail.timestamp <= pcl_beg_time) {
                imu_pose_.clear();
                imu_pose_.emplace_back(std::max(-0.5, tail.timestamp - pcl_beg_time), acc_s_last_, angvel_last_,
                                       st.vel_, st.pos_, st.rot_.matrix());
            }
            continue;
        }

        if (post_gap_imu_scans_ > 0) {
            Q_.block<3, 3>(0, 0).diagonal() = Vec3d(cov_gyr_[0], cov_gyr_[1], cov_gyr_[2] * 0.10);
            Q_.block<3, 3>(3, 3).diagonal() = cov_acc_;
            Q_.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_ * 0.01;
            Q_.block<3, 3>(9, 9).diagonal() = cov_bias_acc_ * 0.001;
        } else {
            if (pre_motion_static_scans_ >= 20) {
                Q_.block<3, 3>(0, 0).diagonal() = Vec3d(cov_gyr_[0] * 0.00015, cov_gyr_[1] * 0.00015, cov_gyr_[2] * 0.00005);
                Q_.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_ * 5e-7;
            } else {
                Q_.block<3, 3>(0, 0).diagonal() = Vec3d(cov_gyr_[0] * 0.0004, cov_gyr_[1] * 0.0004, cov_gyr_[2] * 0.0002);
                Q_.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_ * 2e-6;
            }
            Q_.block<3, 3>(3, 3).diagonal() = cov_acc_;
            Q_.block<3, 3>(9, 9).diagonal() = cov_bias_acc_ * 0.001;
        }
        kf_state.Predict(dt, Q_, gyro, acc);

        /* save the poses at each IMU measurements */
        imu_state = kf_state.GetX();
        angvel_last_ = angvel_avr - imu_state.bg_;
        last_mean_acc_body_ += acc_avr;
        last_mean_gyro_norm_ += angvel_last_.norm();
        last_healthy_imu_cnt_++;
        acc_s_last_ = imu_state.rot_ * (acc_avr - imu_state.ba_);
        for (int i = 0; i < 3; i++) {
            acc_s_last_[i] += imu_state.grav_[i];
        }
        if (kf_state.ConstantVelocity()) {
            // Deskew with the same translational model used by prediction.
            acc_s_last_.setZero();
        }

        double offs_t = tail.timestamp - pcl_beg_time;
        imu_pose_.emplace_back(
            Pose6D(offs_t, acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_, imu_state.rot_.matrix()));
    }

    if (last_healthy_imu_cnt_ > 0) {
        last_mean_acc_body_ /= static_cast<double>(last_healthy_imu_cnt_);
        last_mean_gyro_norm_ /= static_cast<double>(last_healthy_imu_cnt_);
        if (last_max_imu_gap_ <= 0.1 && post_gap_imu_scans_ > 0) {
            post_gap_imu_scans_--;
        }
    }

    /*** calculated the pos and attitude prediction at the frame-end ***/
    if (pcl_end_time > imu_end_time) {
        dt = pcl_end_time - imu_end_time;
        kf_state.Predict(dt, Q_, gyro, acc);
    }

    imu_state = kf_state.GetX();
    last_imu_ = std::make_shared<IMU>(v_imu.back());
    last_lidar_end_time_ = pcl_end_time;

    /*** sort point clouds by offset time ***/
    pcl_out = meas.scan_;
    std::sort(pcl_out->points.begin(), pcl_out->points.end(),
              [](const PointType &p1, const PointType &p2) { return p1.timestamp < p2.timestamp; });

    /*** undistort each lidar point (backward propagation) ***/
    if (pcl_out->empty()) {
        return;
    }
    if (last_scan_internal_imu_gap_ || imu_pose_.size() < 2) {
        return;
    }

    auto it_pcl = pcl_out->points.end() - 1;
    bool reached_begin = false;
    for (auto it_kp = imu_pose_.end() - 1; it_kp != imu_pose_.begin() && !reached_begin; it_kp--) {
        auto head = it_kp - 1;
        auto tail = it_kp;
        R_imu = (head->rot);
        vel_imu = (head->vel);
        pos_imu = (head->pos);
        acc_imu = (tail->acc);
        angvel_avr = (tail->gyr);

        for (; it_pcl->timestamp / double(1000) > head->offset_time; it_pcl--) {
            dt = it_pcl->timestamp / double(1000) - head->offset_time;

            /* Transform to the 'end' frame, using SO3::exp (full rotation angle, not half-angle math::exp) */
            Mat3d R_i(R_imu * SO3::exp(angvel_avr * dt).matrix());

            Vec3d P_i(it_pcl->x, it_pcl->y, it_pcl->z);
            Vec3d T_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - imu_state.pos_);
            Vec3d p_compensate = imu_state.offset_R_lidar_.inverse() *
                                 (imu_state.rot_.inverse() *
                                      (R_i * (imu_state.offset_R_lidar_ * P_i + imu_state.offset_t_lidar_) + T_ei) -
                                  imu_state.offset_t_lidar_);  // not accurate!

            // save Undistorted points and their rotation
            it_pcl->x = p_compensate(0);
            it_pcl->y = p_compensate(1);
            it_pcl->z = p_compensate(2);

            if (it_pcl == pcl_out->points.begin()) {
                reached_begin = true;
                break;
            }
        }
    }
}

inline void ImuProcess::Process(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &scan) {
    if (meas.imu_.empty()) {
        if (imu_need_init_) {
            return;
        }
        last_mean_acc_body_.setZero();
        last_mean_gyro_norm_ = 0.0;
        last_healthy_imu_cnt_ = 0;
        last_scan_internal_imu_gap_ = true;
        last_scan_had_shock_ = false;
        post_gap_imu_scans_ = 8;
        const double dt_lidar =
            (last_lidar_end_time_ > 0.0) ? (meas.lidar_end_time_ - last_lidar_end_time_) : 0.1;
        last_max_imu_gap_ = std::max(0.0, dt_lidar);
        if (dt_lidar > 0.0 && dt_lidar < 2.0) {
            auto st = kf_state.GetX();
            auto cov = kf_state.GetP();
            const double dt_c = std::min(dt_lidar, 0.5);
            st.pos_ += st.vel_ * dt_c;
            Vec3d omega_eff(0.25 * ext_omega_body_.x(), 0.25 * ext_omega_body_.y(), ext_omega_body_.z());
            const double w_norm = omega_eff.norm();
            if (w_norm > 1e-4 && w_norm < 2.0) {
                st.rot_ = st.rot_ * SO3::exp(omega_eff * (dt_c * std::exp(-dt_lidar * 0.4)));
            }
            st.vel_ *= std::exp(-dt_lidar * 0.4);
            st.timestamp_ = meas.lidar_end_time_;
            cov.block<3, 3>(0, 0).diagonal().array() += 0.25 * dt_lidar;
            cov.block<3, 3>(3, 3).diagonal().array() += 0.08 * dt_lidar;
            cov.block<3, 3>(12, 12).diagonal().array() += 0.35 * dt_lidar;
            for (int b : {15, 18}) {
                const Vec3d diag_b = cov.block<3, 3>(b, b).diagonal();
                cov.middleRows<3>(b).setZero();
                cov.middleCols<3>(b).setZero();
                cov.block<3, 3>(b, b).diagonal() = diag_b;
            }
            kf_state.ChangeX(st);
            kf_state.ChangeP(cov);
        }
        last_lidar_end_time_ = meas.lidar_end_time_;
        scan = meas.scan_;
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
            LOG(INFO) << "imu init done, bg: " << imu_state.bg_.transpose()
                      << ", ba: " << imu_state.ba_.transpose();
        } else {
            LOG(INFO) << "waiting for imu init ... " << init_iter_num_;
        }

        return;
    }

    if (!has_moved_since_init_) {
        const auto st = kf_state.GetX();
        bool scan_static = (meas.imu_.size() >= 5 && st.pos_.norm() < 0.25);
        Vec3d g_mean = Vec3d::Zero();
        double g_max_std = 0.0;
        double a_std = 0.0;
        if (scan_static) {
            double a_sum = 0.0;
            for (const auto &im : meas.imu_) {
                g_mean += im->angular_velocity;
                a_sum += im->linear_acceleration.norm();
            }
            const double inv_n = 1.0 / static_cast<double>(meas.imu_.size());
            g_mean *= inv_n;
            const double a_mean = a_sum * inv_n;
            Vec3d g_var = Vec3d::Zero();
            double a_var = 0.0;
            for (const auto &im : meas.imu_) {
                const Vec3d dg = im->angular_velocity - g_mean;
                g_var += dg.cwiseProduct(dg);
                const double da = im->linear_acceleration.norm() - a_mean;
                a_var += da * da;
            }
            g_max_std = std::sqrt(g_var.maxCoeff() * inv_n);
            a_std = std::sqrt(a_var * inv_n);
            if (g_max_std > 0.012 || a_std > 0.10 || g_mean.norm() > 0.025) {
                scan_static = false;
            }
            if (scan_static) {
                pre_motion_static_scans_++;
                static_gyr_hist_.push_back(g_mean);
                while (static_gyr_hist_.size() > 40) {
                    static_gyr_hist_.pop_front();
                }
                Vec3d bg_est = Vec3d::Zero();
                for (const auto &g : static_gyr_hist_) bg_est += g;
                bg_est /= static_cast<double>(static_gyr_hist_.size());
                mean_gyr_ = bg_est;
                auto st_upd = kf_state.GetX();
                st_upd.bg_ = mean_gyr_;
                st_upd.vel_.setZero();
                kf_state.ChangeX(st_upd);
            }
        }
        if (!scan_static) {
            has_moved_since_init_ = true;
            if (static_gyr_hist_.size() >= 4) {
                static_gyr_hist_.pop_back();
            }
            if (pre_motion_static_scans_ >= 20 && !static_gyr_hist_.empty()) {
                Vec3d bg_est = Vec3d::Zero();
                for (const auto &g : static_gyr_hist_) bg_est += g;
                bg_est /= static_cast<double>(static_gyr_hist_.size());
                mean_gyr_ = bg_est;
                auto st_upd = kf_state.GetX();
                st_upd.bg_ = mean_gyr_;
                st_upd.vel_.setZero();
                kf_state.ChangeX(st_upd);
                auto cov_upd = kf_state.GetP();
                cov_upd.middleRows<3>(15).setZero();
                cov_upd.middleCols<3>(15).setZero();
                cov_upd.block<3, 3>(15, 15).diagonal().setConstant(1e-8);
                kf_state.ChangeP(cov_upd);
                LOG(INFO) << "pre-motion static calibration locked after " << pre_motion_static_scans_
                          << " scans (win=" << static_gyr_hist_.size() << ", g_std=" << g_max_std
                          << ", a_std=" << a_std << "), bg: " << mean_gyr_.transpose();
            } else {
                if (!static_gyr_hist_.empty()) {
                    Vec3d bg_est = Vec3d::Zero();
                    for (const auto &g : static_gyr_hist_) bg_est += g;
                    bg_est /= static_cast<double>(static_gyr_hist_.size());
                    mean_gyr_ = bg_est;
                    auto st_upd = kf_state.GetX();
                    st_upd.bg_ = mean_gyr_;
                    kf_state.ChangeX(st_upd);
                }
                LOG(INFO) << "pre-motion static calibration locked after " << pre_motion_static_scans_
                          << " scans (win=" << static_gyr_hist_.size() << ", g_std=" << g_max_std
                          << ", a_std=" << a_std << "), bg: " << mean_gyr_.transpose();
            }
        }
    }

    Timer::Evaluate([&, this]() { UndistortPcl(meas, kf_state, scan); }, "Undistort Pcl");
}
}  // namespace lightning

#endif
