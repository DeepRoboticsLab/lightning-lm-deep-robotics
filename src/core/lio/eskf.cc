//
// Created by xiang on 2022/2/15.
//

#include "core/lio/eskf.hpp"
#include "core/lio/normal_equations.hpp"

namespace lightning {

void ESKF::Predict(const double& dt, const ESKF::ProcessNoiseType& Q, const Vec3d& gyro, const Vec3d& acce) {
    Eigen::Matrix<double, 24, 1> f_ = x_.get_f(gyro, acce);  // 调用get_f 获取 速度 角速度 加速度
    Eigen::Matrix<double, 24, 23> f_x_ = x_.df_dx(acce);

    Eigen::Matrix<double, 24, 12> f_w_ = x_.df_dw();
    Eigen::Matrix<double, 23, process_noise_dim_> f_w_final;

    Mat3d acceleration_frame = x_.rot_.matrix();
    if (constant_velocity_) {
        // p_dot = v, R_dot = R * (gyro - bg)^, v_dot = 0.
        // Keep velocity process noise, but remove acceleration, bias and gravity
        // coupling from both the mean and its Jacobian. Position remains fully 3D.
        f_.segment<3>(12).setZero();
        f_x_.block<3, 23>(12, 0).setZero();
        // The unmodelled acceleration is a continuous process in CV mode.
        // Integrate it jointly into position and velocity below.
        f_w_.block<3, 3>(12, 3).setZero();
        f_w_.block<3, 3>(18, 9).setZero();
    } else {
        // Midpoint attitude for the interval-average specific force. Integrate
        // the corresponding position increment and linearize the same motion.
        const double half = 0.5 * dt;
        const Vec3d phi = f_.segment<3>(3) * half;
        const Mat3d R = x_.rot_.matrix();
        const Mat3d turn = SO3::exp(phi).matrix();
        const Vec3d a = turn * (acce - x_.ba_);
        const Mat3d Rmid = R * turn;
        const Mat3d slope = R * SO3::hat(a);
        f_.segment<3>(12) = R * a + x_.grav_.vec_;
        f_.segment<3>(0) += half * f_.segment<3>(12);
        f_x_.block<3, 3>(12, 3) = -slope;
        f_x_.block<3, 3>(12, 15) = half * slope * math::A_matrix(phi);
        f_x_.block<3, 3>(12, 18) = -Rmid;
        f_x_.block<3, 23>(0, 0) += half * f_x_.block<3, 23>(12, 0);
        f_w_.block<3, 3>(12, 0) = f_x_.block<3, 3>(12, 15);
        // Account for the integrated force disturbance once, below. Keep
        // the gyro and both bias random walks on their existing models.
        acceleration_frame = Rmid;
        f_w_.block<3, 3>(12, 3).setZero();
        f_w_.block<3, 12>(0, 0) = half * f_w_.block<3, 12>(12, 0);
    }

    NavState x_before = x_;
    x_.oplus(f_, dt);

    F_x1_ = CovType::Identity();

    // set f_x_final
    CovType f_x_final;  // 23x23
    for (auto st : x_.vect_states_) {
        int idx = st.idx_;
        int dim = st.dim_;
        int dof = st.dof_;

        for (int i = 0; i < 23; i++) {
            for (int j = 0; j < dof; j++) {
                f_x_final(idx + j, i) = f_x_(dim + j, i);
            }
        }

        for (int i = 0; i < process_noise_dim_; i++) {
            for (int j = 0; j < dof; j++) {
                f_w_final(idx + j, i) = f_w_(dim + j, i);
            }
        }
    }

    Mat3d res_temp_SO3;
    Vec3d seg_SO3;
    for (auto st : x_.SO3_states_) {
        int idx = st.idx_;
        int dim = st.dim_;
        for (int i = 0; i < 3; i++) {
            seg_SO3(i) = -1 * f_(dim + i) * dt;
        }

        F_x1_.block<3, 3>(idx, idx) = math::exp(seg_SO3, 0.5).matrix();

        res_temp_SO3 = math::A_matrix(seg_SO3);
        for (int i = 0; i < state_dim_; i++) {
            f_x_final.template block<3, 1>(idx, i) = res_temp_SO3 * (f_x_.block<3, 1>(dim, i));
        }

        for (int i = 0; i < process_noise_dim_; i++) {
            f_w_final.template block<3, 1>(idx, i) = res_temp_SO3 * (f_w_.block<3, 1>(dim, i));
        }
    }

    Eigen::Matrix<double, 2, 3> res_temp_S2;
    Vec3d seg_S2;
    for (auto st : x_.S2_states_) {
        int idx = st.idx_;
        int dim = st.dim_;
        for (int i = 0; i < 3; i++) {
            seg_S2(i) = f_(dim + i) * dt;
        }

        SO3 res = math::exp(seg_S2, 0.5f);

        Vec2d vec = Vec2d::Zero();
        Eigen::Matrix<double, 2, 3> Nx = x_.grav_.S2_Nx_yy();
        Eigen::Matrix<double, 3, 2> Mx = x_before.grav_.S2_Mx(vec);

        F_x1_.block<2, 2>(idx, idx) = Nx * res.matrix() * Mx;

        Eigen::Matrix<double, 3, 3> x_before_hat = x_before.grav_.S2_hat();
        res_temp_S2 = -Nx * res.matrix() * x_before_hat * math::A_matrix(seg_S2).transpose();

        for (int i = 0; i < state_dim_; i++) {
            f_x_final.block<2, 1>(idx, i) = res_temp_S2 * (f_x_.block<3, 1>(dim, i));
        }
        for (int i = 0; i < process_noise_dim_; i++) {
            f_w_final.block<2, 1>(idx, i) = res_temp_S2 * (f_w_.block<3, 1>(dim, i));
        }
    }

    F_x1_ += f_x_final * dt;
    P_ = (F_x1_)*P_ * (F_x1_).transpose() + (dt * f_w_final) * Q * (dt * f_w_final).transpose();
    if (dt > 0.) {
        // As in the velocity model, interpret the independent acceleration
        // block as a continuous disturbance intensity. Freeze the body axes
        // at the same midpoint as the deterministic specific force. Integrate
        // [tau I; I] Qv [tau I; I]^T over the prediction interval.
        const Mat3d Qv = acceleration_frame * Q.block<3, 3>(3, 3) * acceleration_frame.transpose();
        const Mat3d cross = (.5 * dt * dt) * Qv;
        P_.block<3, 3>(0, 0) += (dt * dt * dt / 3.) * Qv;
        P_.block<3, 3>(0, 12) += cross;
        P_.block<3, 3>(12, 0) += cross.transpose();
        P_.block<3, 3>(12, 12) += dt * Qv;
    }
}

/**
 * 原版的迭代过程中，收敛次数大于1才会结果，所以需要两次收敛。
 * 在未收敛时，实际上不会计算最近邻，也就回避了一次ObsModel的计算
 * 如果这边对每次迭代都计算最近邻的话，时间明显会变长一些，并不是非常合理。。
 *
 * @param obs
 * @param R
 */
bool ESKF::Update(ESKF::ObsType obs, const double& R, const SO3 *initial_rotation) {
    custom_obs_model_.valid_ = true;
    custom_obs_model_.converge_ = true;

    CovType P_propagated = P_;

    Eigen::Matrix<double, 23, 1> K_r;
    Eigen::Matrix<double, 23, 23> K_H;

    StateVecType dx_current = StateVecType::Zero();  // 本轮迭代的dx

    NavState start_x = x_;  // 迭代的起点
    // Optional scan-based linearization point. Innovations and rollback
    // still use the original propagated prior and its original covariance.
    if (initial_rotation) x_.rot_ = *initial_rotation;
    NavState last_x = x_;

    int converged_times = 0;
    double last_lidar_res = 0;

    double init_res = 0.0;
    iterations_ = 0;
    const auto reject = [&]() {
        x_ = start_x;
        P_ = P_propagated;
        return false;
    };
    using Match = CustomObservationModel::Match;
    bool have_strict_residual = false;
    for (int i = -1; i < maximum_iter_; i++) {
        custom_obs_model_.valid_ = true;
        // The existing budget includes iteration -1. Reserve one full strict
        // iteration, and do not mix proposal residuals with Anderson history.
        const bool eligible = i == -1 && maximum_iter_ > 0 && !use_aa_ && !initial_rotation &&
                              !constant_velocity_ && obs == ObsType::LIDAR;
        custom_obs_model_.match_ = eligible ? Match::AllowProposal : Match::Strict;

        /// 计算observation function，主要是residual_, h_x_, s_
        /// x_ 在每次迭代中都是更新的，线性化点也会更新
        if (obs == ObsType::LIDAR || obs == ObsType::WHEEL_SPEED_AND_LIDAR) {
            lidar_obs_func_(x_, custom_obs_model_);
        } else if (obs == ObsType::WHEEL_SPEED) {
            wheelspeed_obs_func_(x_, custom_obs_model_);
        } else if (obs == ObsType::ACC_AS_GRAVITY) {
            acc_as_gravity_obs_func_(x_, custom_obs_model_);
        } else if (obs == ObsType::GPS) {
            gps_obs_func_(x_, custom_obs_model_);
        } else if (obs == ObsType::BIAS) {
            bias_obs_func_(x_, custom_obs_model_);
        }

        const bool proposal = custom_obs_model_.match_ == Match::ProposalOnly;
        if (!custom_obs_model_.valid_ || (proposal && !eligible)) return reject();
        if (custom_obs_model_.h_x_.cols() != 12 || custom_obs_model_.h_x_.rows() == 0 ||
            custom_obs_model_.residual_.size() != custom_obs_model_.h_x_.rows()) return reject();
        if (use_aa_ && i > -1 && (obs == ObsType::LIDAR || obs == ObsType::WHEEL_SPEED_AND_LIDAR) &&
            custom_obs_model_.lidar_residual_mean_ >= last_lidar_res * 1.01) {
            x_ = last_x;
            P_ = P_propagated;
            return true;
        }

        if (!proposal && !have_strict_residual) {
            have_strict_residual = true;
            init_res = custom_obs_model_.lidar_residual_mean_;
            if (init_res < 1e-9) {
                init_res = 1e-9;  // 可能有零
            }
        }

        iterations_ = i + 2;  // i从-1开始计
        if (!proposal) final_res_ = custom_obs_model_.lidar_residual_mean_ / init_res;

        int dof_measurement = custom_obs_model_.h_x_.rows();
        StateVecType dx = x_.boxminus(start_x);  // 当前x与起点之间的dx
        dx_current = dx;                         //

        P_ = P_propagated;

        /// 更新P 和 dx
        /// P = J*P*J^T
        /// dx = J * dx
        for (auto it : x_.SO3_states_) {
            int idx = it.idx_;
            Vec3d seg_SO3 = dx.block<3, 1>(idx, 0);
            Mat3d res_temp_SO3 = math::A_matrix(seg_SO3).transpose();  // 小块的J阵, SO3上的雅可比？

            dx_current.block<3, 1>(idx, 0) = res_temp_SO3 * dx.block<3, 1>(idx, 0);

            /// P 上面有SO3的行 进行转换
            for (int j = 0; j < state_dim_; j++) {
                P_.block<3, 1>(idx, j) = res_temp_SO3 * (P_.block<3, 1>(idx, j));
            }
            /// P 上面有SO3的列 进行转换
            for (int j = 0; j < state_dim_; j++) {
                P_.block<1, 3>(j, idx) = (P_.block<1, 3>(j, idx)) * res_temp_SO3.transpose();
            }
        }

        for (auto it : x_.S2_states_) {
            int idx = it.idx_;

            Vec2d seg_S2 = dx.block<2, 1>(idx, 0);

            Eigen::Matrix<double, 2, 3> Nx = x_.grav_.S2_Nx_yy();
            Eigen::Matrix<double, 3, 2> Mx = start_x.grav_.S2_Mx(seg_S2);
            Mat2d res_temp_S2 = Nx * Mx;

            dx_current.block<2, 1>(idx, 0) = res_temp_S2 * dx.block<2, 1>(idx, 0);

            for (int j = 0; j < state_dim_; j++) {
                P_.block<2, 1>(idx, j) = res_temp_S2 * (P_.block<2, 1>(idx, j));
            }

            for (int j = 0; j < state_dim_; j++) {
                P_.block<1, 2>(j, idx) = (P_.block<1, 2>(j, idx)) * res_temp_S2.transpose();
            }
        }

        /// 处理各类观测模型
        if (state_dim_ > dof_measurement) {
            Eigen::MatrixXd h_x_cur = Eigen::MatrixXd::Zero(dof_measurement, state_dim_);
            h_x_cur.topLeftCorner(dof_measurement, 12) = custom_obs_model_.h_x_;
            custom_obs_model_.R_ = R * Eigen::MatrixXd::Identity(dof_measurement, dof_measurement);

            Eigen::MatrixXd K =
                P_ * h_x_cur.transpose() * (h_x_cur * P_ * h_x_cur.transpose() + custom_obs_model_.R_).inverse();
            K_r = K * custom_obs_model_.residual_;
            K_H = K * h_x_cur;
        } else {
            /// 纯雷达观测
            // HTRH = H^T R^-1 H
            Eigen::Matrix<double, 12, 12> HTH;
            Eigen::Matrix<double, 12, 1> rhs;
            lio::NormalEquations(custom_obs_model_.h_x_, custom_obs_model_.residual_, HTH, rhs);

            CovType P_temp = (P_ / R).inverse();  // P阵上面已经更新
            P_temp.block<12, 12>(0, 0) += HTH;    // Q in (38)
            CovType Q_inv = P_temp.inverse();     // Q inv

            // Q*H^T * R^-1 * r = K * r
            // <-- K ----->
            K_r.noalias() = Q_inv.template block<23, 12>(0, 0) * rhs;

            // K_H = Q^-1 H^T R^-1 H
            //       <--  K     ->
            K_H.setZero();
            K_H.template block<23, 12>(0, 0) = Q_inv.template block<23, 12>(0, 0) * HTH;
        }

        // dx = Kr + (KH-I) dx
        dx_current = K_r + (K_H - Eigen::Matrix<double, 23, 23>::Identity()) * dx_current;

        if (!dx_current.allFinite()) return reject();

        if (proposal) {
            // Keep just the candidate pose. Rebuild correspondences from
            // scratch before testing convergence, with the original prior.
            x_.pos_ = start_x.pos_ + dx_current.head<3>();
            x_.rot_ = start_x.rot_ * SO3::exp(dx_current.segment<3>(3));
            P_ = P_propagated;
            // Fail closed if a callback returns without replacing the proposal.
            custom_obs_model_.h_x_.resize(0, 12);
            custom_obs_model_.residual_.resize(0);
            custom_obs_model_.lidar_residual_mean_ = 0.0;
            custom_obs_model_.lidar_residual_max_ = 0.0;
            continue;
        }

        if (!use_aa_) {
            x_ = x_.boxplus(dx_current);
        } else {
            // 转到起点的线性空间
            x_ = x_.boxplus(dx_current);

            if (i == -1) {
                aa_.init(dx_current);  // 初始化AA
            } else {
                // 利用AA计算dx from start
                auto dx_all = x_.boxminus(start_x);
                auto new_dx_all = aa_.compute(dx_all);
                x_ = start_x.boxplus(new_dx_all);
            }
        }

        last_x = x_;

        // update last res
        last_lidar_res = custom_obs_model_.lidar_residual_mean_;
        custom_obs_model_.converge_ = true;

        for (int j = 0; j < 23; j++) {
            if (std::fabs(dx_current[j]) > limit_[j]) {
                custom_obs_model_.converge_ = false;
                break;
            }
        }

        if (custom_obs_model_.converge_) {
            converged_times++;
        }

        if (!converged_times && i == maximum_iter_ - 2) {
            custom_obs_model_.converge_ = true;
        }

        if (converged_times > 0 || i == maximum_iter_ - 1) {
            /// 结束条件：已经收敛
            /// 更新P阵, using (45)
            L_ = P_;
            Mat3d res_temp_SO3;
            Vec3d seg_SO3;
            for (auto it : x_.SO3_states_) {
                int idx = it.idx_;
                for (int j = 0; j < 3; j++) {
                    seg_SO3(j) = dx_current(j + idx);
                }

                res_temp_SO3 = math::A_matrix(seg_SO3).transpose();
                for (int j = 0; j < 23; j++) {
                    L_.block<3, 1>(idx, j) = res_temp_SO3 * (P_.block<3, 1>(idx, j));
                }

                for (int j = 0; j < 12; j++) {
                    K_H.block<3, 1>(idx, j) = res_temp_SO3 * (K_H.block<3, 1>(idx, j));
                }

                for (int j = 0; j < 23; j++) {
                    L_.block<1, 3>(j, idx) = (L_.block<1, 3>(j, idx)) * res_temp_SO3.transpose();
                    P_.block<1, 3>(j, idx) = (P_.block<1, 3>(j, idx)) * res_temp_SO3.transpose();
                }
            }

            Mat2d res_temp_S2;
            Vec2d seg_S2;
            for (auto it : x_.S2_states_) {
                int idx = it.idx_;

                for (int j = 0; j < 2; j++) {
                    seg_S2(j) = dx_current(j + idx);
                }

                Eigen::Matrix<double, 2, 3> Nx = x_.grav_.S2_Nx_yy();
                Eigen::Matrix<double, 3, 2> Mx = start_x.grav_.S2_Mx(seg_S2);
                res_temp_S2 = Nx * Mx;

                for (auto j = 0; j < 23; j++) {
                    L_.block<2, 1>(idx, j) = res_temp_S2 * (P_.block<2, 1>(idx, j));
                }

                for (auto j = 0; j < 12; j++) {
                    K_H.block<2, 1>(idx, j) = res_temp_S2 * (K_H.block<2, 1>(idx, j));
                }

                for (int j = 0; j < 23; j++) {
                    L_.block<1, 2>(j, idx) = (L_.block<1, 2>(j, idx)) * res_temp_S2.transpose();
                    P_.block<1, 2>(j, idx) = (P_.block<1, 2>(j, idx)) * res_temp_S2.transpose();
                }
            }

            P_ = L_ - K_H.block<23, 12>(0, 0) * P_.template block<12, 23>(0, 0);

            if (!P_.allFinite() || !x_.ToState().allFinite() || P_.diagonal().minCoeff() < -1e-10) return reject();
            P_ = (0.5 * (P_ + P_.transpose())).eval();
            return true;
        }
    }
    return reject();
}

}  // namespace lightning
