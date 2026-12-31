#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/ndt.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <fstream>

#include "common/options.h"
#include "core/lightning_math.hpp"
#include "laser_mapping.h"
#include "core/lio/imu_processing.hpp"
#include "ui/pangolin_window.h"
#include "wrapper/ros_utils.h"
#include "utils/console.h"
#include "utils/cpu_affinity.h"
#include "utils/pointcloud_utils.h"

namespace lightning {

NavState LaserMapping::GetIMUState() const {
    if (p_imu_->IsIMUInited() && !flg_first_scan_) {
        return kf_imu_.GetX();
    } else {
        NavState s;
        s.pose_is_ok_ = false;
        return s;
    }
}

bool LaserMapping::Init(const std::string &config_yaml) {
    LOG(INFO) << "init laser mapping from " << config_yaml;
    if (!LoadParamsFromYAML(config_yaml)) {
        return false;
    }

    // localmap init (after LoadParams)
    ivox_ = std::make_shared<IVoxType>(ivox_options_);

    // esekf init
    ESKF::Options eskf_options;
    eskf_options.max_iterations_ = fasterlio::NUM_MAX_ITERATIONS;
    eskf_options.epsi_ = 1e-4 * Eigen::Matrix<double, 23, 1>::Ones();
    eskf_options.lidar_obs_func_ = [this](NavState &s, ESKF::CustomObservationModel &obs) { ObsModel(s, obs); };
    eskf_options.use_aa_ = use_aa_;
    kf_.Init(eskf_options);

    return true;
}

bool LaserMapping::LoadParamsFromYAML(const std::string &yaml_file) {
    // get params from yaml
    int lidar_type, ivox_nearby_type;
    double gyr_cov, acc_cov, b_gyr_cov, b_acc_cov;
    double filter_size_scan;
    Vec3d lidar_T_wrt_IMU;
    Mat3d lidar_R_wrt_IMU;

    auto yaml = YAML::LoadFile(yaml_file);
    try {
        fasterlio::NUM_MAX_ITERATIONS = std::max(yaml["fasterlio"]["max_iteration"].as<int>(), 6);
        fasterlio::ESTI_PLANE_THRESHOLD = yaml["fasterlio"]["esti_plane_threshold"].as<float>();

        filter_size_scan = yaml["fasterlio"]["filter_size_scan"].as<float>();
        filter_size_map_min_ = yaml["fasterlio"]["filter_size_map"].as<float>();
        keep_first_imu_estimation_ = yaml["fasterlio"]["keep_first_imu_estimation"].as<bool>();
        gyr_cov = yaml["fasterlio"]["gyr_cov"].as<float>();
        acc_cov = yaml["fasterlio"]["acc_cov"].as<float>();
        b_gyr_cov = yaml["fasterlio"]["b_gyr_cov"].as<float>();
        b_acc_cov = yaml["fasterlio"]["b_acc_cov"].as<float>();
        preprocess_->Blind() = yaml["fasterlio"]["blind"].as<double>();
        preprocess_->TimeScale() = yaml["fasterlio"]["time_scale"].as<double>();
        lidar_type = yaml["fasterlio"]["lidar_type"].as<int>();
        preprocess_->NumScans() = yaml["fasterlio"]["scan_line"].as<int>();
        preprocess_->PointFilterNum() = yaml["fasterlio"]["point_filter_num"].as<int>();
        extrinsic_est_en_ = yaml["fasterlio"]["extrinsic_est_en"].as<bool>();
        extrinT_ = yaml["fasterlio"]["extrinsic_T"].as<std::vector<double>>();
        extrinR_ = yaml["fasterlio"]["extrinsic_R"].as<std::vector<double>>();

        ivox_options_.resolution_ = yaml["fasterlio"]["ivox_grid_resolution"].as<float>();
        ivox_nearby_type = yaml["fasterlio"]["ivox_nearby_type"].as<int>();
        use_aa_ = yaml["fasterlio"]["use_aa"].as<bool>();
        // Preserve the historical default, but honor the Mid360 preset's raw IMU setting.
        p_imu_->SetUseIMUFilter(yaml["fasterlio"]["imu_filter"].as<bool>(true));
        const auto motion_model = yaml["fasterlio"]["motion_model"].as<std::string>("inertial");
        if (motion_model != "inertial" && motion_model != "constant_velocity") {
            LOG(ERROR) << "Unknown motion_model: " << motion_model;
            return false;
        }
        kf_.SetConstantVelocity(motion_model == "constant_velocity");
        options_.kf_dis_th_ = yaml["fasterlio"]["kf_dis_th"].as<double>(options_.kf_dis_th_);
        options_.kf_angle_th_ =
            yaml["fasterlio"]["kf_angle_th"].as<double>(options_.kf_angle_th_ * 180.0 / M_PI) * M_PI / 180.0;
        if (options_.kf_dis_th_ <= 0 || options_.kf_angle_th_ <= 0) {
            LOG(ERROR) << "Keyframe thresholds must be positive";
            return false;
        }

        skip_lidar_num_ = yaml["fasterlio"]["skip_lidar_num"].as<int>();
        enable_skip_lidar_ = skip_lidar_num_ > 0;
        const int default_max_pts = (AvailableCpuCount() <= 1) ? 2400 : 0;
        max_scan_points_ = yaml["fasterlio"]["max_scan_points"].as<int>(default_max_pts);

    } catch (...) {
        LOG(ERROR) << "bad conversion";
        return false;
    }

    LOG(INFO) << "lidar_type " << lidar_type;
    if (lidar_type == 1) {
        preprocess_->SetLidarType(LidarType::AVIA);
        LOG(INFO) << "Using Livox LiDAR";
    } else if (lidar_type == 2) {
        preprocess_->SetLidarType(LidarType::VELO32);
        LOG(INFO) << "Using Velodyne 32 Lidar";
    } else if (lidar_type == 3) {
        preprocess_->SetLidarType(LidarType::ROBOSENSE);
        LOG(INFO) << "Using RoboSense LiDAR";
    } else {
        LOG(WARNING) << "unknown lidar_type";
        return false;
    }

    if (ivox_nearby_type == 0) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::CENTER;
    } else if (ivox_nearby_type == 6) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY6;
    } else if (ivox_nearby_type == 18) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    } else if (ivox_nearby_type == 26) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY26;
    } else {
        LOG(WARNING) << "unknown ivox_nearby_type, use NEARBY18";
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    }

    voxel_scan_.setLeafSize(filter_size_scan, filter_size_scan, filter_size_scan);

    lidar_T_wrt_IMU = math::VecFromArray<double>(extrinT_);
    lidar_R_wrt_IMU = math::MatFromArray<double>(extrinR_);

    p_imu_->SetExtrinsic(lidar_T_wrt_IMU, lidar_R_wrt_IMU);
    p_imu_->SetGyrCov(Vec3d(gyr_cov, gyr_cov, gyr_cov));
    p_imu_->SetAccCov(Vec3d(acc_cov, acc_cov, acc_cov));
    p_imu_->SetGyrBiasCov(Vec3d(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu_->SetAccBiasCov(Vec3d(b_acc_cov, b_acc_cov, b_acc_cov));

    return true;
}

LaserMapping::LaserMapping(Options options) : options_(options) {
    preprocess_.reset(new PointCloudPreprocess());
    p_imu_.reset(new ImuProcess());
}

void LaserMapping::ProcessIMU(const lightning::IMUPtr &imu) {
    publish_count_++;

    double timestamp = imu->timestamp;

    UL lock(mtx_buffer_);
    if (timestamp < last_timestamp_imu_) {
        LOG(WARNING) << "imu loop back, clear buffer";
        imu_buffer_.clear();
    }

    if (p_imu_->IsIMUInited() && !flg_first_scan_) {
        /// 更新最新imu状态
        const double dt = timestamp - kf_imu_.GetX().timestamp_;
        if (dt > 0) {
            kf_imu_.Predict(dt, p_imu_->Q_, imu->angular_velocity, imu->linear_acceleration);
            kf_imu_.SetTime(timestamp);
        }

        // LOG(INFO) << "newest wrt lidar: " << timestamp - kf_.GetX().timestamp_;

        /// 更新ui
        if (ui_) {
            ui_->UpdateNavState(kf_imu_.GetX());
        }
    }

    last_timestamp_imu_ = timestamp;

    imu_buffer_.emplace_back(imu);
    if (imu_buffer_.size() > 4000) {
        imu_buffer_.pop_front();
        LOG_EVERY_N(ERROR, 200) << "IMU synchronization queue overflow: check LiDAR input and timestamps";
    }
}

bool LaserMapping::Run(bool quiet_sync) {
    if (!SyncPackages()) {
        // Asynchronous inputs normally wait here for IMU coverage; this is not
        // a sensor failure. Actual timestamp/queue failures have their own warnings.
        if (!quiet_sync) LOG(INFO) << "Waiting for synchronized LiDAR/IMU input";
        return false;
    }

    return RunSynchronized(measures_);
}

bool LaserMapping::SyncAndRun(bool quiet_sync, bool &updated) {
    updated = false;
    if (!SyncPackages()) {
        if (!quiet_sync) LOG(INFO) << "Waiting for synchronized LiDAR/IMU input";
        return false;
    }
    updated = RunSynchronized(measures_);
    return true;
}

bool LaserMapping::RunSynchronized(const MeasureGroup& input) {
    measures_ = input;
    lidar_end_time_ = measures_.lidar_end_time_;
    // Snapshot before ImuProcess sorts and deskews the shared cloud in place.
    if (input_callback_) input_callback_(measures_);

    /// IMU process, kf prediction, undistortion
    const bool imu_was_initialized = p_imu_->IsIMUInited();
    p_imu_->Process(measures_, kf_, scan_undistort_);

    if (scan_undistort_->empty() || (scan_undistort_ == nullptr)) {
        if (imu_was_initialized) LOG(WARNING) << "No point, skip this scan!";
        else LOG(INFO) << "Initializing IMU; waiting for the first deskewed scan";
        return false;
    }

    /// the first scan
    if (flg_first_scan_) {
        LOG(INFO) << "first scan pts: " << scan_undistort_->size();

        state_point_ = kf_.GetX();
        scan_down_world_->resize(scan_undistort_->size());
        for (int i = 0; i < scan_undistort_->size(); i++) {
            PointBodyToWorld(scan_undistort_->points[i], scan_down_world_->points[i]);
        }
        ivox_->AddPoints(scan_down_world_->points);

        first_lidar_time_ = measures_.lidar_end_time_;
        state_point_.timestamp_ = lidar_end_time_;
        flg_first_scan_ = false;
        UpdateIMUPrediction();
        return true;
    }

    const double raw_lidar_gap = (last_lidar_time_ > 0.0) ? (measures_.lidar_begin_time_ - last_lidar_time_) : 0.0;
    const bool missing_imu = measures_.imu_.empty();
    if (missing_imu || raw_lidar_gap > 0.35 || p_imu_->GetLastMaxImuGap() > 0.35) {
        gap_skip_bypass_scans_ = std::max(gap_skip_bypass_scans_, 2);
        post_gap_relax_scans_ = 10;
    }

    if (enable_skip_lidar_) {
        const bool turn_bypass = (AvailableCpuCount() > 1 && p_imu_->GetLastMeanGyroNorm() > 0.12);
        if (gap_skip_bypass_scans_ > 0) {
            gap_skip_bypass_scans_--;
            skip_lidar_cnt_ = 0;
        } else if (turn_bypass) {
            skip_lidar_cnt_ = 0;
        } else {
            skip_lidar_cnt_++;
            skip_lidar_cnt_ = skip_lidar_cnt_ % skip_lidar_num_;

            if (skip_lidar_cnt_ != 0) {
                /// 更新UI中的内容
                if (ui_) {
                    ui_->UpdateNavState(kf_.GetX());
                    ui_->UpdateScan(scan_undistort_, kf_.GetX().GetPose());
                }

                return false;
            }
        }
    }

    // LOG(INFO) << "LIO get cloud at beg: " << std::setprecision(14) << measures_.lidar_begin_time_
    //           << ", end: " << measures_.lidar_end_time_;

    if (last_lidar_time_ > 0 && raw_lidar_gap > 0.5) {
        LOG(ERROR) << "检测到雷达断流，时长：" << raw_lidar_gap;
    }

    last_lidar_time_ = measures_.lidar_begin_time_;
    const double effective_gap = std::max(raw_lidar_gap, p_imu_->GetLastMaxImuGap());
    if (effective_gap > 0.35 || missing_imu) {
        kf_accum_gap_dt_ += std::max(effective_gap, 0.35);
    }

    flg_EKF_inited_ = (measures_.lidar_begin_time_ - first_lidar_time_) >= fasterlio::INIT_TIME;

    /// downsample
    scan_down_body_ = VoxelGrid(scan_undistort_, voxel_scan_.getLeafSize()[0]);

    int cur_pts = scan_down_body_->size();
    if (cur_pts < 5) {
        LOG(WARNING) << "Too few points, skip this scan!" << scan_undistort_->size() << ", " << scan_down_body_->size();
        return false;
    }

    if (cur_pts < (scan_undistort_->size() * 0.1)) {
        /// 降采样太狠了,有效点数不够，用

        scan_down_body_ = VoxelGrid(scan_undistort_, 0.1f);
        cur_pts = scan_down_body_->size();
    }

    // Single-core dense-scan point budget (e.g., 6,000-10,800 outdoor frames on M20 Pro CPU 7)
    if (max_scan_points_ > 0 && cur_pts > max_scan_points_) {
        const float base_leaf = voxel_scan_.getLeafSize()[0];
        CloudPtr coarse = VoxelGrid(scan_down_body_, std::max(0.75f, base_leaf * 1.5f));
        if (static_cast<int>(coarse->size()) > max_scan_points_) {
            coarse = VoxelGrid(coarse, std::max(1.0f, base_leaf * 2.0f));
        }
        if (static_cast<int>(coarse->size()) > max_scan_points_) {
            CloudPtr capped(new PointCloudType());
            capped->reserve(max_scan_points_);
            const size_t n = coarse->size();
            for (int k = 0; k < max_scan_points_; ++k) {
                const size_t idx = (static_cast<size_t>(k) * n) / static_cast<size_t>(max_scan_points_);
                capped->points.push_back(coarse->points[idx]);
            }
            capped->width = capped->size();
            capped->height = 1;
            capped->is_dense = false;
            scan_down_body_ = capped;
        } else {
            scan_down_body_ = coarse;
        }
        cur_pts = static_cast<int>(scan_down_body_->size());
    }

    scan_down_world_->resize(cur_pts);
    nearest_points_.resize(cur_pts);

    double upd_rot_deg = 0.0;
    Timer::Evaluate(
        [&, this]() {
            // 成员变量预分配
            residuals_.resize(cur_pts, 0);
            point_selected_surf_.resize(cur_pts, 1);
            plane_coef_.resize(cur_pts, Vec4f::Zero());
            plane_quality_.resize(cur_pts, 1.0f);

            auto old_state = kf_.GetX();

            const bool imu_clean = !p_imu_->HasInternalImuGap() && p_imu_->GetLastMaxImuGap() < 0.05;
            const bool should_pre_recover =
                (raw_lidar_gap > 0.85) || (raw_lidar_gap > 0.55 && p_imu_->GetLastMaxImuGap() > 0.40);
            if (should_pre_recover && !recent_world_scans_.empty()) {
                RecoverPoseFromGap(effective_gap);
            }

            const double lidar_r =
                (imu_clean && post_gap_relax_scans_ == 0 && p_imu_->HasStaticCalibratedGyro()) ? 6e-3 : 1e-3;
            kf_.Update(ESKF::ObsType::LIDAR, lidar_r);
            if (effect_feat_num_ < 30 && !recent_world_scans_.empty()) {
                if (RecoverPoseFromGap(std::max(effective_gap, 1.0))) {
                    kf_.Update(ESKF::ObsType::LIDAR, 1e-3);
                }
            }
            state_point_ = kf_.GetX();
            if (!imu_clean || post_gap_relax_scans_ > 0) {
                const Vec3d bg_init = p_imu_->GetInitGyrBias();
                bool clamped_bias = false;
                for (int axis = 0; axis < 3; ++axis) {
                    const double bg_c = std::clamp(state_point_.bg_[axis], bg_init[axis] - 0.005, bg_init[axis] + 0.005);
                    const double ba_c = std::clamp(state_point_.ba_[axis], -0.15, 0.15);
                    if (bg_c != state_point_.bg_[axis] || ba_c != state_point_.ba_[axis]) {
                        state_point_.bg_[axis] = bg_c;
                        state_point_.ba_[axis] = ba_c;
                        clamped_bias = true;
                    }
                }
                if (clamped_bias) {
                    kf_.ChangeX(state_point_);
                }
            }

            if (keep_first_imu_estimation_ && all_keyframes_.size() < 5 &&
                (old_state.rot_.inverse() * state_point_.rot_).log().norm() > 0.3 * M_PI / 180) {
                kf_.ChangeX(old_state);
                state_point_ = old_state;

                LOG(INFO) << "set state as prediction";
            }

            // Bias-safe decoupled attitude-only complementary gravity anchor.
            // Never touches bg_, ba_, vel_, pos_, or ESKF cross-covariances P_.
            const bool imu_post_gap = p_imu_->GetLastHealthyImuCount() >= 4;
            if (flg_EKF_inited_ && p_imu_->HasValidMeanAcc() && (imu_clean || imu_post_gap) &&
                effect_feat_num_ >= 40) {
                const Vec3d f_b = p_imu_->GetLastMeanAccBody();
                Vec3d a_w = Vec3d::Zero();
                if (has_prev_lidar_vel_) {
                    const double dt_v = measures_.lidar_end_time_ - prev_lidar_vel_time_;
                    if (dt_v > 0.04 && dt_v < 0.50) {
                        a_w = (state_point_.vel_ - prev_lidar_vel_) / dt_v;
                    }
                }
                if (a_w.norm() < 1.5 && p_imu_->GetLastMeanGyroNorm() < 0.8) {
                    const Vec3d f_corr = f_b - state_point_.rot_.inverse() * a_w;
                    const double f_norm = f_corr.norm();
                    const double g_norm = state_point_.grav_.vec_.norm();
                    if (std::abs(f_norm - G_m_s2) < 1.8 && g_norm > 1.0) {
                        const Vec3d u_b = f_corr / f_norm;
                        const Vec3d u_w = -state_point_.grav_.vec_ / g_norm;
                        const Vec3d u_b_pred = state_point_.rot_.inverse() * u_w;
                        const Vec3d tilt_vec = u_b.cross(u_b_pred);
                        const double sin_th = std::clamp(tilt_vec.norm(), 0.0, 1.0);
                        const double th = std::asin(sin_th);
                        if (th > 1e-6 && th < 25.0 * M_PI / 180.0) {
                            const bool post_gap_heal = (!imu_clean || post_gap_relax_scans_ > 0);
                            const bool cal_gyro = p_imu_->HasStaticCalibratedGyro();
                            const double gain = post_gap_heal ? 0.10 : (cal_gyro ? 0.02 : 0.06);
                            const double max_step =
                                post_gap_heal ? (0.55 * M_PI / 180.0) : (cal_gyro ? (0.15 * M_PI / 180.0) : (0.35 * M_PI / 180.0));
                            const double step = std::min(gain * th, max_step);
                            state_point_.rot_ = state_point_.rot_ * SO3::exp((tilt_vec / sin_th) * step);
                            kf_.ChangeX(state_point_);
                        }
                    }
                }
            }
            if (effect_feat_num_ >= 20) {
                prev_lidar_vel_ = state_point_.vel_;
                prev_lidar_vel_time_ = measures_.lidar_end_time_;
                has_prev_lidar_vel_ = true;
            }

            SE3 delta = old_state.GetPose().inverse() * state_point_.GetPose();
            upd_rot_deg = delta.so3().log().norm() * 180.0 / M_PI;
            LOG(INFO) << "delta norm: " << delta.translation().norm() << ", " << upd_rot_deg;

            // LOG(INFO) << "old yaw: " << old_state.rot_.angleZ() << ", new: " << state_point_.rot_.angleZ();

            state_point_.timestamp_ = measures_.lidar_end_time_;
            euler_cur_ = state_point_.rot_;
            pos_lidar_ = state_point_.pos_ + state_point_.rot_ * state_point_.offset_t_lidar_;
        },
        "IEKF Solve and Update");

    if (post_gap_relax_scans_ > 0) {
        post_gap_relax_scans_--;
    }

    // update local map only when registration had valid geometric support
    if (effect_feat_num_ >= 10) {
        Timer::Evaluate([&, this]() { MapIncremental(); }, "    Incremental Mapping");
        if ((effect_feat_num_ >= 80 || (recent_world_scans_.size() < 8 && effect_feat_num_ >= 40)) &&
            scan_down_world_ && !scan_down_world_->empty()) {
            RecentScan rs;
            rs.timestamp = state_point_.timestamp_;
            rs.pose = state_point_.GetPose();
            rs.world_cloud = VoxelGrid(scan_down_world_, 0.30f);
            CloudPtr elev_raw(new PointCloudType());
            if (scan_down_body_) {
                elev_raw->reserve(scan_down_body_->size());
                for (const auto &pt : scan_down_body_->points) {
                    if (pt.z > 0.25f) {
                        PointType pw;
                        PointBodyToWorld(pt, pw);
                        elev_raw->points.push_back(pw);
                    }
                }
                elev_raw->width = elev_raw->size();
                elev_raw->height = 1;
                elev_raw->is_dense = false;
            }
            if (!elev_raw->empty()) {
                rs.elev_world_cloud = VoxelGrid(elev_raw, 0.35f);
            }
            recent_world_scans_.push_back(std::move(rs));
            while (recent_world_scans_.size() > 40) {
                recent_world_scans_.pop_front();
            }
            if (has_last_valid_pose_) {
                const double dt_p = state_point_.timestamp_ - last_valid_lidar_time_;
                if (dt_p > 0.05 && dt_p < 1.2) {
                    const Vec3d omega = (last_valid_lidar_pose_.so3().inverse() * state_point_.rot_).log() / dt_p;
                    if (omega.norm() < 2.0) {
                        last_lidar_omega_ = 0.6 * last_lidar_omega_ + 0.4 * omega;
                        p_imu_->SetExternalOmega(last_lidar_omega_);
                    }
                }
            }
            last_valid_lidar_pose_ = state_point_.GetPose();
            last_valid_vel_ = state_point_.vel_;
            if (raw_lidar_gap < 0.35 && p_imu_->GetLastMaxImuGap() < 0.08) {
                cruise_vel_ = has_cruise_vel_ ? (0.7 * cruise_vel_ + 0.3 * state_point_.vel_) : state_point_.vel_;
                has_cruise_vel_ = true;
            }
            last_valid_lidar_time_ = state_point_.timestamp_;
            has_last_valid_pose_ = true;
        }
    } else {
        LOG(WARNING) << "Skip incremental map update due to low effective features: " << effect_feat_num_;
    }

    LOG(INFO) << "[ mapping ]: In num: " << scan_undistort_->points.size() << " down " << cur_pts
              << " Map grid num: " << ivox_->NumValidGrids() << " effect num : " << effect_feat_num_;
    console::Odometry(cur_pts, effect_feat_num_, state_point_.pos_.x(), state_point_.pos_.y(), state_point_.pos_.z());

    /// keyframes
    if (last_kf_ == nullptr) {
        MakeKF();
    } else {
        SE3 last_pose = last_kf_->GetLIOPose();
        SE3 cur_pose = state_point_.GetPose();
        if ((last_pose.translation() - cur_pose.translation()).norm() > options_.kf_dis_th_ ||
            (last_pose.so3().inverse() * cur_pose.so3()).log().norm() > options_.kf_angle_th_) {
            MakeKF();
        } else if (!options_.is_in_slam_mode_ && (state_point_.timestamp_ - last_kf_->GetState().timestamp_) > 2.0) {
            MakeKF();
        }
    }

    UpdateIMUPrediction();

    if (ui_) {
        ui_->UpdateScan(scan_undistort_, state_point_.GetPose());
    }

    return true;
}

void LaserMapping::UpdateIMUPrediction() {
    // Seed prediction from an initialized scan state, including the first scan.
    kf_imu_ = kf_;
    // This pose is at scan end, which can lie between two IMU samples. Starting
    // from the preceding IMU timestamp would integrate that partial span twice.
    kf_imu_.SetTime(lidar_end_time_);
    for (const auto &imu : imu_buffer_) {
        const double dt = imu->timestamp - kf_imu_.GetX().timestamp_;
        if (dt > 0) {
            kf_imu_.Predict(dt, p_imu_->Q_, imu->angular_velocity, imu->linear_acceleration);
            kf_imu_.SetTime(imu->timestamp);
        }
    }
}

void LaserMapping::MakeKF() {
    NavState kf_state = state_point_;
    kf_state.confidence_ = kf_accum_gap_dt_;
    kf_accum_gap_dt_ = 0.0;
    Keyframe::Ptr kf = std::make_shared<Keyframe>(kf_id_++, scan_undistort_, kf_state);

    if (last_kf_) {
        // LOG(INFO) << "last kf lio: " << last_kf_->GetLIOPose().translation().transpose()
        //           << ", opt: " << last_kf_->GetOptPose().translation().transpose();

        /// opt pose 用之前的递推
        SE3 delta = last_kf_->GetLIOPose().inverse() * kf->GetLIOPose();
        kf->SetOptPose(last_kf_->GetOptPose() * delta);
    } else {
        kf->SetOptPose(kf->GetLIOPose());
    }

    kf->SetState(kf_state);
    console::Keyframe();

    LOG(INFO) << "LIO: create kf " << kf->GetID() << ", state: " << state_point_.pos_.transpose()
              << ", kf opt pose: " << kf->GetOptPose().translation().transpose()
              << ", lio pose: " << kf->GetLIOPose().translation().transpose() << ", time: " << std::setprecision(14)
              << state_point_.timestamp_;
    if (kf->GetID() % 50 == 0) {
        LOG(INFO) << "LIO bias kf " << kf->GetID() << ": bg=" << state_point_.bg_.transpose()
                  << " ba=" << state_point_.ba_.transpose() << " g=" << state_point_.grav_.vec_.transpose();
    }

    if (options_.is_in_slam_mode_) {
        all_keyframes_.emplace_back(kf);
    }

    last_kf_ = kf;
}

bool LaserMapping::FlushFinalKeyframe() {
    if (!last_kf_ || !scan_undistort_ || scan_undistort_->empty()) {
        return false;
    }
    const double d_pos = (last_kf_->GetLIOPose().translation() - state_point_.pos_).norm();
    const double d_rot = (last_kf_->GetLIOPose().so3().inverse() * state_point_.rot_).log().norm();
    if (d_pos >= 0.35 || d_rot >= 5.0 * M_PI / 180.0) {
        MakeKF();
        return true;
    }
    return false;
}

void LaserMapping::ProcessPointCloud2(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    UL lock(mtx_buffer_);
    Timer::Evaluate(
        [&, this]() {
            scan_count_++;
            CloudPtr cloud(new PointCloudType());
            preprocess_->Process(msg, cloud);

            double timestamp = ToSec(msg->header.stamp);
            double scan_end = timestamp;
            if (preprocess_->HasScanTimeRange()) {
                timestamp = preprocess_->LastScanBeginTime();
                scan_end = preprocess_->LastScanEndTime();
            } else if (!cloud->points.empty()) {
                scan_end = timestamp + cloud->points.back().timestamp / 1000.0;
            }

            if (scan_end < last_timestamp_lidar_) {
                LOG(WARNING) << "lidar loop back, dt: " << scan_end - last_timestamp_lidar_;
                return;
            }

            LOG(INFO) << "get cloud at " << std::setprecision(14) << timestamp
                      << ", latest imu: " << last_timestamp_imu_;

            lidar_buffer_.push_back(cloud);
            time_buffer_.push_back(timestamp);
            last_timestamp_lidar_ = scan_end;
        },
        "Preprocess (Standard)");
}

void LaserMapping::ProcessPointCloud2(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg) {
    UL lock(mtx_buffer_);
    Timer::Evaluate(
        [&, this]() {
            scan_count_++;
            double timestamp = ToSec(msg->header.stamp);
            if (timestamp < last_timestamp_lidar_) {
                LOG(WARNING) << "Discard out-of-order LiDAR scan, dt: " << timestamp - last_timestamp_lidar_;
                return;
            }

            // LOG(INFO) << "get cloud at " << std::setprecision(14) << timestamp
            //           << ", latest imu: " << last_timestamp_imu_;

            CloudPtr cloud(new PointCloudType());
            preprocess_->Process(msg, cloud);

            lidar_buffer_.push_back(cloud);
            time_buffer_.push_back(timestamp);
            last_timestamp_lidar_ = timestamp;
        },
        "Preprocess (Standard)");
}

void LaserMapping::ProcessPointCloud2(CloudPtr cloud) {
    UL lock(mtx_buffer_);
    Timer::Evaluate(
        [&, this]() {
            scan_count_++;

            double timestamp = math::ToSec(cloud->header.stamp);
            if (timestamp < last_timestamp_lidar_) {
                // Match the raw PointCloud2 path: retaining an older scan can
                // integrate backwards and separate clouds from their time queue.
                LOG(WARNING) << "Discard out-of-order LiDAR scan, dt: " << timestamp - last_timestamp_lidar_;
                return;
            }

            lidar_buffer_.push_back(cloud);
            time_buffer_.push_back(timestamp);
            last_timestamp_lidar_ = timestamp;
        },
        "Preprocess (Standard)");
}

bool LaserMapping::SyncPackages() {
    // A missing/late IMU stream must not retain clouds indefinitely.
    while (lidar_buffer_.size() > 128) {
        lidar_buffer_.pop_front();
        time_buffer_.pop_front();
        lidar_pushed_ = false;
        LOG(ERROR) << "LiDAR synchronization queue overflow: check IMU input and timestamps";
    }
    if (lidar_buffer_.empty() || imu_buffer_.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if (!lidar_pushed_) {
        measures_.scan_ = lidar_buffer_.front();
        measures_.lidar_begin_time_ = time_buffer_.front();

        if (measures_.scan_->points.size() <= 1) {
            LOG(WARNING) << "Too few input point cloud!";
            lidar_end_time_ = measures_.lidar_begin_time_ + lidar_mean_scantime_;
        } else if (measures_.scan_->points.back().timestamp / double(1000) < 0.5 * lidar_mean_scantime_) {
            lidar_end_time_ = measures_.lidar_begin_time_ + lidar_mean_scantime_;
        } else {
            scan_num_++;
            lidar_end_time_ = measures_.lidar_begin_time_ + measures_.scan_->points.back().timestamp / double(1000);
            lidar_mean_scantime_ +=
                (measures_.scan_->points.back().timestamp / double(1000) - lidar_mean_scantime_) / scan_num_;
        }

        lo::lidar_time_interval = lidar_mean_scantime_;

        measures_.lidar_end_time_ = lidar_end_time_;
        lidar_pushed_ = true;
    }

    if (last_timestamp_imu_ < lidar_end_time_) {
        return false;
    }

    /*** push imu_ data, and pop from imu_ buffer ***/
    double imu_time = imu_buffer_.front()->timestamp;
    measures_.imu_.clear();
    while ((!imu_buffer_.empty()) && (imu_time < lidar_end_time_)) {
        imu_time = imu_buffer_.front()->timestamp;
        if (imu_time > lidar_end_time_) {
            break;
        }

        measures_.imu_.push_back(imu_buffer_.front());

        imu_buffer_.pop_front();
    }

    lidar_buffer_.pop_front();
    time_buffer_.pop_front();
    lidar_pushed_ = false;

    // LOG(INFO) << "sync: " << std::setprecision(14) << measures_.lidar_begin_time_ << ", " <<
    // measures_.lidar_end_time_;

    return true;
}

void LaserMapping::MapIncremental() {
    PointVector points_to_add;
    PointVector point_no_need_downsample;

    size_t cur_pts = scan_down_body_->size();
    points_to_add.reserve(cur_pts);
    point_no_need_downsample.reserve(cur_pts);

    std::vector<size_t> index(cur_pts);
    for (size_t i = 0; i < cur_pts; ++i) {
        index[i] = i;
    }

    std::for_each(index.begin(), index.end(), [&](const size_t &i) {
        /* transform to world frame */
        PointBodyToWorld(scan_down_body_->points[i], scan_down_world_->points[i]);

        /* decide if need add to map */
        PointType &point_world = scan_down_world_->points[i];
        if (!nearest_points_[i].empty() && flg_EKF_inited_) {
            const PointVector &points_near = nearest_points_[i];

            Eigen::Vector3f center =
                ((point_world.getVector3fMap() / filter_size_map_min_).array().floor() + 0.5) * filter_size_map_min_;

            Eigen::Vector3f dis_2_center = points_near[0].getVector3fMap() - center;

            if (fabs(dis_2_center.x()) > 0.5 * filter_size_map_min_ &&
                fabs(dis_2_center.y()) > 0.5 * filter_size_map_min_ &&
                fabs(dis_2_center.z()) > 0.5 * filter_size_map_min_) {
                point_no_need_downsample.emplace_back(point_world);
                return;
            }

            bool need_add = true;
            float dist = math::calc_dist(point_world.getVector3fMap(), center);
            if (points_near.size() >= fasterlio::NUM_MATCH_POINTS) {
                for (int readd_i = 0; readd_i < fasterlio::NUM_MATCH_POINTS; readd_i++) {
                    if (math::calc_dist(points_near[readd_i].getVector3fMap(), center) < dist + 1e-6) {
                        need_add = false;
                        break;
                    }
                }
            }

            if (need_add) {
                points_to_add.emplace_back(point_world);  // FIXME 这并发可能有点问题
            }
        } else {
            points_to_add.emplace_back(point_world);
        }
    });

    Timer::Evaluate(
        [&, this]() {
            ivox_->AddPoints(points_to_add);
            ivox_->AddPoints(point_no_need_downsample);
        },
        "    IVox Add Points");
}

/**
 * Lidar point cloud registration
 * will be called by the eskf custom observation model
 * compute point-to-plane residual here
 * @param s kf state
 * @param ekfom_data H matrix
 */
void LaserMapping::ObsModel(NavState &s, ESKF::CustomObservationModel &obs) {
    int cnt_pts = scan_down_body_->size();

    std::vector<size_t> index(cnt_pts);
    for (size_t i = 0; i < index.size(); ++i) {
        index[i] = i;
    }

    Timer::Evaluate(
        [&, this]() {
            Mat3f R_wl = (s.rot_ * s.offset_R_lidar_).matrix().cast<float>();
            Vec3f t_wl = (s.rot_ * s.offset_t_lidar_ + s.pos_).cast<float>();

            auto match_fn = [&](const size_t &i) {
                PointType &point_body = scan_down_body_->points[i];
                PointType &point_world = scan_down_world_->points[i];

                /* transform to world frame */
                Vec3f p_body = point_body.getVector3fMap();
                point_world.getVector3fMap() = R_wl * p_body + t_wl;
                point_world.intensity = point_body.intensity;

                auto &points_near = nearest_points_[i];
                points_near.clear();

                /** Find the closest surfaces in the map **/
                // if (obs.converge_) {
                ivox_->GetClosestPoint(point_world, points_near, fasterlio::NUM_MATCH_POINTS);
                point_selected_surf_[i] = points_near.size() >= fasterlio::MIN_NUM_MATCH_POINTS;
                if (point_selected_surf_[i]) {
                    float q_plan = 1.0f;
                    point_selected_surf_[i] =
                        math::esti_plane(plane_coef_[i], points_near, fasterlio::ESTI_PLANE_THRESHOLD, &q_plan);
                    plane_quality_[i] = q_plan;
                }

                if (point_selected_surf_[i]) {
                    auto temp = point_world.getVector4fMap();
                    temp[3] = 1.0;
                    float pd2 = plane_coef_[i].dot(temp);

                    bool valid_corr = p_body.norm() > 81 * pd2 * pd2;
                    if (valid_corr) {
                        point_selected_surf_[i] = true;
                        residuals_[i] = pd2;
                    } else {
                        point_selected_surf_[i] = false;
                    }
                }
            };
            if (AvailableCpuCount() <= 1) {
                std::for_each(index.begin(), index.end(), match_fn);
            } else {
                std::for_each(std::execution::par_unseq, index.begin(), index.end(), match_fn);
            }
        },
        "    ObsModel (Lidar Match)");

    effect_feat_num_ = 0;

    corr_pts_.resize(cnt_pts);
    corr_norm_.resize(cnt_pts);
    corr_quality_.resize(cnt_pts);
    for (int i = 0; i < cnt_pts; i++) {
        if (!point_selected_surf_[i]) continue;
        corr_norm_[effect_feat_num_] = plane_coef_[i];
        corr_pts_[effect_feat_num_] = scan_down_body_->points[i].getVector4fMap();
        corr_pts_[effect_feat_num_][3] = residuals_[i];
        corr_quality_[effect_feat_num_] = plane_quality_[i];

        effect_feat_num_++;
    }
    corr_pts_.resize(effect_feat_num_);
    corr_norm_.resize(effect_feat_num_);
    corr_quality_.resize(effect_feat_num_);

    if (effect_feat_num_ < 1) {
        obs.valid_ = false;
        LOG(WARNING) << "No Effective Points!";
        return;
    }

    Timer::Evaluate(
        [&, this]() {
            /*** Computation of Measurement Jacobian matrix H and measurements vector ***/
            obs.h_x_ = Eigen::MatrixXd::Zero(effect_feat_num_, 12);  // 23
            obs.residual_.resize(effect_feat_num_);

            index.resize(effect_feat_num_);
            const Mat3f off_R = s.offset_R_lidar_.matrix().cast<float>();
            const Vec3f off_t = s.offset_t_lidar_.cast<float>();
            const Mat3f Rt = s.rot_.matrix().transpose().cast<float>();

            auto jac_fn = [&](const size_t &i) {
                Vec3f point_this_be = corr_pts_[i].head<3>();
                Mat3f point_be_crossmat = math::SKEW_SYM_MATRIX(point_this_be);
                Vec3f point_this = off_R * point_this_be + off_t;
                Mat3f point_crossmat = math::SKEW_SYM_MATRIX(point_this);

                /*** get the normal vector of closest surface/corner ***/
                Vec3f norm_vec = corr_norm_[i].head<3>();

                /*** calculate the Measurement Jacobian matrix H ***/
                Vec3f C(Rt * norm_vec);
                Vec3f A(point_crossmat * C);

                if (extrinsic_est_en_) {
                    Vec3f B(point_be_crossmat * off_R.transpose() * C);
                    obs.h_x_.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], B[0], B[1],
                        B[2], C[0], C[1], C[2];
                } else {
                    obs.h_x_.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], 0.0, 0.0,
                        0.0, 0.0, 0.0, 0.0;
                }

                /// 增加了cauchy's robust kernel
                float res = -corr_pts_[i][3];
                float rho, drho;

                const float delta = 2.0f;
                const float dsqr = delta * delta;
                const float dsqr_inv = 1.0f / dsqr;

                if (res >= 0) {
                    rho = dsqr * std::log(1 + res * dsqr_inv);
                    drho = 1.0 / (1 + res * dsqr_inv);
                } else {
                    rho = -dsqr * std::log(1 - res * dsqr_inv);
                    drho = 1.0 / (1 - res * dsqr_inv);
                }

                const float nz_abs = std::abs(norm_vec[2]);
                const float p_dist = point_this_be.norm();
                float w = 1.0f;
                if (nz_abs > 0.85f && p_dist < 6.0f) {
                    w = 0.85f;
                } else if (nz_abs < 0.35f) {
                    w = 1.20f;
                }
                w *= corr_quality_[i];

                obs.residual_(i) = rho * w;
                obs.h_x_.block<1, 12>(i, 0) = obs.h_x_.block<1, 12>(i, 0).eval() * (drho * w);

                // obs.residual_(i) = res;
            };
            if (AvailableCpuCount() <= 1) {
                std::for_each(index.begin(), index.end(), jac_fn);
            } else {
                std::for_each(std::execution::par_unseq, index.begin(), index.end(), jac_fn);
            }
        },
        "    ObsModel (IEKF Build Jacobian)");

    /// 填入中位数平方误差
    std::vector<double> res_sq2;
    for (size_t i = 0; i < cnt_pts; ++i) {
        if (point_selected_surf_[i]) {
            double r = residuals_[i];
            res_sq2.emplace_back(r * r);
        }
    }

    if (!res_sq2.empty()) {
        std::sort(res_sq2.begin(), res_sq2.end());
        obs.lidar_residual_mean_ = res_sq2[res_sq2.size() / 2];
        obs.lidar_residual_max_ = res_sq2[res_sq2.size() - 1];
        // LOG(INFO) << "residual mean: " << obs.lidar_residual_mean_ << ", max: " << obs.lidar_residual_max_
        //           << ", 85%: " << res_sq2[res_sq2.size() * 0.85];
    }
}

void LaserMapping::GravityObsModel(NavState &s, ESKF::CustomObservationModel &obs) {
    obs.h_x_ = Eigen::MatrixXd::Zero(3, 12);
    const Vec3d v = s.rot_.inverse() * gravity_obs_u_w_;
    obs.h_x_.block<3, 3>(0, 3) = SO3::hat(v);
    obs.residual_ = gravity_obs_u_b_ - v;
    obs.valid_ = true;
}

bool LaserMapping::RecoverPoseFromGap(double gap_dt) {
    if (recent_world_scans_.empty() || !scan_down_body_ || scan_down_body_->size() < 30 || !has_last_valid_pose_) {
        return false;
    }

    CloudPtr raw_target(new PointCloudType());
    CloudPtr raw_elev_target(new PointCloudType());
    for (const auto &rs : recent_world_scans_) {
        if (rs.world_cloud && !rs.world_cloud->empty()) {
            *raw_target += *rs.world_cloud;
        }
        if (rs.elev_world_cloud && !rs.elev_world_cloud->empty()) {
            *raw_elev_target += *rs.elev_world_cloud;
        }
    }
    CloudPtr coarse_target = VoxelGrid(raw_target, 0.50f);
    CloudPtr fine_target = VoxelGrid(raw_target, 0.30f);
    CloudPtr elev_target = raw_elev_target->empty() ? CloudPtr(new PointCloudType()) : VoxelGrid(raw_elev_target, 0.35f);
    if (coarse_target->size() < 50 || fine_target->size() < 50) {
        return false;
    }

    const NavState cur_state = kf_.GetX();
    SE3 T_bl(cur_state.offset_R_lidar_, cur_state.offset_t_lidar_);
    CloudPtr source_body(new PointCloudType());
    CloudPtr elev_source_body(new PointCloudType());
    pcl::transformPointCloud(*scan_down_body_, *source_body, T_bl.matrix().cast<float>());
    elev_source_body->reserve(scan_down_body_->size());
    for (size_t i = 0; i < scan_down_body_->size(); ++i) {
        if (scan_down_body_->points[i].z > 0.25f) {
            elev_source_body->points.push_back(source_body->points[i]);
        }
    }
    elev_source_body->width = elev_source_body->size();
    elev_source_body->height = 1;
    elev_source_body->is_dense = false;
    CloudPtr coarse_source = VoxelGrid(source_body, 0.50f);
    CloudPtr fine_source = VoxelGrid(source_body, 0.30f);
    CloudPtr elev_source = elev_source_body->empty() ? CloudPtr(new PointCloudType()) : VoxelGrid(elev_source_body, 0.35f);
    if (coarse_source->size() < 30 || fine_source->size() < 30) {
        return false;
    }
    const bool use_elev = (elev_target->size() >= 80 && elev_source->size() >= 30);

    bool has_rec_grav = false;
    bool has_soft_grav = false;
    bool rec_grav_low_dyn = false;
    Vec3d rec_u_b = Vec3d::UnitZ();
    Vec3d rec_u_w = Vec3d::UnitZ();
    if (p_imu_->HasValidMeanAcc() && !p_imu_->HasInternalImuGap() && p_imu_->GetLastHealthyImuCount() >= 15 &&
        cur_state.grav_.vec_.norm() > 1.0) {
        const Vec3d fb = p_imu_->GetLastMeanAccBody();
        if (std::abs(fb.norm() - G_m_s2) < 2.2) {
            rec_u_b = fb.normalized();
            rec_u_w = (-cur_state.grav_.vec_).normalized();
            has_rec_grav = true;
            has_soft_grav = true;
            rec_grav_low_dyn = (p_imu_->GetLastMeanGyroNorm() < 0.6 && std::abs(fb.norm() - G_m_s2) < 1.2);
        }
    }
    if (!has_rec_grav && p_imu_->GetLastHealthyImuCount() >= 4 && cur_state.grav_.vec_.norm() > 1.0) {
        const Vec3d fb = p_imu_->GetLastMeanAccBody();
        if (std::abs(fb.norm() - G_m_s2) < 1.6 && p_imu_->GetLastMeanGyroNorm() < 0.9) {
            rec_u_b = fb.normalized();
            rec_u_w = (-cur_state.grav_.vec_).normalized();
            has_soft_grav = true;
        }
    }
    auto level_pose_to_gravity = [&](const SE3 &p, double frac) -> SE3 {
        if (!has_soft_grav) {
            return p;
        }
        const Vec3d u_b_pred = p.so3().inverse() * rec_u_w;
        const Vec3d tilt = rec_u_b.cross(u_b_pred);
        const double sin_th = std::clamp(tilt.norm(), 0.0, 1.0);
        if (sin_th < 1e-6) {
            return p;
        }
        const double th = std::asin(sin_th);
        if (th > 35.0 * M_PI / 180.0) {
            return p;
        }
        return SE3(p.so3() * SO3::exp((tilt / sin_th) * (frac * th)), p.translation());
    };

    const Vec3d seed_vel = has_cruise_vel_ ? cruise_vel_ : last_valid_vel_;
    const double vel_dt = std::min(gap_dt, 5.0);
    const bool is_long_dual_blackout = (gap_dt > 1.0 && p_imu_->GetLastMaxImuGap() > 0.40);
    const bool is_med_dual_gap = (!is_long_dual_blackout && gap_dt > 0.55 && p_imu_->GetLastMaxImuGap() > 0.35);

    struct CoarseCand {
        double score = -1.0;
        Mat4f T = Mat4f::Identity();
        bool is_h0 = false;
        bool is_fwd = false;
    };
    auto mat_to_se3 = [](const Mat4f &m) -> std::pair<bool, SE3> {
        Mat4d Td = m.cast<double>();
        Eigen::JacobiSVD<Mat3d> svd(Td.block<3, 3>(0, 0), Eigen::ComputeFullU | Eigen::ComputeFullV);
        Mat3d R = svd.matrixU() * svd.matrixV().transpose();
        if (R.determinant() < 0) R.col(2) *= -1.0;
        Quatd q(R);
        q.normalize();
        const Vec3d t = Td.block<3, 1>(0, 3);
        if (!t.allFinite() || !std::isfinite(q.w()) || !std::isfinite(q.x()) || !std::isfinite(q.y()) ||
            !std::isfinite(q.z())) {
            return {false, SE3()};
        }
        return {true, SE3(q, t)};
    };

    CloudPtr aligned(new PointCloudType());
    double best_score = -1.0;
    std::vector<CoarseCand> top_cands;

    std::vector<SE3> seeds;
    const bool skip_zero_seed = (has_cruise_vel_ && cruise_vel_.norm() > 0.85 && gap_dt > 1.35);
    seeds.push_back(cur_state.GetPose());
    for (double scale : {1.0, 0.5, 0.0}) {
        if (scale == 0.0 && skip_zero_seed) continue;
        SE3 s = last_valid_lidar_pose_;
        s.translation() += seed_vel * (scale * vel_dt);
        if (has_soft_grav) s = level_pose_to_gravity(s, has_rec_grav ? 0.85 : 0.65);
        seeds.push_back(s);
    }
    if (gap_dt > 1.5) {
        SE3 s = last_valid_lidar_pose_;
        s.translation() += seed_vel * (1.5 * vel_dt);
        if (has_soft_grav) s = level_pose_to_gravity(s, has_rec_grav ? 0.85 : 0.65);
        seeds.push_back(s);
    }
    if (is_long_dual_blackout) {
        for (double deg : {-30.0, -15.0, 15.0, 30.0}) {
            const double rad = deg * M_PI / 180.0;
            const Mat3d Rz_full = Eigen::AngleAxisd(rad, Vec3d::UnitZ()).toRotationMatrix();
            const Mat3d Rz_half = Eigen::AngleAxisd(0.5 * rad, Vec3d::UnitZ()).toRotationMatrix();
            SE3 s(SO3(Rz_full * last_valid_lidar_pose_.so3().matrix()),
                  last_valid_lidar_pose_.translation() + Rz_half * (seed_vel * (0.95 * vel_dt)));
            if (has_soft_grav) s = level_pose_to_gravity(s, has_rec_grav ? 0.85 : 0.65);
            seeds.push_back(s);
        }
        for (double deg : {-75.0, -45.0, 45.0, 75.0}) {
            const double rad = deg * M_PI / 180.0;
            const Mat3d Rz_full = Eigen::AngleAxisd(rad, Vec3d::UnitZ()).toRotationMatrix();
            const Mat3d Rz_half = Eigen::AngleAxisd(0.5 * rad, Vec3d::UnitZ()).toRotationMatrix();
            SE3 s(SO3(Rz_full * last_valid_lidar_pose_.so3().matrix()),
                  last_valid_lidar_pose_.translation() + Rz_half * (seed_vel * (0.55 * vel_dt)));
            if (has_soft_grav) s = level_pose_to_gravity(s, has_rec_grav ? 0.85 : 0.65);
            seeds.push_back(s);
        }
    } else if (is_med_dual_gap) {
        for (double deg : {-25.0, -12.0, 12.0, 25.0}) {
            const double rad = deg * M_PI / 180.0;
            const Mat3d Rz_full = Eigen::AngleAxisd(rad, Vec3d::UnitZ()).toRotationMatrix();
            const Mat3d Rz_half = Eigen::AngleAxisd(0.5 * rad, Vec3d::UnitZ()).toRotationMatrix();
            SE3 s(SO3(Rz_full * last_valid_lidar_pose_.so3().matrix()),
                  last_valid_lidar_pose_.translation() + Rz_half * (seed_vel * (0.90 * vel_dt)));
            if (has_soft_grav) s = level_pose_to_gravity(s, has_rec_grav ? 0.85 : 0.65);
            seeds.push_back(s);
        }
    }

    pcl::NormalDistributionsTransform<PointType, PointType> ndt_coarse;
    ndt_coarse.setResolution(3.0);
    ndt_coarse.setStepSize(0.8);
    ndt_coarse.setTransformationEpsilon(0.05);
    ndt_coarse.setMaximumIterations(18);
    ndt_coarse.setInputTarget(coarse_target);
    ndt_coarse.setInputSource(coarse_source);

    std::vector<CoarseCand> coarse_cands;
    Mat4f best_T = seeds.front().matrix().cast<float>();
    for (size_t s_idx = 0; s_idx < seeds.size(); ++s_idx) {
        ndt_coarse.align(*aligned, seeds[s_idx].matrix().cast<float>());
        const double sc = ndt_coarse.getTransformationProbability();
        const Mat4f Tc = ndt_coarse.getFinalTransformation();
        coarse_cands.push_back({sc, Tc, s_idx == 0, s_idx == 1});
        if (sc > best_score) {
            best_score = sc;
            best_T = Tc;
        }
    }

    if (gap_dt > 1.5 && best_score < 2.0) {
        auto [ok_b, base_pose] = mat_to_se3(best_T);
        if (ok_b) {
            for (double deg : {-30.0, 30.0}) {
                const Mat3d Rz = Eigen::AngleAxisd(deg * M_PI / 180.0, Vec3d::UnitZ()).toRotationMatrix();
                SE3 perturbed(SO3(Rz * base_pose.so3().matrix()), base_pose.translation());
                ndt_coarse.align(*aligned, perturbed.matrix().cast<float>());
                const double sc = ndt_coarse.getTransformationProbability();
                const Mat4f Tc = ndt_coarse.getFinalTransformation();
                coarse_cands.push_back({sc, Tc, false, false});
                if (sc > best_score) {
                    best_score = sc;
                }
            }
        }
    }

    // Deduplicate coarse candidates, preserving H0 (cur_state) and H1 (full forward cruise_vel_)
    std::sort(coarse_cands.begin(), coarse_cands.end(),
              [](const CoarseCand &a, const CoarseCand &b) { return a.score > b.score; });
    auto try_add_cand = [&](const CoarseCand &cand) {
        auto [ok, pose_c] = mat_to_se3(cand.T);
        if (!ok) return;
        for (const auto &kept : top_cands) {
            auto [ok2, pose_k] = mat_to_se3(kept.T);
            if (!ok2) continue;
            const double dt_pos = (pose_c.translation() - pose_k.translation()).norm();
            const double dt_rot = (pose_c.so3().inverse() * pose_k.so3()).log().norm() * 180.0 / M_PI;
            if (dt_pos <= 1.0 && dt_rot <= 10.0) {
                return;
            }
        }
        top_cands.push_back(cand);
    };
    for (const auto &cand : coarse_cands) {
        if (cand.is_h0) {
            try_add_cand(cand);
            break;
        }
    }
    for (const auto &cand : coarse_cands) {
        if (cand.is_fwd) {
            try_add_cand(cand);
            break;
        }
    }
    const size_t max_top_cands = is_long_dual_blackout ? 5 : (is_med_dual_gap ? 4 : 3);
    for (const auto &cand : coarse_cands) {
        if (top_cands.size() >= max_top_cands) break;
        try_add_cand(cand);
    }

    const double max_disp = std::max(6.0, 4.5 * gap_dt);
    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(fine_target);
    pcl::KdTreeFLANN<PointType> kdtree_elev;
    if (use_elev) {
        kdtree_elev.setInputCloud(elev_target);
    }
    std::vector<int> nn_idx(1);
    std::vector<float> nn_sq_dist(1);

    bool found_winner = false;
    double best_geom_score = -1.0;
    double win_overlap = 0.0;
    double win_rmse = 0.0;
    double win_disp = 0.0;
    double win_coarse_score = 0.0;
    double win_grav_tilt = 0.0;
    SE3 win_pose;
    const double max_tilt_from_last = 9.5;
    const double max_grav_tilt = 11.5;

    for (const auto &cand : top_cands) {
        Mat4f T_ref = cand.T;
        for (double res : {1.5, 0.8}) {
            pcl::NormalDistributionsTransform<PointType, PointType> ndt;
            ndt.setResolution(res);
            ndt.setStepSize(0.6);
            ndt.setTransformationEpsilon(0.02);
            ndt.setMaximumIterations(20);
            if (res >= 1.2) {
                ndt.setInputTarget(coarse_target);
                ndt.setInputSource(coarse_source);
            } else {
                ndt.setInputTarget(fine_target);
                ndt.setInputSource(fine_source);
            }
            ndt.align(*aligned, T_ref);
            T_ref = ndt.getFinalTransformation();
        }
        {
            pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
            gicp.setMaxCorrespondenceDistance(0.90);
            gicp.setMaximumIterations(15);
            gicp.setTransformationEpsilon(1e-3);
            gicp.setEuclideanFitnessEpsilon(1e-3);
            gicp.setInputTarget(fine_target);
            gicp.setInputSource(fine_source);
            gicp.align(*aligned, T_ref);
            if (gicp.hasConverged()) {
                T_ref = gicp.getFinalTransformation();
            }
        }

        auto [ok, T_cand] = mat_to_se3(T_ref);
        if (!ok) continue;

        const double disp = (T_cand.translation() - last_valid_lidar_pose_.translation()).norm();
        if (disp > max_disp) continue;

        // Reject candidates with excessive roll/pitch tilt relative to gravity and last valid pose.
        // Compute grav_tilt first so candidates recovering back toward level are not falsely rejected.
        double grav_tilt_deg = 0.0;
        if (has_soft_grav) {
            const Vec3d u_b_cand = T_cand.so3().inverse() * rec_u_w;
            const double rp_cos = std::clamp(rec_u_b.dot(u_b_cand), -1.0, 1.0);
            grav_tilt_deg = std::acos(rp_cos) * 180.0 / M_PI;
            if (has_rec_grav && grav_tilt_deg > max_grav_tilt) {
                LOG(WARNING) << "Gap recovery candidate rejected: grav_tilt=" << grav_tilt_deg
                             << " deg > " << max_grav_tilt << " deg";
                continue;
            }
        }
        const Vec3d u_last = last_valid_lidar_pose_.so3() * Vec3d::UnitZ();
        const Vec3d u_cand = T_cand.so3() * Vec3d::UnitZ();
        const double tlast_cos = std::clamp(u_last.dot(u_cand), -1.0, 1.0);
        const double tilt_from_last_deg = std::acos(tlast_cos) * 180.0 / M_PI;
        const double eff_max_tilt_from_last = (has_soft_grav && grav_tilt_deg <= 6.5) ? 12.5 : max_tilt_from_last;
        if (tilt_from_last_deg > eff_max_tilt_from_last) {
            LOG(WARNING) << "Gap recovery candidate rejected: tilt_from_last=" << tilt_from_last_deg
                         << " deg > " << eff_max_tilt_from_last << " deg";
            continue;
        }

        CloudPtr aligned_fine(new PointCloudType());
        pcl::transformPointCloud(*fine_source, *aligned_fine, T_cand.matrix().cast<float>());
        int inliers_45 = 0;
        int inliers_55 = 0;
        double sum_d2_45 = 0.0;
        const float r45_sq = 0.45f * 0.45f;
        const float r55_sq = 0.55f * 0.55f;
        for (const auto &pt : aligned_fine->points) {
            if (kdtree.nearestKSearch(pt, 1, nn_idx, nn_sq_dist) > 0) {
                if (nn_sq_dist[0] <= r55_sq) {
                    inliers_55++;
                }
                if (nn_sq_dist[0] <= r45_sq) {
                    inliers_45++;
                    sum_d2_45 += nn_sq_dist[0];
                }
            }
        }
        const double denom = static_cast<double>(aligned_fine->size());
        const double ov_45 = static_cast<double>(inliers_45) / denom;
        const double ov_55 = static_cast<double>(inliers_55) / denom;
        const double rmse_45 = inliers_45 > 0 ? std::sqrt(sum_d2_45 / inliers_45) : 1.0;
        const double min_ov55 = is_long_dual_blackout ? 0.45 : (is_med_dual_gap ? 0.52 : 0.58);
        const double max_rmse45 = is_long_dual_blackout ? 0.30 : (is_med_dual_gap ? 0.26 : 0.24);
        if (ov_55 < min_ov55 || rmse_45 > max_rmse45) {
            continue;
        }

        double elev_term = 0.0;
        if (use_elev) {
            CloudPtr aligned_elev(new PointCloudType());
            pcl::transformPointCloud(*elev_source, *aligned_elev, T_cand.matrix().cast<float>());
            int einliers = 0;
            double esum_d2 = 0.0;
            for (const auto &pt : aligned_elev->points) {
                if (kdtree_elev.nearestKSearch(pt, 1, nn_idx, nn_sq_dist) > 0 && nn_sq_dist[0] <= r45_sq) {
                    einliers++;
                    esum_d2 += nn_sq_dist[0];
                }
            }
            const double eov_45 = static_cast<double>(einliers) / static_cast<double>(aligned_elev->size());
            const double ermse_45 = einliers > 0 ? std::sqrt(esum_d2 / einliers) : 1.0;
            elev_term = 0.4 * (eov_45 / (ermse_45 + 0.05));
        }
        const double tilt_pen = has_soft_grav ? (0.09 * grav_tilt_deg) : (0.04 * tilt_from_last_deg);
        double undertravel_pen = 0.0;
        if (has_cruise_vel_ && cruise_vel_.norm() > 0.65 && gap_dt > 0.85) {
            const double expected_disp = std::min(cruise_vel_.norm() * vel_dt, max_disp);
            if (expected_disp > 1.2 && disp < 0.45 * expected_disp) {
                undertravel_pen = 0.60 * (1.0 - disp / (0.45 * expected_disp));
            }
        }
        const double gscore = (ov_45 / (rmse_45 + 0.05)) + elev_term - tilt_pen - undertravel_pen;
        if (gscore > best_geom_score) {
            best_geom_score = gscore;
            win_overlap = ov_55;
            win_rmse = rmse_45;
            win_disp = disp;
            win_coarse_score = cand.score;
            win_grav_tilt = grav_tilt_deg;
            win_pose = T_cand;
            found_winner = true;
        }
    }

    if (!found_winner) {
        LOG(WARNING) << "Gap recovery rejected: no valid candidate (gap=" << gap_dt
                     << "s, best_coarse=" << best_score << ")";
        return false;
    }

    auto eval_fine_pose = [&](const SE3 &pose) -> std::pair<double, double> {
        CloudPtr af(new PointCloudType());
        pcl::transformPointCloud(*fine_source, *af, pose.matrix().cast<float>());
        int inl45 = 0, inl55 = 0;
        double sd45 = 0.0;
        const float r45 = 0.45f * 0.45f;
        const float r55 = 0.55f * 0.55f;
        for (const auto &pt : af->points) {
            if (kdtree.nearestKSearch(pt, 1, nn_idx, nn_sq_dist) > 0) {
                if (nn_sq_dist[0] <= r55) inl55++;
                if (nn_sq_dist[0] <= r45) {
                    inl45++;
                    sd45 += nn_sq_dist[0];
                }
            }
        }
        const double dn = static_cast<double>(af->size());
        return {inl55 / dn, inl45 > 0 ? std::sqrt(sd45 / inl45) : 1.0};
    };

    // Gravity-reseeded 0.45m GICP polish if winner has notable gravity tilt
    if (has_soft_grav && win_grav_tilt > 2.0) {
        const SE3 g_seed = level_pose_to_gravity(win_pose, 0.70);
        pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp_g;
        gicp_g.setMaxCorrespondenceDistance(0.45);
        gicp_g.setMaximumIterations(15);
        gicp_g.setTransformationEpsilon(1e-4);
        gicp_g.setEuclideanFitnessEpsilon(1e-4);
        gicp_g.setInputTarget(fine_target);
        gicp_g.setInputSource(fine_source);
        gicp_g.align(*aligned, g_seed.matrix().cast<float>());
        if (gicp_g.hasConverged()) {
            auto [ok_pol, T_pol] = mat_to_se3(gicp_g.getFinalTransformation());
            if (ok_pol) {
                const double pol_disp = (T_pol.translation() - last_valid_lidar_pose_.translation()).norm();
                const Vec3d u_last = last_valid_lidar_pose_.so3() * Vec3d::UnitZ();
                const Vec3d u_pol = T_pol.so3() * Vec3d::UnitZ();
                const double pol_tlast_deg = std::acos(std::clamp(u_last.dot(u_pol), -1.0, 1.0)) * 180.0 / M_PI;
                const Vec3d u_b_pol = T_pol.so3().inverse() * rec_u_w;
                const double pol_gdeg = std::acos(std::clamp(rec_u_b.dot(u_b_pol), -1.0, 1.0)) * 180.0 / M_PI;
                const double eff_pol_tlast = (pol_gdeg <= 6.5) ? 12.5 : max_tilt_from_last;
                if (pol_disp <= max_disp && pol_tlast_deg <= eff_pol_tlast &&
                    (!has_rec_grav || pol_gdeg <= max_grav_tilt) && pol_gdeg <= win_grav_tilt - 0.8) {
                    const auto [pol_ov55, pol_rmse45] = eval_fine_pose(T_pol);
                    if (pol_ov55 >= win_overlap - 0.06 && pol_rmse45 <= win_rmse + 0.02) {
                        win_pose = T_pol;
                        win_disp = pol_disp;
                        win_overlap = pol_ov55;
                        win_rmse = pol_rmse45;
                        win_grav_tilt = pol_gdeg;
                    }
                }
            }
        }
    }

    // Standard final fine GICP polish on the winning candidate
    {
        pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp_polish;
        gicp_polish.setMaxCorrespondenceDistance(0.45);
        gicp_polish.setMaximumIterations(15);
        gicp_polish.setTransformationEpsilon(1e-4);
        gicp_polish.setEuclideanFitnessEpsilon(1e-4);
        gicp_polish.setInputTarget(fine_target);
        gicp_polish.setInputSource(fine_source);
        gicp_polish.align(*aligned, win_pose.matrix().cast<float>());
        if (gicp_polish.hasConverged()) {
            auto [ok_pol, T_pol] = mat_to_se3(gicp_polish.getFinalTransformation());
            if (ok_pol) {
                const double pol_disp = (T_pol.translation() - last_valid_lidar_pose_.translation()).norm();
                const Vec3d u_last = last_valid_lidar_pose_.so3() * Vec3d::UnitZ();
                const Vec3d u_pol = T_pol.so3() * Vec3d::UnitZ();
                const double pol_tlast_deg = std::acos(std::clamp(u_last.dot(u_pol), -1.0, 1.0)) * 180.0 / M_PI;
                bool pol_grav_ok = true;
                double pol_gdeg = 0.0;
                if (has_soft_grav) {
                    const Vec3d u_b_pol = T_pol.so3().inverse() * rec_u_w;
                    pol_gdeg = std::acos(std::clamp(rec_u_b.dot(u_b_pol), -1.0, 1.0)) * 180.0 / M_PI;
                    if (has_rec_grav) {
                        pol_grav_ok = (pol_gdeg <= max_grav_tilt);
                    }
                }
                const double eff_pol_tlast = (has_soft_grav && pol_gdeg <= 6.5) ? 12.5 : max_tilt_from_last;
                if (pol_disp <= max_disp && pol_tlast_deg <= eff_pol_tlast && pol_grav_ok) {
                    win_pose = T_pol;
                    win_disp = pol_disp;
                    if (has_soft_grav) {
                        win_grav_tilt = pol_gdeg;
                    }
                }
            }
        }
    }

    SE3 T_rec = win_pose;
    if (rec_grav_low_dyn) {
        T_rec = level_pose_to_gravity(T_rec, 0.25);
    }
    NavState st = kf_.GetX();
    st.SetPose(T_rec);
    const double dt_v = std::clamp(gap_dt, 0.3, 6.0);
    Vec3d v_est = (T_rec.translation() - last_valid_lidar_pose_.translation()) / dt_v;
    if (v_est.norm() > 3.0) {
        v_est = v_est.normalized() * 3.0;
    }
    st.vel_ = v_est;
    const Vec3d bg_init = p_imu_->GetInitGyrBias();
    for (int axis = 0; axis < 3; ++axis) {
        st.bg_[axis] = std::clamp(st.bg_[axis], bg_init[axis] - 0.004, bg_init[axis] + 0.004);
        st.ba_[axis] = std::clamp(st.ba_[axis], -0.15, 0.15);
    }

    auto P = kf_.GetP();
    for (int b : {0, 3, 12, 15, 18}) {
        P.middleRows<3>(b).setZero();
        P.middleCols<3>(b).setZero();
    }
    P.block<3, 3>(0, 0).diagonal().setConstant(0.09);
    P.block<3, 3>(3, 3).diagonal().setConstant(0.01);
    P.block<3, 3>(12, 12).diagonal().setConstant(0.35);
    P.block<3, 3>(15, 15).diagonal().setConstant(1e-6);
    P.block<3, 3>(18, 18).diagonal().setConstant(1e-5);

    kf_.ChangeX(st);
    kf_.ChangeP(P);
    state_point_ = st;
    LOG(INFO) << "Gap recovery succeeded (gap=" << gap_dt << "s, disp=" << win_disp << "m, overlap55=" << win_overlap
              << ", rmse45=" << win_rmse << ", coarse_score=" << win_coarse_score << ")";
    return true;
}

///////////////////////////  private method /////////////////////////////////////////////////////////////////////

CloudPtr LaserMapping::GetGlobalMap(bool use_lio_pose, bool use_voxel, float res) {
    CloudPtr global_map(new PointCloudType);

    for (auto &kf : all_keyframes_) {
        CloudPtr cloud = kf->GetCloud();

        CloudPtr cloud_filter(new PointCloudType);

        if (use_voxel) {
            cloud_filter = VoxelGrid(cloud, res);

        } else {
            cloud_filter = cloud;
        }

        CloudPtr cloud_trans(new PointCloudType);

        if (use_lio_pose) {
            pcl::transformPointCloud(*cloud_filter, *cloud_trans, kf->GetLIOPose().matrix());
        } else {
            pcl::transformPointCloud(*cloud_filter, *cloud_trans, kf->GetOptPose().matrix());
        }

        *global_map += *cloud_trans;

        LOG(INFO) << "kf " << kf->GetID() << ", pose: " << kf->GetOptPose().translation().transpose();
    }

    CloudPtr global_map_filtered(new PointCloudType);
    if (use_voxel) {
        global_map_filtered = VoxelGrid(global_map, res);
    } else {
        global_map_filtered = global_map;
    }

    global_map_filtered->is_dense = false;
    global_map_filtered->height = 1;
    global_map_filtered->width = global_map_filtered->size();

    LOG(INFO) << "global map: " << global_map_filtered->size();

    return global_map_filtered;
}

void LaserMapping::SaveMap() {
    /// 保存地图
    auto global_map = GetGlobalMap(true);

    pcl::io::savePCDFileBinaryCompressed("./data/lio.pcd", *global_map);

    LOG(INFO) << "lio map is saved to ./data/lio.pcd";
}

CloudPtr LaserMapping::GetRecentCloud() {
    if (lidar_buffer_.empty()) {
        return nullptr;
    }

    return lidar_buffer_.front();
}

}  // namespace lightning
