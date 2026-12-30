#include <pcl/common/transforms.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <chrono>
#include <optional>

#include "common/options.h"
#include "core/lightning_math.hpp"
#include "laser_mapping.h"
#include "core/lio/imu_processing.hpp"
#include "core/lio/interrupted_sweep.h"
#include "core/lio/surface_patch.hpp"
#include "core/lio/force_direction.hpp"
#include "core/lio/turn_integrator.hpp"
#include "core/lio/scan_phase.hpp"
#include "rate_history.h"
#include "ray_proposal.h"
#include "fragment_gravity.h"
#include "inertial_frame.h"
#include "core/lio/directional_update.hpp"
#include "core/lio/parallax.hpp"
#include "ui/pangolin_window.h"
#include "wrapper/ros_utils.h"
#include "utils/console.h"
#include "utils/pointcloud_utils.h"

namespace lightning {

NavState LaserMapping::GetIMUState() const {
    if (predictor_valid_) {
        return ReportState(kf_imu_.GetX());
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
    eskf_options.epsi_ = 1e-3 * Eigen::Matrix<double, 23, 1>::Ones();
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
        fasterlio::NUM_MAX_ITERATIONS = yaml["fasterlio"]["max_iteration"].as<int>();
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
        if (preprocess_->PointFilterNum() < 1 || preprocess_->NumScans() < 1) {
            LOG(ERROR) << "Invalid LiDAR sampling or line count";
            return false;
        }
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

namespace {
// Timing, previous raw sweeps and motion history belong to one estimator.
struct TrajectoryImu final : ImuProcess {
    lio::ForceDirection direction;
    lio::TurnIntegrator turn;
    lio::ScanPhase phase;
    lio::RateHistory rate_history;
    lio::RayProposal rays;
    lio::FragmentGravity gravity;
    lio::InertialFrame frame;
    bool gravity_initialised = false;
    double startup_tail = 0.;
};
}  // namespace

NavState LaserMapping::ReportState(const NavState &s) const {
    return static_cast<const TrajectoryImu &>(*p_imu_).frame.Project(s);
}

LaserMapping::LaserMapping(Options options) : options_(options) {
    preprocess_.reset(new PointCloudPreprocess());
    p_imu_.reset(new TrajectoryImu());
}

void LaserMapping::PredictImu(const IMU &imu) {
    if (!predictor_valid_) return;
    const double stamp = static_cast<TrajectoryImu &>(*p_imu_).phase.Time(imu.timestamp);
    const double dt = stamp - kf_imu_.GetX().timestamp_;
    if (dt <= 0) return;
    if (dt > ImuProcess::max_sample_gap_) {
        predictor_valid_ = false;
        return;
    }
    kf_imu_.Predict(dt, p_imu_->Q_, imu.angular_velocity, imu.linear_acceleration * p_imu_->AccScale());
    kf_imu_.SetTime(stamp);
}

// A single bad timestamp must not close a waiting scan or advance the
// monotonicity check for subsequent packets. Keep one observation per stream
// beyond an outage, until its successor or the other sensor supports it.
// No wall clock or replay clock is involved. All calls hold mtx_buffer_.
bool LaserMapping::NeedsSupport(double stamp) const {
    return stamp > std::max(last_timestamp_imu_, last_scan_end_) + kOutage;
}

bool LaserMapping::ProcessIMU(const lightning::IMUPtr &imu) {
    UL lock(mtx_buffer_);
    if (!imu || !std::isfinite(imu->timestamp) || !imu->angular_velocity.allFinite() ||
        !imu->linear_acceleration.allFinite()) {
        LOG(WARNING) << "Discard invalid IMU sample";
        return false;
    }
    if (imu->timestamp <= last_timestamp_imu_) {
        LOG(WARNING) << "Discard non-advancing IMU, dt: " << imu->timestamp - last_timestamp_imu_;
        return false;
    }
    if (pending_imu_) {
        if (imu->timestamp > pending_imu_->timestamp) {
            AdmitImu(pending_imu_);
        } else {
            LOG(WARNING) << "Discard unsupported forward IMU time: " << std::setprecision(17) << pending_imu_->timestamp;
        }
        pending_imu_.reset();
    }
    if (pending_scan_.cloud && std::abs(imu->timestamp - pending_scan_.end) <= kOutage) {
        AdmitScan(pending_scan_);
        pending_scan_ = {};
    }
    if (NeedsSupport(imu->timestamp)) {
        pending_imu_ = imu;
        return false;
    }
    AdmitImu(imu);
    return true;
}

void LaserMapping::AdmitImu(const lightning::IMUPtr &imu) {
    if (predictor_valid_) {
        PredictImu(*imu);
        if (predictor_valid_ && ui_) ui_->UpdateNavState(GetIMUState());
    }
    last_timestamp_imu_ = imu->timestamp;
    imu_buffer_.emplace_back(imu);
    if (imu_buffer_.size() > 2000) {
        imu_buffer_.pop_front();
        LOG(ERROR) << "IMU synchronization queue overflow: check LiDAR input and timestamps";
    }
}

bool LaserMapping::Next(bool &updated, bool flush) {
    if (!SyncPackages(flush)) return false;
    const auto start = std::chrono::steady_clock::now();
    downsampled_ = 0;
    updated = RunSynchronized(measures_);
    if (timing_enabled_) {
        const auto finish = std::chrono::steady_clock::now();
        LOG(INFO) << std::setprecision(17) << "FRONT_INTERVAL " << measures_.lidar_end_time_ << " "
                  << std::chrono::duration_cast<std::chrono::nanoseconds>(start.time_since_epoch()).count() << " "
                  << std::chrono::duration_cast<std::chrono::nanoseconds>(finish.time_since_epoch()).count() << " "
                  << (measures_.scan_ ? measures_.scan_->size() : 0) << " " << downsampled_ << " " << updated;
    }
    return true;
}

bool LaserMapping::Run(bool quiet_sync) {
    bool updated = false;
    if (!Next(updated) && !quiet_sync) LOG(INFO) << "Waiting for synchronized LiDAR/IMU input";
    return updated;
}

bool LaserMapping::RunSynchronized(const MeasureGroup& input) {
    measures_ = input;
    lidar_end_time_ = measures_.lidar_end_time_;
    auto& auxiliary = static_cast<TrajectoryImu &>(*p_imu_);
    const bool supported = !kf_.ConstantVelocity() && !extrinsic_est_en_ &&
        preprocess_->GetLidarType() == LidarType::ROBOSENSE &&
        (!enable_skip_lidar_ || skip_lidar_num_ == 1 || skip_lidar_num_ == 2);
    if (supported && !flg_first_scan_ && enable_skip_lidar_ && skip_lidar_num_ == 2 &&
        skip_lidar_cnt_ == 1 && !measures_.motion_ && measures_.imu_.empty() &&
        auxiliary.rate_history.EmptySince(state_point_.timestamp_)) {
        measures_.motion_ = auxiliary.rays.Measure(state_point_.timestamp_, lidar_end_time_);
    }
    // Snapshot before ImuProcess sorts and deskews the shared cloud in place.
    if (input_callback_) input_callback_(measures_);

    /// IMU process, kf prediction, undistortion
    const bool imu_was_initialized = p_imu_->IsIMUInited();
    if (!kf_.ConstantVelocity()) {
        auto &reading = static_cast<TrajectoryImu &>(*p_imu_).direction;
        if (imu_was_initialized && !flg_first_scan_ && !reading.HasReference()) {
            reading.SetInitialFrame(kf_.GetX().timestamp_, kf_.GetX().rot_.matrix());
            if (reading.HasReference()) LOG(INFO) << "INERTIAL_STATIC_REFERENCE " << lidar_end_time_;
        }
        const Vec3d bias = imu_was_initialized ? kf_.GetX().bg_ : Vec3d::Zero();
        for (const auto &sample : measures_.imu_) {
            reading.Push(sample->timestamp, sample->angular_velocity, sample->linear_acceleration, bias);
            static_cast<TrajectoryImu &>(*p_imu_).turn.Push(sample->timestamp, sample->angular_velocity);
            if (supported) auxiliary.rate_history.Push(sample->timestamp, sample->angular_velocity);
        }
    }
    if (supported) {
        if (!auxiliary.gravity_initialised) {
            auxiliary.gravity = lio::FragmentGravity(enable_skip_lidar_ && skip_lidar_num_ == 2 ? 5 : 10);
            auxiliary.gravity_initialised = true;
        }
        for (const auto &point : measures_.imu_)
            auxiliary.gravity.push(point->timestamp, point->linear_acceleration);
    }
    const auto integrate_frame = [&]() {
        if (!supported) return;
        const auto &s = state_point_;
        const auto block = auxiliary.gravity.commit(lidar_end_time_, s.vel_,
            Eigen::Quaterniond(s.rot_.matrix()), s.grav_.vec_);
        auxiliary.frame.Advance(s, block.estimate);
        if (timing_enabled_) LOG(INFO) << std::setprecision(17) << "LOCAL_FRAME " << lidar_end_time_ << " "
                  << s.pos_.transpose() << " " << s.rot_.unit_quaternion().coeffs().transpose() << " "
                  << s.vel_.transpose() << " " << s.grav_.vec_.transpose() << " "
                  << block.support << " " << block.fresh << " " << block.estimate.transpose() << " "
                  << auxiliary.frame.Tilt().transpose();
    };
    // Detect the gap between actual sweeps before intentional decimation.
    // Keep it pending through skipped slots and rejected proposals.
    const double gap = measures_.lidar_begin_time_ - kf_.GetX().timestamp_;
    if (!flg_first_scan_ && gap > kOutage) {
        LOG(WARNING) << "Interrupted LiDAR stream, gap: " << gap;
        lidar_outage_ = true;
    }
    CloudPtr proposal;
    p_imu_->Process(measures_, kf_, scan_undistort_, &proposal);
    if (proposal && !flg_first_scan_) {
        uncovered_ += p_imu_->MissingTime();
        // The deskewer may see an old IMU gap straddling the last accepted
        // LiDAR fix. Its proposal is still unverified. Keep only an independent
        // predictor that has reached this scan via bounded steps from that fix.
        predictor_valid_ = predictor_valid_ && kf_imu_.GetX().timestamp_ >= lidar_end_time_;
        scan_undistort_ = std::move(proposal);
    }

    if (!scan_undistort_ || scan_undistort_->empty()) {
        fragment_.Reset();
        if (imu_was_initialized) predictor_valid_ = false;
        if (imu_was_initialized) LOG(WARNING) << "No point, skip this scan!";
        else LOG(INFO) << "Initializing IMU; waiting for the first deskewed scan";
        return false;
    }

    /// the first scan
    auto &history = static_cast<TrajectoryImu &>(*p_imu_).rate_history;
    if (flg_first_scan_) {
        history.Close(lidar_end_time_);
        LOG(INFO) << "first scan pts: " << scan_undistort_->size();

        state_point_ = kf_.GetX();
        scan_down_world_->resize(scan_undistort_->size());
        for (int i = 0; i < scan_undistort_->size(); i++) {
            PointBodyToWorld(scan_undistort_->points[i], scan_down_world_->points[i]);
        }
        ivox_->AddPoints(scan_down_world_->points);

        first_lidar_time_ = measures_.lidar_end_time_;
        state_point_.timestamp_ = lidar_end_time_;
        integrate_frame();
        flg_first_scan_ = false;
        RememberScan();
        UpdateIMUPrediction();
        return true;
    }

    if (enable_skip_lidar_) {
        skip_lidar_cnt_++;
        skip_lidar_cnt_ = skip_lidar_cnt_ % skip_lidar_num_;

        // A missing absolute pose does not preclude observing relative motion
        // between adjacent short fragments. Join checks the two acquisition
        // intervals, so a packet from before a LiDAR interruption is excluded.
        if (preprocess_->GetLidarType() == LidarType::AVIA) {
            const auto &x = kf_.GetX();
            const SE3 pose = x.GetPose() * SE3(x.offset_R_lidar_, x.offset_t_lidar_);
            if (skip_lidar_cnt_ != 0) {
                fragment_.Stage(scan_undistort_, pose, measures_.lidar_begin_time_, lidar_end_time_);
            } else if (fragment_.Join(scan_undistort_, pose, measures_.lidar_begin_time_, lidar_end_time_)) {
                LOG(INFO) << std::setprecision(17) << "COMBINE_FRAGMENT " << lidar_end_time_ << " "
                          << measures_.scan_->size() << " " << scan_undistort_->size();
            }
        } else {
            fragment_.Reset();
        }

        if (skip_lidar_cnt_ != 0) {
            LOG(INFO) << "DECIMATE_SCAN " << std::setprecision(17) << lidar_end_time_;
            /// 更新UI中的内容
            if (ui_ && !NeedsVerification()) {
                const auto projected = ReportState(kf_.GetX());
                ui_->UpdateNavState(projected);
                ui_->UpdateScan(scan_undistort_, projected.GetPose());
            }

            return false;
        }
    }

    const auto rate_step = history.Close(lidar_end_time_);
    const bool interrupted = supported && auxiliary.gravity.Interrupted(lidar_end_time_);
    if (timing_enabled_ && rate_step.available) {
        LOG(INFO) << std::setprecision(17) << "RATE_HISTORY " << rate_step.start << " " << rate_step.end << " "
                  << rate_step.n << " " << rate_step.previous << " " << rate_step.present << " "
                  << rate_step.dimension << " " << rate_step.weight << " " << rate_step.leverage << " "
                  << rate_step.rotation.coeffs().transpose() << " " << rate_step.covariance.diagonal().transpose();
    }

    flg_EKF_inited_ = (measures_.lidar_begin_time_ - first_lidar_time_) >= fasterlio::INIT_TIME;

    const NavState prior = kf_.GetX();
    const ESKF::CovType covariance = kf_.GetP();
    const double elapsed = lidar_end_time_ - state_point_.timestamp_;
    const bool recovering = NeedsVerification();
    const auto fail = [&](const char *reason) {
        recovery_map_.reset();
        kf_.ChangeX(prior);
        kf_.ChangeP(covariance);
        predictor_valid_ = false;
        ++rejected_;
        LOG(WARNING) << std::setprecision(17) << "REJECT_SCAN " << lidar_end_time_ << " " << reason
                     << " count=" << rejected_ << " missing=" << uncovered_ << " support=" << effect_feat_num_
                     << " held=" << held_inliers_ << "/" << held_count_;
        scan_undistort_.reset();
        return false;
    };
    effect_feat_num_ = held_count_ = held_inliers_ = 0;
    // Use the first actual ray, including negative relative times from
    // combined or overlapping packets. The input is ordered by acquisition.
    const double first_ray = measures_.lidar_begin_time_ + scan_undistort_->front().timestamp * .001;
    const bool align = lidar_outage_ || (uncovered_ > .125 && elapsed > .25) || (uncovered_ > 0 && rejected_ > 0) ||
                       lio::InterruptedSweep::GapBeforeRays(*p_imu_, first_ray, uncovered_);
    if (align) {
        if (rejected_ > 3 && rejected_ % 4 != 0) return fail("await_reacquisition");
        if (!Reacquire(elapsed)) return fail("ambiguous_reacquisition");
    }
    const NavState predicted = kf_.GetX();
    continuous_ = !align && !rejected_ && uncovered_ >= lio::InterruptedSweep::min_span && elapsed <= .25;
    motion_points_ = 0;
    std::optional<lio::InterruptedSweep> sweep;
    // Do not allow one match against extrapolated data to establish its own
    // reference. The complete update is reversible until the independent check.
    bool matched = false;
    int cur_pts = 0;
    Timer::Evaluate([&]() {
        const auto sample = [&](float leaf) {
            return continuous_ ? lio::TimedVoxels(scan_undistort_, leaf) : VoxelGrid(scan_undistort_, leaf);
        };
        scan_down_body_ = sample(voxel_scan_.getLeafSize()[0]);
        if (scan_down_body_->size() < 160 && scan_down_body_->size() * 10 < scan_undistort_->size())
            scan_down_body_ = sample(0.1f);
        cur_pts = static_cast<int>(scan_down_body_->size());
        downsampled_ = cur_pts;
        if (cur_pts < 12) return;
        scan_down_world_->resize(cur_pts);
        neighborhoods_.resize(cur_pts);
        nearest_points_.resize(cur_pts);
        residuals_.resize(cur_pts);
        point_selected_surf_.resize(cur_pts);
        plane_coef_.resize(cur_pts);
        if (continuous_) {
            sweep.emplace(*ivox_, *p_imu_, predicted, measures_.lidar_begin_time_, uncovered_, *scan_down_body_, progress_,
                          *scan_undistort_);
            motion_points_ = sweep->FittedPrefix();
            coast_pose_ = sweep->Origin();
            matched_progress_.resize(progress_.size());
        }
        const SO3 *initial = sweep ? sweep->Seed() : nullptr;
        std::optional<SO3> ray_seed;
        if (sweep && interrupted && rate_step.available && rate_step.present &&
            rate_step.start == state_point_.timestamp_) {
            const auto &old = initial ? *initial : prior.rot_;
            ray_seed = state_point_.rot_ * SO3(rate_step.rotation);
            LOG(INFO) << std::setprecision(17) << "RATE_SEED " << lidar_end_time_ << " "
                      << (state_point_.rot_.inverse() * old).log().transpose() << " "
                      << (state_point_.rot_.inverse() * prior.rot_).log().transpose() << " "
                      << (old.inverse() * *ray_seed).log().norm() << " " << uncovered_;
            initial = &*ray_seed;
        }
        // This branch only chooses the initial rotation. The prediction, covariance,
        // held-out point tests and map insertion policy stay with the native filter.
        if (sweep && !rate_step.present && rate_step.start == state_point_.timestamp_ &&
            rate_step.end == lidar_end_time_ && interrupted && measures_.motion_) {
            const auto pose = lio::RayProposal::Seed(*measures_.motion_, state_point_, prior);
            if (pose) {
                const auto &old = initial ? *initial : prior.rot_;
                ray_seed = *pose;
                LOG(INFO) << std::setprecision(17) << "RAY_START " << lidar_end_time_ << " "
                          << (state_point_.rot_.inverse() * *ray_seed).log().transpose() << " "
                          << (state_point_.rot_.inverse() * old).log().transpose() << " "
                          << (state_point_.rot_.inverse() * prior.rot_).log().transpose() << " " << uncovered_;
                initial = &*ray_seed;
            } else {
                LOG(INFO) << std::setprecision(17) << "RAY_UNAVAILABLE " << lidar_end_time_;
            }
        }
        matched = kf_.Update(ESKF::ObsType::LIDAR, 1e-3, initial);
    }, "IEKF Solve and Update");
    recovery_map_.reset();
    if (!matched) return fail("invalid_update");

    const auto &result = kf_.GetX();
    const SE3 delta = predicted.GetPose().inverse() * result.GetPose();
    const double jump = delta.translation().norm();
    const double angle = delta.so3().log().norm();
    const double median = kf_.MedianPlaneError();
    const double support = double(effect_feat_num_) / std::max(1, cur_pts - motion_points_ - held_count_);
    const double held = double(held_inliers_) / std::max(held_count_, 1);
    if (kf_.ConstantVelocity() && !corr_norm_.empty()) {
        Mat3d info = Mat3d::Zero();
        size_t close = 0;
        for (size_t j = 0; j < corr_norm_.size(); ++j) {
            const auto n = corr_norm_[j].head<3>().cast<double>().eval();
            info.noalias() += n * n.transpose();
            if (corr_pts_[j].head<3>().squaredNorm() < 1.) ++close;
        }
        Eigen::SelfAdjointEigenSolver<Mat3d> eig(info / corr_norm_.size(), Eigen::EigenvaluesOnly);
        LOG(INFO) << "MATCH_DIRECTIONS " << eig.eigenvalues().transpose()
                  << " " << close << " " << corr_norm_.size();
    }
    LOG(INFO) << "delta norm: " << jump << ", " << angle * 180 / M_PI;
    LOG(INFO) << "MATCH_QUALITY " << support << " " << median << " " << held << " " << kf_.GetIterations();
    if (effect_feat_num_ < 12 || support < .025 || median > .16 || angle > .55 || jump > 1.5)
        return fail("weak_geometry");
    if (recovering && (held_inliers_ < 8 || held < .07 || median > .09 || support < .085))
        return fail("held_out");
    if (!std::isfinite(result.vel_.norm()) || result.vel_.norm() > 15.0 ||
        (result.pos_ - state_point_.pos_).norm() > 0.5 + 12.0 * elapsed)
        return fail("motion");
    if (!recovering && keep_first_imu_estimation_ && all_keyframes_.size() < 5 && angle > .3 * M_PI / 180) {
        kf_.ChangeX(predicted);
        kf_.ChangeP(covariance);
        LOG(INFO) << "set state as prediction";
    }

    if (timing_enabled_ && rate_step.available) {
        LOG(INFO) << std::setprecision(17) << "RATE_ACCEPT " << lidar_end_time_ << " "
                  << (state_point_.rot_.inverse() * result.rot_).log().transpose() << " "
                  << (state_point_.rot_.inverse() * (result.pos_ - state_point_.pos_)).transpose()
                  << " " << continuous_ << " " << align << " " << held << " " << support;
    }
    if (timing_enabled_ && !rate_step.present && rate_step.end == lidar_end_time_) {
        LOG(INFO) << std::setprecision(17) << "RAY_STEP " << lidar_end_time_ << " "
                  << (state_point_.rot_.inverse() * result.rot_).log().transpose() << " "
                  << (state_point_.rot_.inverse() * (result.pos_ - state_point_.pos_)).transpose()
                  << " " << continuous_ << " " << align << " " << held << " " << support;
    }
    if (sweep) sweep->Commit(result, *scan_undistort_, *scan_down_body_);
    if (elapsed > .01 && elapsed < .4) {
        const Vec3d omega = (state_point_.rot_.inverse() * result.rot_).log() / elapsed;
        if (omega.norm() < 6.) p_imu_->SetMotionPrior(omega, uncovered_);
    } else {
        p_imu_->SetMotionPrior(Vec3d::Zero());
    }
    if (recovering) {
        LOG(INFO) << std::setprecision(17) << "RECOVER_SCAN " << lidar_end_time_ << " interrupted=" << uncovered_
                  << " rejected=" << rejected_ << " elapsed=" << elapsed << " held=" << held;
    }
    lidar_outage_ = false;
    uncovered_ = 0;
    rejected_ = 0;
    state_point_ = kf_.GetX();
    state_point_.timestamp_ = lidar_end_time_;
    integrate_frame();
    euler_cur_ = state_point_.rot_;
    pos_lidar_ = state_point_.pos_ + state_point_.rot_ * state_point_.offset_t_lidar_;

    RememberScan();
    // update local map
    Timer::Evaluate([&, this]() { MapIncremental(); }, "    Incremental Mapping");

    LOG(INFO) << "[ mapping ]: In num: " << scan_undistort_->points.size() << " down " << cur_pts
              << " Map grid num: " << ivox_->NumValidGrids() << " effect num : " << effect_feat_num_;
    const NavState report = GetState();
    console::Odometry(cur_pts, effect_feat_num_, report.pos_.x(), report.pos_.y(), report.pos_.z());

    /// keyframes
    if (last_kf_ == nullptr) {
        MakeKF();
    } else {
        SE3 last_pose = last_kf_->GetLIOPose();
        SE3 cur_pose = report.GetPose();
        if ((last_pose.translation() - cur_pose.translation()).norm() > options_.kf_dis_th_ ||
            (last_pose.so3().inverse() * cur_pose.so3()).log().norm() > options_.kf_angle_th_) {
            MakeKF();
        } else if (!options_.is_in_slam_mode_ && (state_point_.timestamp_ - last_kf_->GetState().timestamp_) > 2.0) {
            MakeKF();
        }
    }

    UpdateIMUPrediction();

    if (ui_) {
        ui_->UpdateScan(scan_undistort_, report.GetPose());
    }

    return true;
}

void LaserMapping::UpdateIMUPrediction() {
    kf_imu_ = kf_;
    predictor_valid_ = true;
    for (const auto &imu : imu_buffer_) PredictImu(*imu);
}

void LaserMapping::MakeKF() {
    const NavState state = GetState();
    auto &turn = static_cast<TrajectoryImu &>(*p_imu_).turn;
    Keyframe::Ptr kf = std::make_shared<Keyframe>(kf_id_++, scan_undistort_, state, turn.Close(state.timestamp_));

    if (last_kf_) {
        // LOG(INFO) << "last kf lio: " << last_kf_->GetLIOPose().translation().transpose()
        //           << ", opt: " << last_kf_->GetOptPose().translation().transpose();

        /// opt pose 用之前的递推
        SE3 delta = last_kf_->GetLIOPose().inverse() * kf->GetLIOPose();
        kf->SetOptPose(last_kf_->GetOptPose() * delta);
    } else {
        kf->SetOptPose(kf->GetLIOPose());
    }

    kf->SetState(state);
    console::Keyframe();

    LOG(INFO) << "LIO: create kf " << kf->GetID() << ", state: " << state.pos_.transpose()
              << ", kf opt pose: " << kf->GetOptPose().translation().transpose()
              << ", lio pose: " << kf->GetLIOPose().translation().transpose() << ", time: " << std::setprecision(14)
              << state_point_.timestamp_;

    if (options_.is_in_slam_mode_) {
        all_keyframes_.emplace_back(kf);
    }

    last_kf_ = kf;
}

void LaserMapping::ProcessPointCloud2(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    if (!msg) return;
    UL lock(mtx_buffer_);
    Timer::Evaluate([&]() {
        CloudPtr cloud(new PointCloudType());
        if (preprocess_->GetLidarType() == LidarType::ROBOSENSE && enable_skip_lidar_ &&
            skip_lidar_num_ == 2 && !extrinsic_est_en_) {
            std::vector<size_t> used;
            lio::ProcessAndIndex(*preprocess_, msg, *cloud, used);
            static_cast<TrajectoryImu &>(*p_imu_).rays.capture(cloud, msg, std::move(used));
        } else {
            preprocess_->Process(msg, cloud);
        }
        QueueScan(cloud, ToSec(msg->header.stamp));
    }, "Preprocess (Standard)");
}

void LaserMapping::ProcessPointCloud2(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg) {
    if (!msg) return;
    UL lock(mtx_buffer_);
    Timer::Evaluate([&]() {
        CloudPtr cloud(new PointCloudType());
        preprocess_->Process(msg, cloud);
        QueueScan(cloud, ToSec(msg->header.stamp));
    }, "Preprocess (Livox)");
}

void LaserMapping::ProcessPointCloud2(CloudPtr cloud) {
    if (!cloud) return;
    UL lock(mtx_buffer_);
    QueueScan(cloud, math::ToSec(cloud->header.stamp));
}

void LaserMapping::QueueScan(const CloudPtr &cloud, double header) {
    ++scan_count_;
    if (cloud->size() < 5 || !std::isfinite(header)) {
        LOG(WARNING) << "Discard empty or undersized LiDAR scan: " << cloud->size();
        return;
    }
    // A fused packet may contain interleaved returns from two scanners. Never
    // use the vector's last sample or header order as a proxy for acquisition end.
    double first = std::numeric_limits<double>::infinity();
    double last = -first;
    for (const auto &p : cloud->points) {
        if (!std::isfinite(p.timestamp)) {
            LOG(WARNING) << "Discard nonfinite point timestamp";
            return;
        }
        first = std::min(first, p.timestamp);
        last = std::max(last, p.timestamp);
    }
    const double end = header + last * 1.e-3;
    if (last - first > 500. || !std::isfinite(end)) {
        LOG(WARNING) << "Discard implausible scan duration in ms: " << last - first;
        return;
    }
    if (end <= last_scan_end_) {
        LOG(WARNING) << "Discard out-of-order LiDAR scan, dt: " << end - last_scan_end_
                     << ", header delta: " << header - last_timestamp_lidar_;
        return;
    }
    if (pending_scan_.cloud) {
        if (end > pending_scan_.end) {
            AdmitScan(pending_scan_);
        } else {
            LOG(WARNING) << "Discard unsupported forward LiDAR time: " << std::setprecision(17) << pending_scan_.end;
        }
        pending_scan_ = {};
    }
    if (pending_imu_ && std::abs(end - pending_imu_->timestamp) <= kOutage) {
        AdmitImu(pending_imu_);
        pending_imu_.reset();
    }
    if (NeedsSupport(end)) {
        pending_scan_ = {cloud, header, first, end};
        return;
    }
    AdmitScan({cloud, header, first, end});
}

void LaserMapping::AdmitScan(const PendingScan &scan) {
    const auto &[cloud, header, first, end] = scan;
    if (header < last_timestamp_lidar_) {
        LOG(INFO) << "LiDAR header rollback with advancing end: " << header - last_timestamp_lidar_;
    }
    LOG(INFO) << std::setprecision(17) << "get cloud at " << header << ", latest imu: " << last_timestamp_imu_
              << ", first: " << header + first * 1.e-3 << ", end: " << end << ", points: " << cloud->size();
    // Preserve every absolute acquisition time, including measurements before the header.
    if (first < 0.) {
        for (auto &p : cloud->points) p.timestamp -= first;
    }
    lidar_buffer_.push_back({cloud, header + std::min(0., first) * 1.e-3, end});
    last_scan_end_ = end;
    last_timestamp_lidar_ = header;
    if (lidar_buffer_.size() > 32) {
        lidar_buffer_.pop_front();
        LOG(ERROR) << "LiDAR synchronization queue overflow: check IMU input and timestamps";
    }
}

bool LaserMapping::SyncPackages(bool flush) {
    UL lock(mtx_buffer_);
    if (flush) {
        // An isolated final leap has no corroborating observations.
        if (pending_scan_.cloud) {
            LOG(WARNING) << "Discard unsupported forward LiDAR time at EOF: " << std::setprecision(17) << pending_scan_.end;
            pending_scan_ = {};
        }
        if (pending_imu_) {
            LOG(WARNING) << "Discard unsupported forward IMU time at EOF: " << std::setprecision(17) << pending_imu_->timestamp;
            pending_imu_.reset();
        }
    }
    if (lidar_buffer_.empty()) return false;
    const auto &front = lidar_buffer_.front();
    auto &trajectory = static_cast<TrajectoryImu &>(*p_imu_);
    auto &phase = trajectory.phase;
    if (!flg_EKF_inited_) trajectory.startup_tail = last_scan_end_;
    const bool timed = !kf_.ConstantVelocity() && preprocess_->GetLidarType() == LidarType::ROBOSENSE;
    const double through = phase.Time(last_timestamp_imu_);
    if (through < front.end) {
        // Sensor time, not wall time: deterministic under both replay modes. Wait
        // one normal scan for scheduling jitter. A missing stream cannot stall
        // LiDAR indefinitely. Missing coverage is handled by the registration gate.
        // A callback burst can outrun the IMU until the estimator has
        // processed its first initialized scan. Preserve the startup groups
        // and the backlog seen at that transition. Subsequent scans keep
        // the normal timeout. EOF and bounded queues always make progress.
        const bool startup = !kf_.ConstantVelocity() && front.end <= trajectory.startup_tail;
        if (!flush && lidar_buffer_.size() < 32 &&
            last_scan_end_ - front.end < (startup ? kOutage : .08)) {
            return false;
        }
        LOG(WARNING) << "Missing IMU coverage, tail: " << front.end - through;
    }
    measures_.motion_.reset();
    measures_.scan_ = front.cloud;
    measures_.lidar_begin_time_ = front.begin;
    measures_.lidar_end_time_ = front.end;
    measures_.imu_.clear();
    while (!imu_buffer_.empty()) {
        const auto &sample = imu_buffer_.front();
        const double adjusted = phase.Time(sample->timestamp);
        if (adjusted > front.end) break;
        if (adjusted == sample->timestamp) {
            measures_.imu_.push_back(sample);
        } else {
            // Keep the raw queue and incoming messages intact. Only the
            // filter's integration interval is expressed on the scan clock.
            auto local = std::make_shared<IMU>(*sample);
            local->timestamp = adjusted;
            measures_.imu_.push_back(std::move(local));
        }
        imu_buffer_.pop_front();
    }
    if (timed && !phase.Active()) {
        const auto inverse = kf_.GetX().offset_R_lidar_.inverse();
        for (const auto &sample : measures_.imu_)
            phase.Rate(sample->timestamp, inverse * sample->angular_velocity);
        if (phase.Observe(front.end, lio::ScanPhase::Pick(front.begin, front.cloud->points))) {
            const auto &d = phase.Evidence();
            LOG(INFO) << std::setprecision(17) << "SCAN_PHASE " << d.start << " pairs=" << d.pairs
                      << " lag=" << d.best * lio::ScanPhase::kStep << " split=" << d.first << "," << d.second
                      << " gain=" << d.gain << " wins=" << d.win << " strength=" << d.strength;
        }
    }
    if (timed && enable_skip_lidar_ && skip_lidar_num_ == 2 && !extrinsic_est_en_)
        trajectory.rays.advance(front.cloud, front.end);
    LOG(INFO) << std::setprecision(17) << "SYNC_SCAN " << front.begin << " " << front.end << " "
              << measures_.imu_.size() << " " << lidar_buffer_.size() << " " << imu_buffer_.size();
    lidar_buffer_.pop_front();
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
            // Beyond the first, the selected neighbours are not sorted by distance.
            for (const auto &p : points_near) {
                if (math::calc_dist(p.getVector3fMap(), center) < dist + 1e-6) {
                    need_add = false;
                    break;
                }
            }

            if (need_add) {
                points_to_add.emplace_back(point_world);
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
    using Match = ESKF::CustomObservationModel::Match;
    const bool allow_proposal = obs.match_ == Match::AllowProposal && !NeedsVerification() &&
                                !continuous_ && !recovery_map_ && !extrinsic_est_en_;
    constexpr char proposal_only = 2;
    std::optional<lio::GapMotion> motion;
    if (continuous_) motion.emplace(coast_pose_, s.GetPose());
    const SE3 sensor(s.offset_R_lidar_, s.offset_t_lidar_);

    std::vector<size_t> index(cnt_pts);
    for (size_t i = 0; i < index.size(); ++i) {
        index[i] = i;
    }

    Timer::Evaluate(
        [&, this]() {
            Mat3f R_wl = (s.rot_ * s.offset_R_lidar_).matrix().cast<float>();
            Vec3f t_wl = (s.rot_ * s.offset_t_lidar_ + s.pos_).cast<float>();

            std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
                PointType &point_body = scan_down_body_->points[i];
                PointType &point_world = scan_down_world_->points[i];

                /* transform to world frame */
                Vec3f p_body = point_body.getVector3fMap();
                if (motion) {
                    const Vec3d ray = sensor * p_body.cast<double>().eval();
                    point_world.getVector3fMap() = motion->World(ray, progress_[i]).cast<float>();
                } else {
                    point_world.getVector3fMap() = R_wl * p_body + t_wl;
                }
                point_world.intensity = point_body.intensity;

                auto &points_near = nearest_points_[i];
                points_near.clear();

                // More than five neighbours are often needed to cover two beams.
                ivox_->GetClosestPoint(point_world, points_near, 10, 5., &neighborhoods_[i]);
                point_selected_surf_[i] = lio::FitSurface(points_near, fasterlio::ESTI_PLANE_THRESHOLD, plane_coef_[i]);

                if (!point_selected_surf_[i] && recovery_map_) {
                    // The regular map is deliberately thinned. At long range a
                    // narrow patch may have lost one of its beams. Recheck only
                    // failed fits against past scans. Keep nearest_points_ tied
                    // to the permanent map for the eventual insertion decision.
                    PointVector extra;
                    recovery_map_->GetClosestPoint(point_world, extra, 10);
                    point_selected_surf_[i] = lio::FitSurface(extra, fasterlio::ESTI_PLANE_THRESHOLD, plane_coef_[i]);
                }

                if (point_selected_surf_[i]) {
                    auto temp = point_world.getVector4fMap();
                    temp[3] = 1.0;
                    float pd2 = plane_coef_[i].dot(temp);

                    const bool strict = p_body.norm() > 81 * pd2 * pd2;
                    if (strict || (allow_proposal && std::abs(pd2) < filter_size_map_min_)) {
                        point_selected_surf_[i] = strict ? 1 : proposal_only;
                        residuals_[i] = pd2;
                    } else {
                        point_selected_surf_[i] = false;
                    }
                }
            });
        },
        "    ObsModel (Lidar Match)");

    effect_feat_num_ = 0;

    held_count_ = held_inliers_ = 0;
    const bool verify = NeedsVerification();
    int extra = 0;
    corr_pts_.resize(cnt_pts);
    corr_norm_.resize(cnt_pts);
    for (int i = motion_points_; i < cnt_pts; i++) {
        if (verify && i % 5 == 0) {
            ++held_count_;
            if (point_selected_surf_[i] && std::abs(residuals_[i]) < .10f) ++held_inliers_;
            continue;
        }
        if (point_selected_surf_[i]) {
            if (point_selected_surf_[i] == proposal_only) ++extra;
            if (motion) matched_progress_[effect_feat_num_] = progress_[i];
            corr_norm_[effect_feat_num_] = plane_coef_[i];
            corr_pts_[effect_feat_num_].head<3>() = scan_down_body_->points[i].getVector3fMap();
            corr_pts_[effect_feat_num_][3] = residuals_[i];

            effect_feat_num_++;
        }
    }
    corr_pts_.resize(effect_feat_num_);
    corr_norm_.resize(effect_feat_num_);
    if (extra > 0) {
        obs.match_ = Match::ProposalOnly;
        LOG(INFO) << "LIDAR_PROPOSAL " << extra << " " << effect_feat_num_;
    }

    if (effect_feat_num_ < 12) {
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

            std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
                Vec3f point_this_be = corr_pts_[i].head<3>();
                Mat3f point_be_crossmat = math::SKEW_SYM_MATRIX(point_this_be);
                Vec3f point_this = off_R * point_this_be + off_t;
                Mat3f point_crossmat = math::SKEW_SYM_MATRIX(point_this);

                /*** get the normal vector of closest surface/corner ***/
                Vec3f norm_vec = corr_norm_[i].head<3>();

                /*** calculate the Measurement Jacobian matrix H ***/
                Vec3f C(Rt * norm_vec);
                Vec3f A(point_crossmat * C);

                if (motion) {
                    obs.h_x_.row(i) = motion->Row(point_this_be.cast<double>(), sensor, norm_vec.cast<double>(),
                                                 matched_progress_[i], extrinsic_est_en_);
                } else if (extrinsic_est_en_) {
                    Vec3f B(point_be_crossmat * off_R.transpose() * C);
                    obs.h_x_.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], B[0], B[1],
                        B[2], C[0], C[1], C[2];
                } else {
                    obs.h_x_.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], 0.0, 0.0,
                        0.0, 0.0, 0.0, 0.0;
                }

                // Cauchy IRLS: whiten the residual and its Jacobian by
                // the same square root. The sensor's plane tolerance sets
                // the scale in metres, independently of normal orientation.
                const double res = -corr_pts_[i][3];
                const double scaled = res / fasterlio::ESTI_PLANE_THRESHOLD;
                // Returns within a few map cells are highly correlated and
                // can include the moving carrier. Keep them, but do not let
                // a dense patch under the sensor dominate the whole sweep.
                const double range = point_this_be.norm();
                const double footprint = std::max(1.e-3, 3. * filter_size_map_min_);
                const double weight = std::min(1., range / footprint) / std::sqrt(1. + scaled * scaled);
                obs.residual_(i) = res * weight;
                obs.h_x_.block<1, 12>(i, 0) *= weight;
            });
        },
        "    ObsModel (IEKF Build Jacobian)");

    if (allow_proposal) {
        obs.s_.resize(0);
        if (!local_history_.empty() && s.offset_t_lidar_.squaredNorm() < 1.e-12) {
            const auto &last = local_history_.back();
            const double dt = lidar_end_time_ - last.time;
            if (dt > 0. && dt <= .45 &&
                lio::parallax::Prepare(*last.cloud, *scan_undistort_, last.pose.so3().matrix(), last.pose.translation(),
                                      (s.rot_ * s.offset_R_lidar_).matrix(), s.grav_.vec_, lidar_end_time_,
                                      obs.h_x_, obs.s_)) {
                LOG(INFO) << std::setprecision(17) << "WEAK_TRANSLATION " << lidar_end_time_ << " " << dt << " "
                          << (obs.s_.segment<3>(1) - last.pose.translation()).transpose() << " "
                          << (s.pos_ - last.pose.translation()).transpose() << " " << obs.s_.tail(6).squaredNorm();
            }
        }
    }
    lio::AttenuateWeakDirections(obs.h_x_, obs.residual_);
    if (!verify && !continuous_ && !recovery_map_ && !kf_.ConstantVelocity())
        lio::parallax::Add(obs.s_, lidar_end_time_, s.pos_, obs.h_x_, obs.residual_);
    if (!verify && !continuous_ && !recovery_map_ && !kf_.ConstantVelocity()) {
        const auto &reading = static_cast<const TrajectoryImu &>(*p_imu_).direction;
        const double tilt = reading.Add(lidar_end_time_, s.rot_.matrix(), s.grav_.vec_, obs.h_x_, obs.residual_);
        if (allow_proposal && tilt >= 0.)
            LOG(INFO) << std::setprecision(17) << "INERTIAL_TILT " << lidar_end_time_ << " " << tilt;
    }

    std::vector<double> res_sq2;
    res_sq2.reserve(effect_feat_num_);
    for (const auto &p : corr_pts_) res_sq2.emplace_back(double(p[3]) * p[3]);
    const auto middle = res_sq2.begin() + res_sq2.size() / 2;
    std::nth_element(res_sq2.begin(), middle, res_sq2.end());
    obs.lidar_residual_mean_ = *middle;
    obs.lidar_residual_max_ = *std::max_element(middle, res_sq2.end());
}

///////////////////////////  private method /////////////////////////////////////////////////////////////////////

CloudPtr LaserMapping::GetGlobalMap(bool use_lio_pose, bool use_voxel, float res) {
    return AssembleGlobalMap(all_keyframes_, use_lio_pose, use_voxel, res);
}

CloudPtr LaserMapping::AssembleGlobalMap(const std::vector<Keyframe::Ptr>& frames, bool use_lio_pose,
                                        bool use_voxel, float res) {
    CloudPtr global_map(new PointCloudType);

    for (const auto &kf : frames) {
        CloudPtr cloud = kf->GetCloud();

        CloudPtr cloud_filter(new PointCloudType);

        if (use_voxel) {
            cloud_filter = VoxelGrid(cloud, res);

        } else {
            cloud_filter = cloud;
        }

        CloudPtr cloud_trans(new PointCloudType);

        pcl::transformPointCloud(*cloud_filter, *cloud_trans, kf->GetLidarPose(!use_lio_pose).matrix());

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

    return lidar_buffer_.front().cloud;
}

}  // namespace lightning
