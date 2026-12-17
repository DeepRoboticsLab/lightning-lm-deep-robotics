//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include "core/loop_closing/revisit_plane_refine.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>

#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "core/localization/lidar_loc/pclomp/ndt_omp.h"
#include "core/localization/lidar_loc/pclomp/ndt_omp_impl.hpp"
#include "core/localization/lidar_loc/pclomp/voxel_grid_covariance_omp_impl.hpp"
#include "core/opti_algo/algo_select.h"
#include "core/robust_kernel/huber.h"
#include "core/types/edge_se3.h"
#include "core/types/edge_se3_height_prior.h"
#include "core/types/vertex_se3.h"
#include "io/yaml_io.h"
#include "utils/pointcloud_utils.h"
#include "utils/cpu_budget.h"

namespace lightning {

namespace {

constexpr int kMaxLoopCandidates = 3;
constexpr double kMaxLoopEdgeChi2 = 25.0;     // >99.97% of chi2_6
constexpr double kMaxLoopDeltaJ = 12.0;       // GLRT Schur-complement innovation gate
constexpr double kMaxTiltDeltaDeg = 10.0;     // gravity-aligned roll/pitch consistency gate
constexpr double kVerifyVoxelSize = 0.25;
constexpr double kVerifyInlierDist = 0.50;
constexpr double kMinInlierRatio = 0.55;
constexpr double kMaxMedianInlierDist = 0.22;
constexpr double kMaxAlignedPairDist = 25.0;  // reject non-overlapping aligned pairs > 25 m apart
constexpr double kSmallCorrTransTh = 1.0;     // <= 1.0 m & <= 3.5 deg commit directly; larger requires PCM
constexpr double kSmallCorrRotDegTh = 3.5;
constexpr double kPcmMaxTransErr = 0.38;      // strict pairwise cycle consistency rejects corridor sliding
constexpr double kPcmMaxRotErrDeg = 2.0;
constexpr int kPcmMinKfSep = 3;
constexpr int kPcmMaxKfSep = 45;
constexpr size_t kMaxSaveAttempts = 64;
constexpr auto kSaveRegistrationBudget = std::chrono::seconds(120);

// Compare lower surfaces only where the two submaps overlap horizontally.
// This supplies an initial translation, never a height measurement in the graph.
std::optional<Vec3d> SurfaceShift(const PointCloudType& target, const PointCloudType& source, const Vec3d& up) {
    const Mat3d level = Quatd::FromTwoVectors(up, Vec3d::UnitZ()).toRotationMatrix();
    using Cell = std::pair<int, int>;
    auto cells = [&](const PointCloudType& cloud) {
        std::map<Cell, std::vector<double>> bins;
        for (const auto& pt : cloud) {
            const Vec3d p = level * ToVec3d(pt);
            if (!p.allFinite() || p.head<2>().squaredNorm() > 30.0 * 30.0) continue;
            bins[{static_cast<int>(std::floor(p.x() / 2)), static_cast<int>(std::floor(p.y() / 2))}].push_back(p.z());
        }
        std::map<Cell, double> result;
        for (auto& [cell, z] : bins) {
            if (z.size() < 8) continue;
            std::sort(z.begin(), z.end());
            // Reject columns with no locally stable lower surface.
            if (z[z.size() / 3] - z[z.size() / 10] < 0.25) result[cell] = z[z.size() / 5];
        }
        return result;
    };
    const auto target_cells = cells(target);
    std::vector<double> shifts;
    for (const auto& [cell, height] : cells(source)) {
        auto it = target_cells.find(cell);
        if (it != target_cells.end()) shifts.emplace_back(it->second - height);
    }
    if (shifts.size() < 12) return std::nullopt;
    std::sort(shifts.begin(), shifts.end());
    const double median = shifts[shifts.size() / 2];
    const auto support = std::count_if(shifts.begin(), shifts.end(),
                                       [&](double d) { return std::abs(d - median) < 0.45; });
    if (support < 12 || support < 0.6 * shifts.size()) return std::nullopt;
    LOG(INFO) << "lc shared surfaces: shift=" << median << ", support=" << support << "/" << shifts.size();
    return up * median;
}

SE3 Matrix4fToSE3(const Mat4f& T_in, bool* ok) {
    Mat4d T = T_in.cast<double>();
    if (!T.allFinite()) {
        *ok = false;
        return SE3();
    }
    Eigen::JacobiSVD<Mat3d> svd(T.block<3, 3>(0, 0), Eigen::ComputeFullU | Eigen::ComputeFullV);
    Mat3d R = svd.matrixU() * svd.matrixV().transpose();
    if (R.determinant() < 0.0) {
        Mat3d U = svd.matrixU();
        U.col(2) *= -1.0;
        R = U * svd.matrixV().transpose();
    }
    Quatd q(R);
    q.normalize();
    Vec3d t = T.block<3, 1>(0, 3);
    *ok = q.coeffs().allFinite() && t.allFinite();
    return SE3(q, t);
}

}  // namespace

LoopClosing::~LoopClosing() {
    if (options_.online_mode_) {
        kf_thread_.Quit();
    }
}

void LoopClosing::Init(const std::string yaml_path) {
    threads_ = MappingThreads();
    /// setup miao (full rebuild on loop events supports SetFixed(true) cleanly with zero stale blocks)
    miao::OptimizerConfig config(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                 miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    config.incremental_mode_ = false;
    optimizer_ = miao::SetupOptimizer<6, 3>(config);

    // EdgeSE3 uses half-angle quaternion error q.vec() ~= 0.5 * theta,
    // so Var(error_rot) = (sigma_rot / 2)^2 => info_rot = 4 / sigma_rot^2.
    info_motion_.setZero();
    const double info_m_xy = 1.0 / (options_.motion_trans_noise_ * options_.motion_trans_noise_);
    const double info_m_z = 1.0 / (options_.motion_trans_z_noise_ * options_.motion_trans_z_noise_);
    const double info_m_rp = 4.0 / (options_.motion_rp_noise_ * options_.motion_rp_noise_);
    const double info_m_yaw = 4.0 / (options_.motion_rot_noise_ * options_.motion_rot_noise_);
    info_motion_(0, 0) = info_m_xy;
    info_motion_(1, 1) = info_m_xy;
    info_motion_(2, 2) = info_m_z;
    info_motion_(3, 3) = info_m_rp;
    info_motion_(4, 4) = info_m_rp;
    info_motion_(5, 5) = info_m_yaw;

    info_loops_.setZero();
    const double info_l_t = 1.0 / (options_.loop_trans_noise_ * options_.loop_trans_noise_);
    const double info_l_rp = 4.0 / (options_.loop_rp_noise_ * options_.loop_rp_noise_);
    const double info_l_yaw = 4.0 / (options_.loop_rot_noise_ * options_.loop_rot_noise_);
    info_loops_(0, 0) = info_l_t;
    info_loops_(1, 1) = info_l_t;
    info_loops_(2, 2) = info_l_t;
    info_loops_(3, 3) = info_l_rp;
    info_loops_(4, 4) = info_l_rp;
    info_loops_(5, 5) = info_l_yaw;

    if (!yaml_path.empty()) {
        YAML_IO yaml(yaml_path);

        options_.loop_kf_gap_ = yaml.GetValue<int>("loop_closing", "loop_kf_gap");
        options_.loop_retry_kf_gap_ =
            YAML::LoadFile(yaml_path)["loop_closing"]["loop_retry_kf_gap"].as<int>(5);
        if (options_.loop_retry_kf_gap_ < 1) throw std::invalid_argument("loop_retry_kf_gap must be positive");
        options_.min_id_interval_ = yaml.GetValue<int>("loop_closing", "min_id_interval");
        options_.closest_id_th_ = yaml.GetValue<int>("loop_closing", "closest_id_th");
        options_.max_range_ = yaml.GetValue<double>("loop_closing", "max_range");
        options_.ndt_score_th_ = yaml.GetValue<double>("loop_closing", "ndt_score_th");
        options_.with_height_ = yaml.GetValue<bool>("loop_closing", "with_height");
        options_.optimize_on_every_keyframe_ =
            YAML::LoadFile(yaml_path)["loop_closing"]["optimize_on_every_keyframe"].as<bool>(true);
    }

    if (options_.online_mode_) {
        LOG(INFO) << "online loop closing: mapping threads=" << threads_;
        kf_thread_.SetProcFunc([this](Keyframe::Ptr kf) { HandleKF(kf); });
        kf_thread_.SetName("handle loop closure");
        kf_thread_.SetMaxSize(std::numeric_limits<size_t>::max());
        kf_thread_.Start();
    }
}

void LoopClosing::AddKF(Keyframe::Ptr kf) {
    if (options_.online_mode_) {
        kf_thread_.AddMessage(kf);
    } else {
        HandleKF(kf);
    }
}

void LoopClosing::HandleKF(Keyframe::Ptr kf) {
    if (!kf) {
        return;
    }
    if (!trajectory_keyframes_.empty() && trajectory_keyframes_.back() == kf) {
        return;
    }
    trajectory_keyframes_.emplace_back(kf);

    if (!kf->IsBackbone()) {
        if (last_kf_ != nullptr) {
            SE3 delta_lio = last_kf_->GetLIOPose().inverse() * kf->GetLIOPose();
            kf->SetOptPose(last_kf_->GetOptPose() * delta_lio);
        }
        return;
    }

    if (kf == last_kf_) {
        return;
    }

    // Keep OptPose strictly consistent with the latest optimized previous backbone keyframe
    // so online async execution and offline execution propagate poses identically.
    if (last_kf_ != nullptr) {
        SE3 delta_lio = last_kf_->GetLIOPose().inverse() * kf->GetLIOPose();
        kf->SetOptPose(last_kf_->GetOptPose() * delta_lio);
        cum_path_len_.push_back(cum_path_len_.back() + delta_lio.translation().norm());
    } else {
        cum_path_len_.push_back(0.0);
    }

    cur_kf_ = kf;
    all_keyframes_.emplace_back(kf);

    // 检测回环候选
    DetectLoopCandidates();

    if (options_.verbose_) {
        LOG(INFO) << "lc: get kf " << cur_kf_->GetGraphID() << " candi: " << candidates_.size();
    }

    // 计算回环位姿
    ComputeLoopCandidates();

    // 位姿图优化
    PoseOptimization();

    last_kf_ = kf;
}

void LoopClosing::DetectLoopCandidates() {
    candidates_.clear();

    const int effective_loop_gap = Live() ? options_.loop_kf_gap_ : std::min(options_.loop_kf_gap_, 4);
    if (last_loop_kf_ && int(cur_kf_->GetGraphID() - last_loop_kf_->GetGraphID()) <= effective_loop_gap) {
        LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetGraphID();
        return;
    }
    const int effective_retry_gap = Live() ? options_.loop_retry_kf_gap_ : std::min(options_.loop_retry_kf_gap_, 3);
    if (last_attempt_kf_ && int(cur_kf_->GetGraphID() - last_attempt_kf_->GetGraphID()) < effective_retry_gap) {
        return;
    }

    const Vec3d cur_p = cur_kf_->GetOptPose().translation();
    const uint64_t cur_id = cur_kf_->GetGraphID();
    const double cur_path = cum_path_len_[cur_id];
    const double range_th = options_.max_range_;

    struct DistEntry {
        double t2d;
        uint64_t id;
    };
    std::vector<DistEntry> in_range;
    in_range.reserve(all_keyframes_.size());

    for (const auto& kf : all_keyframes_) {
        const uint64_t kf_id = kf->GetGraphID();
        if (kf_id >= cur_id || int(cur_id - kf_id) < options_.closest_id_th_) {
            continue;
        }
        Vec3d dt = kf->GetOptPose().translation() - cur_p;
        double t2d = dt.head<2>().norm();
        if (t2d >= range_th) {
            continue;
        }
        // Require genuine loop topology: traversed path must significantly exceed chord length
        // so straight-road segments (path ~= chord) never trigger spurious self-loops.
        double path_len = cur_path - cum_path_len_[kf_id];
        if (path_len < 2.5 * std::max(t2d, 6.0)) {
            continue;
        }
        in_range.push_back({t2d, kf_id});
    }

    if (in_range.empty()) {
        return;
    }

    // Sort by ascending horizontal distance and apply greedy NMS in keyframe-ID space
    // so each distinct revisit pass is represented by its closest keyframe.
    std::sort(in_range.begin(), in_range.end(),
              [](const DistEntry& a, const DistEntry& b) {
                  return a.t2d != b.t2d ? a.t2d < b.t2d : a.id < b.id;
              });

    const double best_dist = in_range.front().t2d;
    for (const auto& entry : in_range) {
        if (static_cast<int>(candidates_.size()) >= kMaxLoopCandidates) {
            break;
        }
        if (!candidates_.empty() && best_dist < 10.0 && entry.t2d > 20.0) {
            break;
        }
        bool suppressed = false;
        for (const auto& picked : candidates_) {
            if (std::abs(static_cast<int64_t>(entry.id) - static_cast<int64_t>(picked.idx1_)) <=
                options_.min_id_interval_) {
                suppressed = true;
                break;
            }
        }
        if (suppressed) {
            continue;
        }

        auto kf = all_keyframes_.at(entry.id);
        LoopCandidate c(entry.id, cur_id);
        c.Tij_ = kf->GetOptPose().inverse() * cur_kf_->GetOptPose();
        candidates_.emplace_back(c);
    }

    if (!candidates_.empty()) {
        last_attempt_kf_ = cur_kf_;
    }

    if (options_.verbose_ && !candidates_.empty()) {
        LOG(INFO) << "lc candi: " << candidates_.size() << " (best_t2d=" << best_dist << "m)";
    }
}

void LoopClosing::ComputeLoopCandidates() {
    if (candidates_.empty()) {
        return;
    }

    if (Live()) {
        deadline_ = Clock::now() + std::chrono::milliseconds(threads_ == 1 ? 30 : 80);
    }
    for (auto& c : candidates_) {
        // The realtime pass tries only the closest candidate. Keep the others
        // (and any incomplete registrations) as IDs, without copying clouds.
        if (Live() && (&c != &candidates_.front() || StopRegistration())) {
            deferred_.emplace(c.idx1_, c.idx2_);
            continue;
        }
        ComputeForCandidate(c);
        if (Live() && (StopRegistration() || c.ndt_score_ <= options_.ndt_score_th_)) {
            c.ndt_score_ = 0;
            deferred_.emplace(c.idx1_, c.idx2_);
        }
    }

    // 保存成功的候选
    std::vector<LoopCandidate> succ_candidates;
    for (const auto& lc : candidates_) {
        LOG(INFO) << "candi " << lc.idx1_ << ", " << lc.idx2_ << " s: " << lc.ndt_score_;
        if (lc.ndt_score_ > options_.ndt_score_th_) {
            succ_candidates.emplace_back(lc);
        }
    }

    if (options_.verbose_) {
        LOG(INFO) << "success: " << succ_candidates.size() << "/" << candidates_.size();
    }

    candidates_.swap(succ_candidates);
}

bool LoopClosing::StopRegistration() {
    if (Clock::now() >= deadline_) return true;
    if (Live() && options_.sensor_wait_ms_) {
        const double wait = options_.sensor_wait_ms_();
        backlogged_ = wait >= (backlogged_ ? 40.0 : 100.0);
        return backlogged_;
    }
    return false;
}

void LoopClosing::ComputeForCandidate(lightning::LoopCandidate& c, const SE3* seed) {
    LOG(INFO) << "aligning " << c.idx1_ << " with " << c.idx2_;
    c.ndt_score_ = 0.0;

    const bool live = Live();
    const double path_len = cum_path_len_[c.idx2_] - cum_path_len_[c.idx1_];
    const double max_corr_trans = std::max(3.0, 0.035 * path_len);
    auto kf1 = all_keyframes_.at(c.idx1_);
    auto kf2 = all_keyframes_.at(c.idx2_);

    // Build local submaps in each keyframe's own local body frame using local LIO relative poses
    // and exact LiDAR-to-IMU extrinsics.
    const int kf1_id = static_cast<int>(kf1->GetGraphID());
    const int kf2_id = static_cast<int>(kf2->GetGraphID());
    const int max_kf1_neighbor = std::max(kf1_id, kf2_id - std::max(5, options_.closest_id_th_ / 2));

    auto build_local_submap = [this](int center_id, int low_offset, int high_offset, int stride,
                                     int max_allowed_id) -> CloudPtr {
        CloudPtr submap(new PointCloudType);
        const SE3 T_center_inv = all_keyframes_.at(center_id)->GetLIOPose().inverse();
        for (int offset = low_offset; offset <= high_offset; offset += stride) {
            if (StopRegistration()) break;
            int id = center_id + offset;
            if (id < 0 || id >= static_cast<int>(all_keyframes_.size()) || id > max_allowed_id) {
                continue;
            }
            CloudPtr cloud = all_keyframes_[id]->GetCloud();
            if (!cloud || cloud->empty()) {
                continue;
            }
            const auto st = all_keyframes_[id]->GetState();
            const SE3 T_I_L(st.offset_R_lidar_, st.offset_t_lidar_);
            SE3 T_rel = T_center_inv * all_keyframes_[id]->GetLIOPose() * T_I_L;
            CloudPtr cloud_trans(new PointCloudType);
            pcl::transformPointCloud(*cloud, *cloud_trans, T_rel.matrix());
            *submap += *cloud_trans;
        }
        return submap;
    };

    // Balanced submap sizes: target [-10, +10] stride 2 (~+-20 m), causal source [-6, 0] stride 1 (~12 m).
    const SE3 T_12_init = kf1->GetOptPose().inverse() * kf2->GetOptPose();
    if (T_12_init.translation().head<2>().norm() > kMaxAlignedPairDist + max_corr_trans) return;
    const int span = live ? 2 : (seed ? 14 : 10);
    CloudPtr submap_kf1 = build_local_submap(kf1_id, -span, span, seed ? 1 : 2, max_kf1_neighbor);
    CloudPtr submap_kf2 = build_local_submap(kf2_id, live ? -1 : (seed ? -2 : -6), 0, 1, kf2_id);
    if (StopRegistration()) return;

    if (submap_kf1->size() < 100 || submap_kf2->size() < 50) {
        return;
    }

    if (seed) {
        // Confirm a late match on the near field. Distant returns are often
        // visible on one pass only. Use the same radius in each sensor frame,
        // independent of the proposed alignment and its residuals.
        for (const auto& cloud : {submap_kf1, submap_kf2}) {
            cloud->erase(std::remove_if(cloud->begin(), cloud->end(), [](const auto& p) {
                return p.getVector3fMap().squaredNorm() > kMaxAlignedPairDist * kMaxAlignedPairDist;
            }), cloud->end());
        }
    }
    LOG(INFO) << "lc initial " << c.idx1_ << "->" << c.idx2_ << " xyz=" << T_12_init.translation().transpose()
              << ", path=" << path_len << ", max_corr=" << max_corr_trans;

    CloudPtr tgt_verify = VoxelGrid(submap_kf1, static_cast<float>(kVerifyVoxelSize));
    CloudPtr src_verify = VoxelGrid(submap_kf2, static_cast<float>(kVerifyVoxelSize));
    if (StopRegistration() || tgt_verify->size() < 50 || src_verify->size() < 30) {
        return;
    }

    pcl::KdTreeFLANN<PointType> verify_kdtree;
    verify_kdtree.setInputCloud(tgt_verify);

    using NDTType = pclomp::NormalDistributionsTransform<PointType, PointType>;

    struct AlignResult {
        bool valid = false;
        SE3 T_12;
        double score_1m = 0.0;
        double inlier_ratio = 0.0;
        double median_dist = std::numeric_limits<double>::infinity();
        double tilt_deg = 180.0;
    };

    auto evaluate_alignment = [&](const SE3& T_cand, double score_1m) -> AlignResult {
        AlignResult res;
        res.T_12 = T_cand;
        res.score_1m = score_1m;

        auto rejected = [&](const char* reason) {
            if (!live) LOG(INFO) << "lc geometric gate: " << reason << ", score=" << score_1m
                                 << ", overlap=" << res.inlier_ratio << ", median=" << res.median_dist;
            return res;
        };
        // Sanity 1: aligned keyframe pair must physically overlap (not > 25 m apart).
        if (T_cand.translation().head<2>().norm() > kMaxAlignedPairDist) {
            return rejected("distance");
        }
        // Sanity 2: correction magnitude must remain within plausible LIO drift bound.
        SE3 corr = T_12_init.inverse() * T_cand;
        if (corr.translation().norm() > max_corr_trans) {
            return rejected("translation");
        }
        const double max_corr_rot_deg = std::clamp(5.0 + 0.015 * path_len, 8.0, 18.0);
        const double corr_rot_deg = corr.so3().log().norm() * 180.0 / M_PI;
        if (corr_rot_deg > max_corr_rot_deg) {
            return rejected("rotation");
        }

        // Sanity 3: gravity-aligned tilt consistency (roll/pitch cannot jump wildly in IMU-aided LIO).
        Vec3d up_pred = (kf1->GetOptPose().so3() * T_cand.so3()) * Vec3d::UnitZ();
        Vec3d up_cur = kf2->GetOptPose().so3() * Vec3d::UnitZ();
        double cos_tilt = std::clamp(up_pred.normalized().dot(up_cur.normalized()), -1.0, 1.0);
        res.tilt_deg = std::acos(cos_tilt) * 180.0 / M_PI;
        if (res.tilt_deg > kMaxTiltDeltaDeg) {
            return rejected("tilt");
        }

        CloudPtr src_aligned(new PointCloudType);
        pcl::transformPointCloud(*src_verify, *src_aligned, T_cand.matrix());

        const float inlier_sq_th = static_cast<float>(kVerifyInlierDist * kVerifyInlierDist);
        std::vector<int> nn_idx(1);
        std::vector<float> nn_sq_dist(1);
        std::vector<float> inlier_dists;
        inlier_dists.reserve(src_aligned->size());

        size_t checked = 0;
        for (const auto& pt : src_aligned->points) {
            if (++checked % 256 == 0 && StopRegistration()) return res;
            if (!pt.getVector3fMap().allFinite()) {
                continue;
            }
            if (verify_kdtree.nearestKSearch(pt, 1, nn_idx, nn_sq_dist) > 0 && nn_sq_dist[0] <= inlier_sq_th) {
                inlier_dists.push_back(std::sqrt(nn_sq_dist[0]));
            }
        }

        res.inlier_ratio = static_cast<double>(inlier_dists.size()) / static_cast<double>(src_aligned->size());
        if (!inlier_dists.empty()) {
            size_t mid = inlier_dists.size() / 2;
            std::nth_element(inlier_dists.begin(), inlier_dists.begin() + mid, inlier_dists.end());
            res.median_dist = static_cast<double>(inlier_dists[mid]);
        }

        res.valid = std::isfinite(score_1m) && score_1m > options_.ndt_score_th_ &&
                    res.inlier_ratio >= kMinInlierRatio && res.median_dist <= kMaxMedianInlierDist;
        if (!res.valid) return rejected("overlap or residual");
        return res;
    };

    CloudPtr submap_kf1_base = live ? tgt_verify : VoxelGrid(submap_kf1, 0.15f);
    CloudPtr submap_kf2_base = live ? src_verify : VoxelGrid(submap_kf2, 0.15f);
    if (submap_kf1_base->size() < 30 || submap_kf2_base->size() < 20) {
        return;
    }

    auto run_ndt_schedule = [&](const std::vector<double>& res_schedule, const SE3& T_start) -> AlignResult {
        Mat4f T_cur = T_start.matrix().cast<float>();
        CloudPtr output(new PointCloudType);
        double score_1m = 0.0;
        bool converged_1m = false;

        for (double r : res_schedule) {
            NDTType ndt;
            if (StopRegistration()) return AlignResult();
            ndt.setNumThreads(live ? std::max(1, threads_ - 1) : threads_);
            ndt.setAbortPredicate([this] { return StopRegistration(); });
            ndt.setNeighborhoodSearchMethod(pclomp::DIRECT7);
            ndt.setTransformationEpsilon(r <= 1.0 ? 1e-3 : 5e-3);
            ndt.setStepSize(r <= 1.0 ? 0.15 : 0.4);
            ndt.setMaximumIterations(live ? 10 : 35);
            ndt.setResolution(static_cast<float>(r));

            const float leaf = static_cast<float>(std::clamp(r * 0.15, 0.15, 0.5));
            CloudPtr tgt = (leaf <= 0.16f) ? submap_kf1_base : VoxelGrid(submap_kf1_base, leaf);
            CloudPtr src = (leaf <= 0.16f) ? submap_kf2_base : VoxelGrid(submap_kf2_base, leaf);
            if (tgt->size() < 30 || src->size() < 20) {
                return AlignResult();
            }

            ndt.AddTarget(tgt);
            ndt.ComputeTargetGrids();
            ndt.setInputSource(src);
            if (StopRegistration()) return AlignResult();
            ndt.align(*output, T_cur);
            if (StopRegistration() || (live && ndt.getFinalNumIteration() > 10)) return AlignResult();

            Mat4f next_T = ndt.getFinalTransformation();
            if (!next_T.allFinite()) {
                return AlignResult();
            }
            T_cur = next_T;

            if (std::abs(r - 1.0) < 0.05) {
                score_1m = ndt.getTransformationProbability();
                converged_1m = ndt.hasConverged();
            }
        }

        if (!converged_1m || !std::isfinite(score_1m) || score_1m <= options_.ndt_score_th_) {
            if (!live) LOG(INFO) << "lc NDT gate: converged=" << converged_1m << ", score=" << score_1m;
            return AlignResult();
        }

        bool ok_1m = false;
        SE3 T_12 = Matrix4fToSE3(T_cur, &ok_1m);
        if (!ok_1m) {
            return AlignResult();
        }

        // Fine 0.5 m NDT polish for sub-decimeter Z / pitch / roll / wall accuracy.
        if (!live) {
            NDTType ndt_fine;
            ndt_fine.setNumThreads(threads_);
            ndt_fine.setAbortPredicate([this] { return StopRegistration(); });
            ndt_fine.setNeighborhoodSearchMethod(pclomp::DIRECT7);
            ndt_fine.setTransformationEpsilon(1e-3);
            ndt_fine.setStepSize(0.1);
            ndt_fine.setMaximumIterations(30);
            ndt_fine.setResolution(0.5f);

            CloudPtr tgt_fine = submap_kf1_base;
            CloudPtr src_fine = submap_kf2_base;
            if (tgt_fine->size() >= 50 && src_fine->size() >= 30) {
                ndt_fine.AddTarget(tgt_fine);
                ndt_fine.ComputeTargetGrids();
                ndt_fine.setInputSource(src_fine);
                ndt_fine.align(*output, T_cur);
                if (StopRegistration()) return AlignResult();
                bool ok_fine = false;
                SE3 T_12_fine = Matrix4fToSE3(ndt_fine.getFinalTransformation(), &ok_fine);
                if (ok_fine && ndt_fine.hasConverged()) {
                    SE3 polish_delta = T_12.inverse() * T_12_fine;
                    double d_trans = polish_delta.translation().norm();
                    double d_rot_deg = polish_delta.so3().log().norm() * 180.0 / M_PI;
                    if (d_trans < 0.8 && d_rot_deg < 4.0) {
                        T_12 = T_12_fine;
                    }
                }
            }
        }

        return evaluate_alignment(T_12, score_1m);
    };

    auto is_better_align = [](const AlignResult& cand, const AlignResult& cur) -> bool {
        if (!cand.valid) return false;
        if (!cur.valid) return true;
        if (cand.inlier_ratio > cur.inlier_ratio + 0.05 && cand.median_dist <= cur.median_dist + 0.02) return true;
        if (cand.score_1m > cur.score_1m * 1.10 && cand.median_dist < cur.median_dist) return true;
        return false;
    };

    if (live) {
        const auto fast = run_ndt_schedule({1.0}, T_12_init);
        if (fast.valid && fast.inlier_ratio >= 0.72 && fast.median_dist <= 0.16) {
            const SE3 delta = T_12_init.inverse() * fast.T_12;
            if (delta.translation().norm() <= kSmallCorrTransTh &&
                delta.so3().log().norm() <= kSmallCorrRotDegTh * M_PI / 180.0) {
                c.Tij_ = fast.T_12;
                c.ndt_score_ = fast.score_1m;
                c.overlap_ = fast.inlier_ratio;
            }
        }
        return;
    }

    // Hypothesis 1a: direct local fine schedule {2.0, 1.0} + 0.5 m polish.
    AlignResult best = run_ndt_schedule({2.0, 1.0}, seed ? *seed : T_12_init);

    if (seed && !best.valid) return;

    // Hypothesis 1b: vertical Z-drift pre-alignment + fine {2.0, 1.0} + 0.5 m polish.
    // Bridges multi-meter vertical Z drift without blurring XY/yaw at 5 m coarse resolution.
    SE3 T_12_z = T_12_init;
    bool has_z_shift = false;
    {
        auto low_z_percentile = [](const CloudPtr& cloud, const Vec2f& center_xy) -> std::pair<bool, double> {
            std::vector<float> zs;
            zs.reserve(cloud->size());
            for (const auto& pt : cloud->points) {
                if (!pt.getVector3fMap().allFinite()) continue;
                const float dx = pt.x - center_xy.x();
                const float dy = pt.y - center_xy.y();
                if (dx * dx + dy * dy <= 25.0f * 25.0f) {
                    zs.push_back(pt.z);
                }
            }
            if (zs.size() < 40) return {false, 0.0};
            size_t idx = zs.size() / 6;  // ~16th percentile (ground/lower surface)
            std::nth_element(zs.begin(), zs.begin() + idx, zs.end());
            return {true, static_cast<double>(zs[idx])};
        };

        CloudPtr src_init_tf(new PointCloudType);
        pcl::transformPointCloud(*src_verify, *src_init_tf, T_12_init.matrix());
        auto [ok1, z1] = low_z_percentile(tgt_verify, Vec2f::Zero());
        auto [ok2, z2] = low_z_percentile(src_init_tf, T_12_init.translation().head<2>().cast<float>());
        if (ok1 && ok2) {
            const double dz = z1 - z2;
            if (std::abs(dz) >= 0.5 && std::abs(dz) <= 12.0) {
                T_12_z.translation().z() += dz;
                has_z_shift = true;
            }
        }
    }

    if (!seed && !best.valid && !StopRegistration()) {
        // Work along measured gravity, including when the map axes are tilted.
        const Vec3d gravity = kf1->GetState().grav_.vec_;
        if (gravity.allFinite() && gravity.norm() > 1e-3) {
            const Vec3d up = kf1->GetLIOPose().so3().inverse() * (-gravity.normalized());
            PointCloudType src_projected;
            pcl::transformPointCloud(*src_verify, src_projected, T_12_init.matrix());
            const auto shift = SurfaceShift(*tgt_verify, src_projected, up);
            if (shift && shift->norm() >= 0.5 && shift->norm() <= max_corr_trans) {
                SE3 seed = T_12_init;
                seed.translation() += *shift;
                AlignResult shared = run_ndt_schedule({5.0, 2.5, 1.0}, seed);
                if (shared.valid) best = shared;
            }
        }
    }

    const bool need_z_fine =
        !seed && has_z_shift && (!best.valid || best.inlier_ratio < 0.78 || best.median_dist > 0.15 || best.score_1m < 1.8);
    if (need_z_fine) {
        AlignResult z_fine = run_ndt_schedule({2.0, 1.0}, T_12_z);
        if (is_better_align(z_fine, best)) {
            best = z_fine;
        }
    }

    // Hypothesis 2: coarse-to-fine recovery {5.0, 2.5, 1.0} + 0.5 m polish
    // only when local fine registrations did not achieve a tight lock.
    // Always try T_12_init first (robust under large horizontal offset near terrain slopes),
    // then T_12_z if still not tightly locked.
    const bool need_coarse =
        !best.valid || best.inlier_ratio < 0.72 || best.median_dist > 0.16 || best.score_1m < 1.5;
    if (!seed && need_coarse) {
        AlignResult coarse = run_ndt_schedule({5.0, 2.5, 1.0}, T_12_init);
        if (is_better_align(coarse, best)) {
            best = coarse;
        }
        if (has_z_shift && (!best.valid || best.inlier_ratio < 0.72 || best.median_dist > 0.16)) {
            AlignResult coarse_z = run_ndt_schedule({5.0, 2.5, 1.0}, T_12_z);
            if (is_better_align(coarse_z, best)) {
                best = coarse_z;
            }
        }
        // Wide-basin recovery {10.0, 5.0, 2.5, 1.0} for >10 m open-loop drift on long loops.
        if (!best.valid || best.inlier_ratio < 0.68) {
            AlignResult wide = run_ndt_schedule({10.0, 5.0, 2.5, 1.0}, T_12_init);
            if (is_better_align(wide, best)) {
                best = wide;
            }
            if (has_z_shift && (!best.valid || best.inlier_ratio < 0.68)) {
                AlignResult wide_z = run_ndt_schedule({10.0, 5.0, 2.5, 1.0}, T_12_z);
                if (is_better_align(wide_z, best)) {
                    best = wide_z;
                }
            }
        }
    }

    if (!best.valid) {
        LOG(INFO) << "lc reject " << c.idx1_ << "->" << c.idx2_ << ": score=" << best.score_1m
                  << ", overlap=" << best.inlier_ratio << ", med_d=" << best.median_dist
                  << "m, tilt=" << best.tilt_deg << "deg";
        return;
    }

    if (StopRegistration()) return;
    // Sub-centimeter point-to-plane ICP polish to remove 0.5 m NDT voxel quantization bias.
    const auto icp_res =
        revisit_refine::PolishPointToPlaneICP(submap_kf1_base, submap_kf2_base, best.T_12, kf1->GetOptPose());
    if (icp_res.ok) {
        AlignResult polished = evaluate_alignment(icp_res.T_12, best.score_1m);
        if (polished.valid && polished.inlier_ratio >= best.inlier_ratio - 0.03) {
            best = polished;
        }
    }

    SE3 corr = T_12_init.inverse() * best.T_12;
    const double corr_t_chk = corr.translation().norm();
    const double corr_r_chk = corr.so3().log().norm() * 180.0 / M_PI;
    // Reject 1D featureless corridor sliding on large corrections using horizontal 2D normal observability.
    if (seed && (!icp_res.ok || icp_res.rms > 0.10)) return;
    if (icp_res.ok && (corr_t_chk > kSmallCorrTransTh || corr_r_chk > kSmallCorrRotDegTh) &&
        icp_res.horiz_eig_ratio < 0.035 && icp_res.horiz_eig_min < 6.0) {
        LOG(INFO) << "lc reject 1D-degenerate " << c.idx1_ << "->" << c.idx2_
                  << ": horiz_ratio=" << icp_res.horiz_eig_ratio
                  << ", horiz_min=" << icp_res.horiz_eig_min
                  << ", corr_t=" << corr_t_chk << "m";
        return;
    }

    LOG(INFO) << "lc verified " << c.idx1_ << "->" << c.idx2_ << ": score=" << best.score_1m
              << ", overlap=" << best.inlier_ratio << ", med_d=" << best.median_dist
              << "m, tilt=" << best.tilt_deg << "deg, icp_rms=" << icp_res.rms
              << "m, h_ratio=" << icp_res.horiz_eig_ratio
              << ", corr_xyz=" << corr.translation().transpose();

    c.Tij_ = best.T_12;
    c.ndt_score_ = best.score_1m;
    c.overlap_ = best.inlier_ratio;
}

bool LoopClosing::FindConsistentPendingPeer(const LoopCandidate& c, LoopCandidate* matched_peer) const {
    for (auto it = pending_loops_.rbegin(); it != pending_loops_.rend(); ++it) {
        const auto& p = *it;
        if (c.idx2_ <= p.idx2_) {
            continue;
        }
        const int64_t d2 = static_cast<int64_t>(c.idx2_) - static_cast<int64_t>(p.idx2_);
        const int64_t d1 = std::abs(static_cast<int64_t>(c.idx1_) - static_cast<int64_t>(p.idx1_));
        if (d2 < kPcmMinKfSep || d2 > kPcmMaxKfSep || d1 > kPcmMaxKfSep) {
            continue;
        }
        // Check local SE(3) cycle consistency around (p.idx1 -> c.idx1 -> c.idx2 -> p.idx2 -> p.idx1)
        // using locally accurate LIO relative odometry.
        SE3 T_p1_c1 = all_keyframes_.at(p.idx1_)->GetLIOPose().inverse() * all_keyframes_.at(c.idx1_)->GetLIOPose();
        SE3 T_p2_c2 = all_keyframes_.at(p.idx2_)->GetLIOPose().inverse() * all_keyframes_.at(c.idx2_)->GetLIOPose();
        SE3 cycle = p.Tij_.inverse() * T_p1_c1 * c.Tij_ * T_p2_c2.inverse();
        double cyc_t = cycle.translation().norm();
        double cyc_r_deg = cycle.so3().log().norm() * 180.0 / M_PI;
        LOG(INFO) << "lc PCM residual: translation=" << cyc_t << ", rotation_deg=" << cyc_r_deg;
        if (cyc_t <= kPcmMaxTransErr && cyc_r_deg <= kPcmMaxRotErrDeg) {
            if (matched_peer) {
                *matched_peer = p;
            }
            LOG(INFO) << "lc pcm confirmed " << c.idx1_ << "->" << c.idx2_
                      << " with peer " << p.idx1_ << "->" << p.idx2_
                      << " (cyc_t=" << cyc_t << "m, cyc_r=" << cyc_r_deg << "deg)";
            return true;
        }
    }
    return false;
}

double LoopClosing::ComputeActiveQuadraticChi2() const {
    double total = 0.0;
    for (const auto& e : edge_odom_) {
        e->ComputeError();
        total += e->Chi2();
    }
    for (const auto& e : edge_loops_) {
        if (e->Level() == 0) {
            e->ComputeError();
            total += e->Chi2();
        }
    }
    return total;
}

void LoopClosing::PoseOptimization() {
    auto v = std::make_shared<miao::VertexSE3>();
    v->SetId(cur_kf_->GetGraphID());
    v->SetEstimate(cur_kf_->GetOptPose());
    if (kf_vert_.empty()) {
        v->SetFixed(true);
    }

    optimizer_->AddVertex(v);
    kf_vert_.emplace_back(v);

    // Sequential odometry constraint (id - 1 -> id).
    if (cur_kf_->GetGraphID() > 0) {
        int prev_id = static_cast<int>(cur_kf_->GetGraphID()) - 1;
        auto prev_kf = all_keyframes_.at(prev_id);
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(prev_kf->GetGraphID()));
        e->SetVertex(1, v);

        SE3 motion = prev_kf->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
        e->SetMeasurement(motion);
        e->SetInformation(info_motion_);
        optimizer_->AddEdge(e);
        edge_odom_.emplace_back(e);
    }

    if (options_.with_height_) {
        auto e = std::make_shared<miao::EdgeHeightPrior>();
        e->SetVertex(0, v);
        e->SetMeasurement(0);
        e->SetInformation(Mat1d::Identity() * 1.0 / (options_.height_noise_ * options_.height_noise_));
        optimizer_->AddEdge(e);
    }

    ApplyLoopConstraints(cur_kf_->GetGraphID());
}

void LoopClosing::ApplyLoopConstraints(uint64_t cur_id) {
    // Prune stale pending candidates outside the PCM window.
    pending_loops_.erase(
        std::remove_if(pending_loops_.begin(), pending_loops_.end(),
                       [cur_id](const LoopCandidate& p) {
                           return cur_id > p.idx2_ && (cur_id - p.idx2_) > static_cast<uint64_t>(kPcmMaxKfSep);
                       }),
        pending_loops_.end());

    if (optimizer_->GetEdges().empty()) {
        return;
    }

    // Without new loop edges (and without height priors), the newly added vertex is
    // already initialized at the exact relative-odometry optimum.
    if (candidates_.empty() && !options_.with_height_) {
        return;
    }

    optimizer_->SetVerbose(false);
    bool updated_poses = false;

    auto try_commit_loop = [&](const LoopCandidate& c) -> bool {
        const double J_before = ComputeActiveQuadraticChi2();
        std::vector<SE3> before_solve;
        before_solve.reserve(kf_vert_.size());
        for (const auto& vert : kf_vert_) {
            before_solve.push_back(vert->Estimate());
        }

        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(c.idx1_));
        e->SetVertex(1, optimizer_->GetVertex(c.idx2_));
        e->SetMeasurement(c.Tij_);
        e->SetInformation(info_loops_);

        auto rk = std::make_shared<miao::RobustKernelHuber>();
        rk->SetDelta(options_.rk_loop_th_);
        e->SetRobustKernel(rk);

        optimizer_->AddEdge(e);
        edge_loops_.emplace_back(e);

        optimizer_->InitializeOptimization(0);
        optimizer_->Optimize(Live() ? 6 : 50);

        bool finite_poses = true;
        for (const auto& vert : kf_vert_) {
            SE3 p = vert->Estimate();
            if (!p.translation().allFinite() || !p.so3().unit_quaternion().coeffs().allFinite()) {
                finite_poses = false;
                break;
            }
        }

        e->ComputeError();
        const double e_chi2 = e->Chi2();
        const double J_after = ComputeActiveQuadraticChi2();
        const double delta_J = J_after - J_before;

        const bool reject = !finite_poses || !std::isfinite(e_chi2) || !std::isfinite(delta_J) ||
                            e_chi2 > kMaxLoopEdgeChi2 || delta_J > kMaxLoopDeltaJ;
        if (reject) {
            e->SetLevel(1);
            for (size_t i = 0; i < kf_vert_.size(); ++i) {
                kf_vert_[i]->SetEstimate(before_solve[i]);
            }
            LOG(INFO) << "lc pgo reject " << c.idx1_ << "->" << c.idx2_
                      << ": e_chi2=" << e_chi2 << ", delta_J=" << delta_J;
            return false;
        }
        LOG(INFO) << "lc pgo accept " << c.idx1_ << "->" << c.idx2_
                  << ": e_chi2=" << e_chi2 << ", delta_J=" << delta_J;
        return true;
    };

    if (candidates_.empty()) {
        if (options_.optimize_on_every_keyframe_) {
            optimizer_->InitializeOptimization(0);
            optimizer_->Optimize(Live() ? 6 : 50);
            updated_poses = true;
        }
    } else {
        for (const auto& c : candidates_) {
            SE3 T_cur_rel = kf_vert_.at(c.idx1_)->Estimate().inverse() * kf_vert_.at(c.idx2_)->Estimate();
            SE3 corr = T_cur_rel.inverse() * c.Tij_;
            const double corr_t = corr.translation().norm();
            const double corr_r_deg = corr.so3().log().norm() * 180.0 / M_PI;

            if (corr_t <= kSmallCorrTransTh && corr_r_deg <= kSmallCorrRotDegTh) {
                if (try_commit_loop(c)) {
                    updated_poses = true;
                    last_loop_kf_ = all_keyframes_.at(cur_id);
                } else if (Live()) {
                    deferred_.emplace(c.idx1_, c.idx2_);
                }
            } else {
                // Large correction: require stronger geometric overlap and score in addition to
                // pairwise consistency so low-overlap parallel-corridor aliases cannot poison the graph.
                const double min_overlap = (corr_r_deg > 6.0) ? 0.72 : 0.62;
                constexpr double kLargeCorrMinScore = 1.5;
                if (c.overlap_ < min_overlap || c.ndt_score_ < kLargeCorrMinScore) {
                    LOG(INFO) << "lc reject large-corr low-overlap " << c.idx1_ << "->" << c.idx2_
                              << ": overlap=" << c.overlap_ << ", score=" << c.ndt_score_
                              << ", corr_t=" << corr_t << "m, corr_r=" << corr_r_deg << "deg";
                    continue;
                }
                LoopCandidate peer;
                if (FindConsistentPendingPeer(c, &peer)) {
                    bool ok_cur = try_commit_loop(c);
                    if (ok_cur) {
                        updated_poses = true;
                        last_loop_kf_ = all_keyframes_.at(cur_id);
                        // Also try committing its consistent peer for extra geometric rigidity.
                        try_commit_loop(peer);
                        pending_loops_.clear();
                    }
                } else {
                    pending_loops_.push_back(c);
                    LOG(INFO) << "lc pending (awaiting PCM peer) " << c.idx1_ << "->" << c.idx2_
                              << ": corr_t=" << corr_t << "m, corr_r=" << corr_r_deg << "deg";
                }
            }
        }
    }

    int cnt_outliers = 0;
    for (const auto& e : edge_loops_) {
        if (e->Level() != 0) {
            ++cnt_outliers;
        }
    }

    if (options_.verbose_) {
        LOG(INFO) << "loop outliers: " << cnt_outliers << "/" << edge_loops_.size();
    }

    if (updated_poses) {
        for (auto& vert : kf_vert_) {
            SE3 pose = vert->Estimate();
            all_keyframes_[vert->GetId()]->SetOptPose(pose);
        }

        SyncSubKeyframePoses();

        if (loop_cb_ && !refining_) {
            loop_cb_();
        }

        LOG(INFO) << "optimize finished, active loops: " << (edge_loops_.size() - cnt_outliers)
                  << "/" << edge_loops_.size();
    }
}

void LoopClosing::SyncSubKeyframePoses() {
    if (trajectory_keyframes_.empty()) {
        return;
    }
    std::vector<size_t> bb_indices;
    bb_indices.reserve(all_keyframes_.size());
    for (size_t i = 0; i < trajectory_keyframes_.size(); ++i) {
        if (trajectory_keyframes_[i]->IsBackbone()) {
            bb_indices.push_back(i);
        }
    }
    if (bb_indices.empty()) {
        return;
    }

    // Geodesic SE(3) interpolation between forward/backward LIO propagation from adjacent
    // optimized backbone keyframes: zero lever-arm, exact at both endpoints, preserves high-rate attitude.
    for (size_t b = 0; b + 1 < bb_indices.size(); ++b) {
        const size_t ia = bb_indices[b];
        const size_t ib = bb_indices[b + 1];
        if (ib <= ia + 1) {
            continue;
        }
        const auto& kf_a = trajectory_keyframes_[ia];
        const auto& kf_b = trajectory_keyframes_[ib];
        const SE3 L_a_inv = kf_a->GetLIOPose().inverse();
        const SE3 L_b_inv = kf_b->GetLIOPose().inverse();
        const SE3 O_a = kf_a->GetOptPose();
        const SE3 O_b = kf_b->GetOptPose();
        const double t_a = kf_a->GetState().timestamp_;
        const double t_b = kf_b->GetState().timestamp_;
        const double denom = t_b - t_a;

        for (size_t k = ia + 1; k < ib; ++k) {
            const auto& kf_k = trajectory_keyframes_[k];
            const SE3 L_k = kf_k->GetLIOPose();
            const double s =
                (denom > 1e-6) ? std::clamp((kf_k->GetState().timestamp_ - t_a) / denom, 0.0, 1.0)
                               : static_cast<double>(k - ia) / static_cast<double>(ib - ia);
            const SE3 P_fwd = O_a * (L_a_inv * L_k);
            const SE3 P_bwd = O_b * (L_b_inv * L_k);
            const SE3 O_k = P_fwd * SE3::exp(s * (P_fwd.inverse() * P_bwd).log());
            if (O_k.translation().allFinite() && O_k.so3().unit_quaternion().coeffs().allFinite()) {
                kf_k->SetOptPose(O_k);
            }
        }
    }

    // Propagate any trailing sub-keyframes after the final backbone keyframe.
    const size_t ilast = bb_indices.back();
    if (ilast + 1 < trajectory_keyframes_.size()) {
        const auto& kf_last = trajectory_keyframes_[ilast];
        const SE3 L_last_inv = kf_last->GetLIOPose().inverse();
        const SE3 O_last = kf_last->GetOptPose();
        for (size_t k = ilast + 1; k < trajectory_keyframes_.size(); ++k) {
            const auto& kf_k = trajectory_keyframes_[k];
            kf_k->SetOptPose(O_last * (L_last_inv * kf_k->GetLIOPose()));
        }
    }
}

void LoopClosing::VerifyPendingRevisit() {
    // A strong late match can be left without a PCM peer at shutdown. Use its
    // transform only as a search seed for another scan group. All geometry,
    // observability, PCM and graph checks still apply independently.
    const LoopCandidate anchor = pending_loops_.back();
    const auto pose = [&](uint64_t i) { return all_keyframes_[i]->GetLIOPose(); };
    const SE3 correction = pose(anchor.idx1_) * anchor.Tij_ * pose(anchor.idx2_).inverse();
    for (int offset : {kPcmMinKfSep, 2 * kPcmMinKfSep, 3 * kPcmMinKfSep}) {
        if (StopRegistration() || anchor.idx2_ <= offset) break;
        const uint64_t j = anchor.idx2_ - offset;
        const SE3 predicted = correction * pose(j);
        uint64_t nearest = 0;
        double best_dist = kMaxAlignedPairDist;
        for (uint64_t i = 0; i < j; ++i) {
            if (j - i < options_.closest_id_th_ ||
                std::abs(static_cast<int64_t>(i) - static_cast<int64_t>(anchor.idx1_)) > kPcmMaxKfSep) continue;
            const double distance = (pose(i).translation() - predicted.translation()).norm();
            if (distance < best_dist && cum_path_len_[j] - cum_path_len_[i] >= 2.5 * std::max(distance, 6.0)) {
                nearest = i;
                best_dist = distance;
            }
        }
        if (best_dist >= kMaxAlignedPairDist) continue;
        const SE3 seed = pose(nearest).inverse() * predicted;
        LoopCandidate peer(nearest, j);
        ComputeForCandidate(peer, &seed);
        const SE3 predicted_rel = all_keyframes_[nearest]->GetOptPose().inverse() * all_keyframes_[j]->GetOptPose();
        const double rotation = (predicted_rel.inverse() * peer.Tij_).so3().log().norm();
        if (StopRegistration() || peer.overlap_ < (rotation > 6 * M_PI / 180 ? 0.72 : 0.62) ||
            peer.ndt_score_ < 1.5) continue;
        pending_loops_.push_back(peer);
        candidates_ = {anchor};
        ApplyLoopConstraints(anchor.idx2_);
        if (pending_loops_.empty()) break;
    }
}

void LoopClosing::RefineDeferredLoops() {
    // A recording may stop between retries. Check the last backbone frame
    // once, without changing the live retry cadence or duplicating an edge.
    if (last_kf_ && last_attempt_kf_ != last_kf_ &&
        (!last_loop_kf_ || last_kf_->GetGraphID() - last_loop_kf_->GetGraphID() > options_.loop_kf_gap_)) {
        last_attempt_kf_.reset();
        DetectLoopCandidates();
        for (const auto& c : candidates_) deferred_.emplace(c.idx1_, c.idx2_);
    }
    if (deferred_.empty() && pending_loops_.empty()) return;

    // Spend the bounded registration budget on nearby revisits first. Process
    // the selected pairs chronologically so the PCM window stays causal.
    using Pair = std::pair<uint64_t, uint64_t>;
    std::vector<std::pair<double, Pair>> ranked;
    for (const auto& pair : deferred_) {
        const auto [i, j] = pair;
        const Vec3d diff = all_keyframes_[i]->GetOptPose().translation() -
                           all_keyframes_[j]->GetOptPose().translation();
        const double distance = diff.head<2>().norm();
        if (distance <= kMaxAlignedPairDist) ranked.emplace_back(distance, pair);
    }
    std::sort(ranked.begin(), ranked.end());
    if (ranked.size() > kMaxSaveAttempts) ranked.resize(kMaxSaveAttempts);
    std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
        return a.second.second != b.second.second ? a.second.second < b.second.second : a.first < b.first;
    });

    LOG(INFO) << "lc save: selected " << ranked.size() << "/" << deferred_.size() << " deferred pairs";
    refining_ = true;
    deadline_ = Clock::now() + kSaveRegistrationBudget;
    size_t completed = 0;
    for (const auto& item : ranked) {
        if (StopRegistration()) break;
        const auto [i, j] = item.second;
        LoopCandidate candidate(i, j);
        ComputeForCandidate(candidate);
        if (StopRegistration()) break;
        ++completed;
        if (candidate.ndt_score_ > options_.ndt_score_th_) {
            candidates_ = {candidate};
            ApplyLoopConstraints(j);
        }
    }
    LOG(INFO) << "lc save: completed " << completed << "/" << ranked.size();
    if (!pending_loops_.empty() && !StopRegistration()) VerifyPendingRevisit();
    pending_loops_.clear();
    candidates_.clear();
    deferred_.clear();
    deadline_ = Clock::time_point::max();
    refining_ = false;
}

void LoopClosing::Finalize() {
    WaitUntilIdle();
    if (all_keyframes_.empty() || finalized_kf_count_ == trajectory_keyframes_.size()) {
        return;
    }

    RefineDeferredLoops();
    bool has_active_loop = false;
    for (const auto& e : edge_loops_) {
        if (e->Level() == 0) {
            has_active_loop = true;
            break;
        }
    }
    if (!has_active_loop && !options_.with_height_) {
        SyncSubKeyframePoses();
        finalized_kf_count_ = trajectory_keyframes_.size();
        return;
    }

    // 1. Full high-precision pose-graph polish across all accepted loop constraints.
    if (optimizer_ && !kf_vert_.empty()) {
        optimizer_->SetVerbose(false);
        optimizer_->InitializeOptimization(0);
        std::vector<SE3> previous;
        for (const auto& vertex : kf_vert_) previous.emplace_back(vertex->Estimate());
        optimizer_->Optimize(150);
        bool finite_poses = true;
        for (const auto& vert : kf_vert_) {
            const SE3 p = vert->Estimate();
            if (!p.translation().allFinite() || !p.so3().unit_quaternion().coeffs().allFinite()) {
                finite_poses = false;
                break;
            }
        }
        if (!finite_poses) {
            for (size_t i = 0; i < previous.size(); ++i) kf_vert_[i]->SetEstimate(previous[i]);
            LOG(ERROR) << "lc finalize nonfinite, restored graph";
        } else {
            for (auto& vert : kf_vert_) {
                all_keyframes_[vert->GetId()]->SetOptPose(vert->Estimate());
            }
        }
    }

    // 2. Coordinate-free revisit surface point-to-plane bundle refinement around verified loops.
    if (has_active_loop && !options_.with_height_) {
        const auto bres =
            revisit_refine::RefineRevisitSurfaces(all_keyframes_, edge_loops_, info_motion_, info_loops_);
        if (bres.changed) {
            for (auto& vert : kf_vert_) {
                vert->SetEstimate(all_keyframes_[vert->GetId()]->GetOptPose());
            }
        }
    }

    SyncSubKeyframePoses();

    if (loop_cb_) {
        loop_cb_();
    }
    finalized_kf_count_ = trajectory_keyframes_.size();
    LOG(INFO) << "loop closing finalize complete across " << all_keyframes_.size()
              << " backbone / " << trajectory_keyframes_.size() << " total keyframes";
}

}  // namespace lightning
