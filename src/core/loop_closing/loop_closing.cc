//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>
#include <vector>
#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "utils/pointcloud_utils.h"

#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/ndt.h>

#include "core/opti_algo/algo_select.h"
#include "core/robust_kernel/cauchy.h"
#include "core/types/edge_se3.h"
#include "core/types/edge_se3_height_prior.h"
#include "core/types/edge_se3_prior.h"
#include "core/types/vertex_se3.h"
#include "io/yaml_io.h"

namespace lightning {

namespace {

// Estimate a data-driven lower-quantile vertical offset between two 3D clouds
// in the target frame (purely geometric, makes no flat-world z=0 assumption).
bool EstimateCloudVerticalOffset(const CloudPtr& tgt, const CloudPtr& src, const Mat4f& T_init, double& dz_out) {
    if (!tgt || !src || tgt->size() < 50 || src->size() < 30) {
        return false;
    }
    CloudPtr src_in_tgt(new PointCloudType);
    pcl::transformPointCloud(*src, *src_in_tgt, T_init);

    // Compute XY centroid of transformed source to restrict target ground quantile to overlapping footprint
    double sx = 0.0, sy = 0.0;
    std::vector<float> src_zs;
    src_zs.reserve(src_in_tgt->size());
    for (const auto& pt : src_in_tgt->points) {
        if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
            sx += pt.x;
            sy += pt.y;
            src_zs.push_back(pt.z);
        }
    }
    if (src_zs.size() < 30) {
        return false;
    }
    sx /= src_zs.size();
    sy /= src_zs.size();

    std::vector<float> tgt_zs;
    tgt_zs.reserve(tgt->size());
    const double radius_sq = 35.0 * 35.0;
    for (const auto& pt : tgt->points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
            continue;
        }
        double dx = pt.x - sx;
        double dy = pt.y - sy;
        if (dx * dx + dy * dy <= radius_sq) {
            tgt_zs.push_back(pt.z);
        }
    }
    // Fall back to full target submap if XY offset is larger than 35m
    if (tgt_zs.size() < 50) {
        tgt_zs.clear();
        for (const auto& pt : tgt->points) {
            if (std::isfinite(pt.z)) {
                tgt_zs.push_back(pt.z);
            }
        }
    }
    if (tgt_zs.size() < 50) {
        return false;
    }

    size_t idx_s = static_cast<size_t>(0.15 * src_zs.size());
    size_t idx_t = static_cast<size_t>(0.15 * tgt_zs.size());
    std::nth_element(src_zs.begin(), src_zs.begin() + idx_s, src_zs.end());
    std::nth_element(tgt_zs.begin(), tgt_zs.begin() + idx_t, tgt_zs.end());
    dz_out = static_cast<double>(tgt_zs[idx_t]) - static_cast<double>(src_zs[idx_s]);
    return std::isfinite(dz_out);
}

double RunMultiScaleNDT(const CloudPtr& tgt, const CloudPtr& src,
                        const std::vector<std::pair<double, float>>& stages,
                        Mat4f& T_inout) {
    CloudPtr output(new PointCloudType);
    double last_score = 0.0;
    for (const auto& st : stages) {
        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        ndt.setTransformationEpsilon(0.01);
        ndt.setStepSize(0.5);
        ndt.setMaximumIterations(40);
        ndt.setResolution(st.first);

        CloudPtr tgt_ds = VoxelGrid(tgt, st.second);
        CloudPtr src_ds = VoxelGrid(src, st.second);
        if (tgt_ds->size() < 50 || src_ds->size() < 30) {
            return 0.0;
        }
        ndt.setInputTarget(tgt_ds);
        ndt.setInputSource(src_ds);
        ndt.align(*output, T_inout);
        if (ndt.hasConverged()) {
            T_inout = ndt.getFinalTransformation();
            last_score = ndt.getTransformationProbability();
        }
    }
    return std::isfinite(last_score) ? last_score : 0.0;
}

}  // namespace

LoopClosing::~LoopClosing() {
    if (options_.online_mode_) {
        kf_thread_.Quit();
    }
}

void LoopClosing::Init(const std::string yaml_path) {
    miao::OptimizerConfig config(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                 miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    config.incremental_mode_ = true;
    optimizer_ = miao::SetupOptimizer<6, 3>(config);

    info_motion_.setIdentity();
    info_motion_.block<3, 3>(0, 0) =
        Mat3d::Identity() * 1.0 / (options_.motion_trans_noise_ * options_.motion_trans_noise_);
    info_motion_.block<3, 3>(3, 3) =
        Mat3d::Identity() * 1.0 / (options_.motion_rot_noise_ * options_.motion_rot_noise_);

    info_loops_.setIdentity();
    info_loops_.block<3, 3>(0, 0) = Mat3d::Identity() * 1.0 / (options_.loop_trans_noise_ * options_.loop_trans_noise_);
    info_loops_.block<3, 3>(3, 3) = Mat3d::Identity() * 1.0 / (options_.loop_rot_noise_ * options_.loop_rot_noise_);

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
        LOG(INFO) << "loop closing module is running in online mode";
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
    if (kf == last_kf_) {
        return;
    }

    cur_kf_ = kf;
    if (all_keyframes_.empty()) {
        kf_arc_lengths_.push_back(0.0);
        cur_kf_->SetOptPose(cur_kf_->GetLIOPose());
    } else {
        auto prev_kf = all_keyframes_.back();
        double step = (kf->GetLIOPose().translation() - prev_kf->GetLIOPose().translation()).norm();
        kf_arc_lengths_.push_back(kf_arc_lengths_.back() + step);
        // Re-propagate OptPose from the latest backend-optimized keyframe so online async
        // queueing never feeds stale pre-loop-closure poses into detection or graph init.
        SE3 delta = prev_kf->GetLIOPose().inverse() * kf->GetLIOPose();
        cur_kf_->SetOptPose(prev_kf->GetOptPose() * delta);
    }
    all_keyframes_.emplace_back(kf);

    DetectLoopCandidates(false);

    if (options_.verbose_) {
        LOG(INFO) << "lc: get kf " << cur_kf_->GetID() << " candi: " << candidates_.size();
    }

    ComputeLoopCandidates();
    PoseOptimization();

    last_kf_ = kf;
}

void LoopClosing::Finalize() {
    WaitUntilIdle();
    if (all_keyframes_.empty() || !cur_kf_) {
        return;
    }

    bool ran_final_opt = false;
    if (all_keyframes_.size() > static_cast<size_t>(options_.closest_id_th_) &&
        cur_kf_ != last_loop_kf_ && cur_kf_ != last_attempt_kf_) {
        DetectLoopCandidates(true);
        if (!candidates_.empty()) {
            LOG(INFO) << "lc finalize: checking tail kf " << cur_kf_->GetID()
                      << " candi: " << candidates_.size();
            ComputeLoopCandidates();
            if (!candidates_.empty()) {
                OptimizeGraph(true);
                ran_final_opt = true;
            }
        }
    }

    if (!ran_final_opt && !edge_loops_.empty() && !options_.optimize_on_every_keyframe_) {
        candidates_.clear();
        OptimizeGraph(true);
    }
}

std::vector<double> LoopClosing::ComputeGraphArcDistances(int src_id) const {
    const int n = static_cast<int>(all_keyframes_.size());
    std::vector<double> dist(n, std::numeric_limits<double>::infinity());
    if (src_id < 0 || src_id >= n) {
        return dist;
    }

    std::vector<std::vector<std::pair<int, double>>> adj(n);
    for (int i = 0; i + 1 < n; ++i) {
        double w = std::max(0.0, kf_arc_lengths_[i + 1] - kf_arc_lengths_[i]);
        adj[i].emplace_back(i + 1, w);
        adj[i + 1].emplace_back(i, w);
    }
    for (const auto& e : edge_loops_) {
        if (e->Level() != 0) {
            continue;
        }
        int u = e->GetVertex(0)->GetId();
        int v = e->GetVertex(1)->GetId();
        if (u >= 0 && u < n && v >= 0 && v < n) {
            adj[u].emplace_back(v, 0.0);
            adj[v].emplace_back(u, 0.0);
        }
    }

    using State = std::pair<double, int>;
    std::priority_queue<State, std::vector<State>, std::greater<State>> pq;
    dist[src_id] = 0.0;
    pq.emplace(0.0, src_id);
    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();
        if (d > dist[u]) {
            continue;
        }
        for (const auto& [v, w] : adj[u]) {
            double nd = d + w;
            if (nd < dist[v]) {
                dist[v] = nd;
                pq.emplace(nd, v);
            }
        }
    }
    return dist;
}

void LoopClosing::DetectLoopCandidates(bool ignore_cooldown) {
    candidates_.clear();

    auto& kfs_mapping = all_keyframes_;
    if (kfs_mapping.size() <= static_cast<size_t>(options_.closest_id_th_)) {
        return;
    }

    if (!ignore_cooldown) {
        const int eff_loop_gap = std::min(options_.loop_kf_gap_, 10);
        if (last_loop_kf_ && (int(cur_kf_->GetID()) - int(last_loop_kf_->GetID())) < eff_loop_gap) {
            return;
        }
        if (last_attempt_kf_ && int(cur_kf_->GetID()) - int(last_attempt_kf_->GetID()) < options_.loop_retry_kf_gap_) {
            return;
        }
    }

    const int cur_id = static_cast<int>(cur_kf_->GetID());
    const double cur_arc = kf_arc_lengths_[cur_id];
    const Vec3d cur_p = cur_kf_->GetOptPose().translation();
    cur_graph_dists_ = ComputeGraphArcDistances(cur_id);

    int best_id = -1;
    double best_dist = std::numeric_limits<double>::infinity();
    int cluster_start_id = -1;

    auto flush_cluster = [&]() {
        if (best_id >= 0) {
            LoopCandidate c(best_id, cur_id);
            c.Tij_ = all_keyframes_[best_id]->GetOptPose().inverse() * cur_kf_->GetOptPose();
            candidates_.emplace_back(c);
            best_id = -1;
            best_dist = std::numeric_limits<double>::infinity();
            cluster_start_id = -1;
        }
    };

    for (size_t i = 0; i < kfs_mapping.size(); ++i) {
        auto kf = kfs_mapping[i];
        int kf_id = static_cast<int>(kf->GetID());
        if (cur_id - kf_id < options_.closest_id_th_) {
            break;
        }

        double graph_arc = (kf_id >= 0 && kf_id < static_cast<int>(cur_graph_dists_.size()) &&
                            std::isfinite(cur_graph_dists_[kf_id]))
                               ? cur_graph_dists_[kf_id]
                               : (cur_arc - kf_arc_lengths_[kf_id]);
        double eff_range = std::min(options_.max_range_, graph_arc < 200.0 ? 25.0 : 40.0);

        Vec3d dt = kf->GetOptPose().translation() - cur_p;
        double t2d = dt.head<2>().norm();
        if (t2d >= eff_range) {
            continue;
        }

        double raw_arc = cur_arc - kf_arc_lengths_[kf_id];
        if (raw_arc < std::max(2.0 * t2d, 25.0)) {
            continue;
        }

        if (cluster_start_id >= 0 && (kf_id - cluster_start_id) > options_.min_id_interval_) {
            flush_cluster();
        }
        if (cluster_start_id < 0) {
            cluster_start_id = kf_id;
        }
        if (t2d < best_dist) {
            best_dist = t2d;
            best_id = kf_id;
        }
    }
    flush_cluster();

    if (candidates_.size() > 2) {
        std::sort(candidates_.begin(), candidates_.end(), [&](const LoopCandidate& a, const LoopCandidate& b) {
            double da = (all_keyframes_[a.idx1_]->GetOptPose().translation() - cur_p).head<2>().norm();
            double db = (all_keyframes_[b.idx1_]->GetOptPose().translation() - cur_p).head<2>().norm();
            return da < db;
        });
        candidates_.resize(2);
    }

    if (!candidates_.empty()) {
        last_attempt_kf_ = cur_kf_;
    }

    if (options_.verbose_ && !candidates_.empty()) {
        LOG(INFO) << "lc candi: " << candidates_.size();
    }
}

void LoopClosing::ComputeLoopCandidates() {
    if (candidates_.empty()) {
        return;
    }

    std::for_each(candidates_.begin(), candidates_.end(), [this](LoopCandidate& c) { ComputeForCandidate(c); });

    std::vector<LoopCandidate> succ_candidates;
    double best_score = options_.ndt_score_th_;
    int best_idx = -1;
    for (size_t i = 0; i < candidates_.size(); ++i) {
        const auto& lc = candidates_[i];
        LOG(INFO) << "candi " << lc.idx1_ << ", " << lc.idx2_ << " s: " << lc.ndt_score_;
        if (lc.ndt_score_ > best_score) {
            best_score = lc.ndt_score_;
            best_idx = static_cast<int>(i);
        }
    }
    if (best_idx >= 0) {
        succ_candidates.emplace_back(candidates_[best_idx]);
    }

    if (options_.verbose_) {
        LOG(INFO) << "success: " << succ_candidates.size() << "/" << candidates_.size();
    }

    candidates_.swap(succ_candidates);
}

void LoopClosing::ComputeForCandidate(lightning::LoopCandidate& c) {
    LOG(INFO) << "aligning " << c.idx1_ << " with " << c.idx2_;
    const int idx1 = static_cast<int>(c.idx1_);
    const int idx2 = static_cast<int>(c.idx2_);
    const int min_sep = std::max(options_.closest_id_th_, 20);
    auto kf1 = all_keyframes_.at(idx1);
    auto kf2 = all_keyframes_.at(idx2);

    const double graph_arc =
        (idx1 >= 0 && idx1 < static_cast<int>(cur_graph_dists_.size()) && std::isfinite(cur_graph_dists_[idx1]))
            ? cur_graph_dists_[idx1]
            : (kf_arc_lengths_[idx2] - kf_arc_lengths_[idx1]);

    // Build target submap in kf1's local frame using current OptPose,
    // strictly excluding any keyframe near kf2 to eliminate temporal self-matching.
    // Near the start of a trajectory (idx1 < target_half), shift the window forward
    // so boundary keyframes (e.g., return-to-origin at idx1 == 0) keep full submap coverage.
    const SE3 T_w1_inv = kf1->GetOptPose().inverse();
    CloudPtr submap_kf1(new PointCloudType);
    const int target_half = 14;
    const int win_start = std::max(0, idx1 - target_half);
    const int win_end = std::min(static_cast<int>(all_keyframes_.size()) - 1, win_start + 2 * target_half);
    for (int id = win_start; id <= win_end; id += 2) {
        if (idx2 - id < min_sep) {
            continue;
        }
        auto kf = all_keyframes_[id];
        CloudPtr cloud = kf->GetCloud();
        if (!cloud || cloud->empty()) {
            continue;
        }
        SE3 T_1k = T_w1_inv * kf->GetOptPose();
        CloudPtr cloud_trans(new PointCloudType);
        pcl::transformPointCloud(*cloud, *cloud_trans, T_1k.matrix());
        *submap_kf1 += *cloud_trans;
    }

    // Build compact query submap in kf2's local frame
    const SE3 T_w2_lio_inv = kf2->GetLIOPose().inverse();
    CloudPtr submap_kf2(new PointCloudType);
    for (int d = -4; d <= 0; d += 2) {
        int id = idx2 + d;
        if (id < 0 || id >= static_cast<int>(all_keyframes_.size())) {
            continue;
        }
        if (id - idx1 < min_sep) {
            continue;
        }
        auto kf = all_keyframes_[id];
        CloudPtr cloud = kf->GetCloud();
        if (!cloud || cloud->empty()) {
            continue;
        }
        SE3 T_2k = T_w2_lio_inv * kf->GetLIOPose();
        CloudPtr cloud_trans(new PointCloudType);
        pcl::transformPointCloud(*cloud, *cloud_trans, T_2k.matrix());
        *submap_kf2 += *cloud_trans;
    }

    if (submap_kf1->empty() || submap_kf2->empty()) {
        c.ndt_score_ = 0;
        return;
    }

    SE3 T12_init = kf1->GetOptPose().inverse() * kf2->GetOptPose();
    Mat4f T12 = T12_init.matrix().cast<float>();

    // Stage 1: Adaptive coarse-to-fine NDT from current OptPose estimate
    const double init_xy = T12_init.translation().head<2>().norm();
    std::vector<std::pair<double, float>> ndt_stages;
    if (graph_arc < 100.0 && init_xy < 6.0) {
        ndt_stages = {{3.0, 0.35f}, {1.0, 0.15f}};
    } else if (init_xy > 8.0) {
        ndt_stages = {{10.0, 0.8f}, {5.0, 0.5f}, {2.0, 0.25f}, {1.0, 0.15f}};
    } else {
        ndt_stages = {{5.0, 0.5f}, {2.0, 0.25f}, {1.0, 0.15f}};
    }

    double ndt_score_1m = RunMultiScaleNDT(submap_kf1, submap_kf2, ndt_stages, T12);

    // Stage 1b: Data-driven 3D vertical-profile pre-alignment for large open-loop Z drift
    // (e.g., 5 Hz skip_lidar_num=2 routes where |dz| > 5m exceeds standard NDT Z basin).
    // Preserves full 3D estimation and makes zero flat-ground assumptions.
    double dz_cloud = 0.0;
    const double max_shift_z = std::clamp(0.045 * graph_arc + 1.5, 2.0, 30.0);
    if (EstimateCloudVerticalOffset(submap_kf1, submap_kf2, T12_init.matrix().cast<float>(), dz_cloud)) {
        if (std::abs(dz_cloud) > 1.5 && std::abs(dz_cloud) <= max_shift_z &&
            (ndt_score_1m <= options_.ndt_score_th_ || (graph_arc > 150.0 && std::abs(dz_cloud) > 3.0))) {
            Mat4f T12_z = T12_init.matrix().cast<float>();
            T12_z(2, 3) += static_cast<float>(dz_cloud);
            std::vector<std::pair<double, float>> z_stages = {{8.0, 0.6f}, {4.0, 0.4f}, {2.0, 0.25f}, {1.0, 0.15f}};
            double ndt_score_z = RunMultiScaleNDT(submap_kf1, submap_kf2, z_stages, T12_z);
            LOG(INFO) << "lc z-seed " << idx1 << "->" << idx2 << ": dz_cloud=" << dz_cloud
                      << "m, score_orig=" << ndt_score_1m << ", score_z=" << ndt_score_z;
            if (ndt_score_z > ndt_score_1m + 0.05) {
                T12 = T12_z;
                ndt_score_1m = ndt_score_z;
            }
        }
    }

    if (!std::isfinite(ndt_score_1m) || ndt_score_1m <= options_.ndt_score_th_) {
        c.ndt_score_ = std::isfinite(ndt_score_1m) ? ndt_score_1m : 0.0;
        return;
    }

    // Stage 2: Fine 6-DoF GICP refinement for sub-decimeter Z / roll / pitch alignment
    CloudPtr tgt_fine = VoxelGrid(submap_kf1, 0.2f);
    CloudPtr src_fine = VoxelGrid(submap_kf2, 0.2f);
    if (tgt_fine->size() >= 100 && src_fine->size() >= 50) {
        for (double max_corr : {1.2, 0.5}) {
            pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
            gicp.setMaxCorrespondenceDistance(max_corr);
            gicp.setMaximumIterations(25);
            gicp.setTransformationEpsilon(1e-4);
            gicp.setEuclideanFitnessEpsilon(1e-4);
            gicp.setCorrespondenceRandomness(15);
            gicp.setInputTarget(tgt_fine);
            gicp.setInputSource(src_fine);
            CloudPtr gicp_out(new PointCloudType);
            gicp.align(*gicp_out, T12);
            if (gicp.hasConverged()) {
                T12 = gicp.getFinalTransformation();
            }
        }
    }

    // Stage 3: Geometric & physics-bounded verification
    Mat4d T_d = T12.cast<double>();
    if (!T_d.allFinite()) {
        c.ndt_score_ = 0.0;
        return;
    }
    Eigen::JacobiSVD<Mat3d> svd(T_d.block<3, 3>(0, 0), Eigen::ComputeFullU | Eigen::ComputeFullV);
    Mat3d R_orth = svd.matrixU() * svd.matrixV().transpose();
    if (R_orth.determinant() < 0) {
        Mat3d U = svd.matrixU();
        U.col(2) *= -1.0;
        R_orth = U * svd.matrixV().transpose();
    }
    Quatd q(R_orth);
    q.normalize();
    Vec3d t = T_d.block<3, 1>(0, 3);
    SE3 T12_final(q, t);

    CloudPtr src_aligned(new PointCloudType);
    pcl::transformPointCloud(*src_fine, *src_aligned, T12_final.matrix().cast<float>());
    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(tgt_fine);
    int inliers = 0;
    double sq_err_sum = 0.0;
    const double inlier_th_sq = 0.5 * 0.5;
    std::vector<int> nn_idx(1);
    std::vector<float> nn_sq_dist(1);
    for (const auto& pt : src_aligned->points) {
        if (kdtree.nearestKSearch(pt, 1, nn_idx, nn_sq_dist) > 0 && nn_sq_dist[0] <= inlier_th_sq) {
            ++inliers;
            sq_err_sum += nn_sq_dist[0];
        }
    }
    const double inlier_ratio = src_aligned->empty() ? 0.0 : static_cast<double>(inliers) / src_aligned->size();
    const double inlier_rmse = inliers > 0 ? std::sqrt(sq_err_sum / inliers) : 999.0;

    // Separate horizontal (corridor-slip guard) vs vertical (open-loop Z-drift) bounds in kf1's gravity-aligned frame
    Vec3d dt_1 = T12_final.translation() - T12_init.translation();
    const double d_xy = dt_1.head<2>().norm();
    const double d_z = std::abs(dt_1.z());
    SE3 T_delta = T12_init.inverse() * T12_final;
    const double d_rot_deg = T_delta.so3().log().norm() * 180.0 / M_PI;
    Vec3d z_before = T12_init.so3() * Vec3d::UnitZ();
    Vec3d z_after = T12_final.so3() * Vec3d::UnitZ();
    const double tilt_diff_deg = std::acos(std::clamp(z_before.dot(z_after), -1.0, 1.0)) * 180.0 / M_PI;

    const double max_shift_xy = std::clamp(0.05 * graph_arc + 1.5, 3.0, 14.0);
    const double max_tilt = std::clamp(0.010 * graph_arc + 2.5, 3.5, 12.0);
    const double max_rot = std::clamp(0.035 * graph_arc + 7.5, 10.0, 14.5);

    LOG(INFO) << "lc verify " << idx1 << "->" << idx2 << ": ndt=" << ndt_score_1m
              << ", inlier=" << inlier_ratio << ", rmse=" << inlier_rmse
              << ", d_xy=" << d_xy << "/" << max_shift_xy
              << ", d_z=" << d_z << "/" << max_shift_z
              << ", tilt=" << tilt_diff_deg << "/" << max_tilt
              << ", rot=" << d_rot_deg << "/" << max_rot
              << ", graph_arc=" << graph_arc;

    const bool large_jump = (d_xy > 11.0 || d_rot_deg > 10.0);
    const bool long_loop = (graph_arc > 200.0);
    if (inlier_ratio < 0.55 || inlier_rmse > 0.30 ||
        (long_loop && (ndt_score_1m < 0.80 || inlier_ratio < 0.60)) ||
        (large_jump && (inlier_ratio < 0.72 || inlier_rmse > 0.22)) ||
        d_xy > max_shift_xy || d_z > max_shift_z ||
        tilt_diff_deg > max_tilt || d_rot_deg > max_rot) {
        c.ndt_score_ = 0.0;
        return;
    }

    c.ndt_score_ = ndt_score_1m;
    c.Tij_ = T12_final;
}

void LoopClosing::AddKeyframeToGraph() {
    auto v = std::make_shared<miao::VertexSE3>();
    v->SetId(cur_kf_->GetID());
    v->SetEstimate(cur_kf_->GetOptPose());

    optimizer_->AddVertex(v);
    kf_vert_.emplace_back(v);

    // Anchor KF 0 with a strong unary SE3 prior to fix the 6-DoF global gauge without SetFixed
    if (cur_kf_->GetID() == 0) {
        auto anchor = std::make_shared<miao::EdgeSE3Prior>();
        anchor->SetVertex(0, v);
        anchor->SetMeasurement(cur_kf_->GetLIOPose());
        anchor->SetInformation(Mat6d::Identity() * 1e4);
        optimizer_->AddEdge(anchor);
    }

    if (cur_kf_->GetID() >= 1) {
        auto last_kf = all_keyframes_[cur_kf_->GetID() - 1];
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(last_kf->GetID()));
        e->SetVertex(1, v);

        SE3 motion = last_kf->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
        e->SetMeasurement(motion);
        e->SetInformation(info_motion_);
        optimizer_->AddEdge(e);
    }

    if (options_.with_height_) {
        auto e = std::make_shared<miao::EdgeHeightPrior>();
        e->SetVertex(0, v);
        e->SetMeasurement(0);
        e->SetInformation(Mat1d::Identity() * 1.0 / (options_.height_noise_ * options_.height_noise_));
        optimizer_->AddEdge(e);
    }
}

void LoopClosing::OptimizeGraph(bool force_optimize) {
    double max_new_init_disp = 0.0;
    std::vector<std::shared_ptr<miao::EdgeSE3>> new_loop_edges;
    for (auto& c : candidates_) {
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(c.idx1_));
        e->SetVertex(1, optimizer_->GetVertex(c.idx2_));
        e->SetMeasurement(c.Tij_);
        e->SetInformation(info_loops_);

        SE3 cur_T12 = all_keyframes_[c.idx1_]->GetOptPose().inverse() * cur_kf_->GetOptPose();
        double init_disp = (c.Tij_.inverse() * cur_T12).translation().norm();
        if (init_disp > max_new_init_disp) {
            max_new_init_disp = init_disp;
        }

        auto rk = std::make_shared<miao::RobustKernelCauchy>();
        rk->SetDelta(options_.rk_loop_th_);
        e->SetRobustKernel(rk);

        optimizer_->AddEdge(e);
        edge_loops_.emplace_back(e);
        new_loop_edges.emplace_back(e);
    }

    if (optimizer_->GetEdges().empty()) {
        return;
    }

    if (candidates_.empty() && !force_optimize) {
        if (!options_.optimize_on_every_keyframe_ || edge_loops_.empty()) {
            return;
        }
    }

    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);

    std::vector<SE3> before_solve;
    before_solve.reserve(kf_vert_.size());
    for (const auto& vertex : kf_vert_) before_solve.push_back(vertex->Estimate());

    // Graduated Non-Convexity (GNC) for medium/large open-loop closures (>0.5m drift):
    // relax the graph smoothly with a wider kernel first, then tighten to strict rk_loop_th_
    // before outlier rejection so true long-range closures converge instead of being crushed.
    if (!new_loop_edges.empty() && max_new_init_disp > 0.5) {
        const double inv_var = 1.0 / (options_.loop_trans_noise_ * options_.loop_trans_noise_);
        const double coarse_delta = std::max(options_.rk_loop_th_ * 4.0, 0.25 * max_new_init_disp * max_new_init_disp * inv_var);
        for (auto& e : new_loop_edges) {
            e->GetRobustKernel()->SetDelta(coarse_delta);
        }
        optimizer_->Optimize(40);
        for (auto& e : new_loop_edges) {
            e->GetRobustKernel()->SetDelta(options_.rk_loop_th_);
        }
        optimizer_->Optimize(40);
    } else {
        const int n_iters = candidates_.empty() ? 10 : 50;
        optimizer_->Optimize(n_iters);
    }

    int cnt_outliers = 0;
    bool rejected = false;
    bool accepted_new = false;
    for (auto& e : edge_loops_) {
        if (e->Level() != 0) {
            ++cnt_outliers;
            continue;
        }
        if (e->GetRobustKernel() == nullptr) {
            continue;
        }

        if (!std::isfinite(e->Chi2()) || e->Chi2() > e->GetRobustKernel()->Delta()) {
            LOG(WARNING) << "reject loop edge " << e->GetVertex(0)->GetId() << "->" << e->GetVertex(1)->GetId()
                         << " chi2=" << e->Chi2() << " > delta=" << e->GetRobustKernel()->Delta();
            e->SetLevel(1);
            rejected = true;
            cnt_outliers++;
        } else {
            e->SetRobustKernel(nullptr);
            accepted_new = true;
        }
    }

    if (rejected) {
        for (size_t i = 0; i < kf_vert_.size(); ++i) kf_vert_[i]->SetEstimate(before_solve[i]);
        optimizer_->InitializeOptimization();
        optimizer_->Optimize(30);
    } else if (accepted_new) {
        optimizer_->InitializeOptimization();
        optimizer_->Optimize(30);
    }

    for (const auto& e : edge_loops_) {
        if (e->Level() == 0 && e->GetVertex(1)->GetId() == static_cast<int>(cur_kf_->GetID())) {
            last_loop_kf_ = cur_kf_;
            break;
        }
    }

    if (options_.verbose_) {
        LOG(INFO) << "loop outliers: " << cnt_outliers << "/" << edge_loops_.size();
    }

    for (auto& vert : kf_vert_) {
        SE3 pose = vert->Estimate();
        all_keyframes_[vert->GetId()]->SetOptPose(pose);
    }

    if (loop_cb_) {
        loop_cb_();
    }

    LOG(INFO) << "optimize finished, loops: " << edge_loops_.size();
}

void LoopClosing::PoseOptimization() {
    AddKeyframeToGraph();
    OptimizeGraph(false);
}

}  // namespace lightning
