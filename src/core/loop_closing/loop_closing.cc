//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include "utils/cpu_affinity.h"
#include <Eigen/Eigenvalues>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <chrono>
#include <limits>
#include <queue>
#include <sstream>
#include <unordered_map>
#include <utility>
#ifdef __linux__
#include <sys/resource.h>
#endif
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

LoopClosing::~LoopClosing() {
    if (options_.online_mode_) {
        kf_thread_.Quit();
    }
}

void LoopClosing::Init(const std::string yaml_path) {
    /// setup miao
    miao::OptimizerConfig config(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                 miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    config.incremental_mode_ = true;
    config.parallel_ = false;
    optimizer_ = miao::SetupOptimizer<6, 3>(config);

    info_motion_.setIdentity();
    info_motion_(0, 0) = 1.0 / (options_.motion_trans_noise_ * options_.motion_trans_noise_);
    info_motion_(1, 1) = 1.0 / (options_.motion_trans_noise_ * options_.motion_trans_noise_);
    const double z_noise = 0.14;
    info_motion_(2, 2) = 1.0 / (z_noise * z_noise);
    info_motion_.block<3, 3>(3, 3) =
        Mat3d::Identity() * 1.0 / (options_.motion_rot_noise_ * options_.motion_rot_noise_);

    info_loops_.setIdentity();
    info_loops_.block<3, 3>(0, 0) = Mat3d::Identity() * 1.0 / (options_.loop_trans_noise_ * options_.loop_trans_noise_);
    info_loops_.block<3, 3>(3, 3) = Mat3d::Identity() * 1.0 / (options_.loop_rot_noise_ * options_.loop_rot_noise_);

    if (!yaml_path.empty()) {
        YAML_IO yaml(yaml_path);

        options_.loop_kf_gap_ = yaml.GetValue<int>("loop_closing", "loop_kf_gap");
        options_.loop_retry_kf_gap_ =
            YAML::LoadFile(yaml_path)["loop_closing"]["loop_retry_kf_gap"].as<int>(2);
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
    std::lock_guard<std::mutex> lock(graph_mtx_);
    if (!lc_priority_lowered_ && options_.online_mode_ && AvailableCpuCount() <= 1) {
#ifdef __linux__
        setpriority(PRIO_PROCESS, 0, 10);
#endif
        lc_priority_lowered_ = true;
    }
    if (kf == last_kf_) {
        return;
    }

    last_kf_ = cur_kf_;
    cur_kf_ = kf;
    all_keyframes_.emplace_back(kf);

    if (last_kf_) {
        const SE3 delta_lio = last_kf_->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
        cur_kf_->SetOptPose(last_kf_->GetOptPose() * delta_lio);
        const double step_d = delta_lio.translation().norm();
        odom_cum_arc_.push_back(odom_cum_arc_.back() + step_d);
    } else {
        cur_kf_->SetOptPose(cur_kf_->GetLIOPose());
        odom_cum_arc_.push_back(0.0);
    }

    // Defer expensive loop registration/optimization while sensor input queue is backed up
    const bool backpressured = (backpressure_cb_ && backpressure_cb_());
    if (backpressured) {
        candidates_.clear();
        PoseOptimization();
        return;
    }

    // 检测回环候选
    DetectLoopCandidates();

    if (options_.verbose_) {
        LOG(INFO) << "lc: get kf " << cur_kf_->GetID() << " candi: " << candidates_.size();
    }

    // 计算回环位姿
    ComputeLoopCandidates();

    // 位姿图优化
    PoseOptimization();
}

double LoopClosing::ComputeGraphArcDistance(int id1, int id2) const {
    const int n = static_cast<int>(odom_cum_arc_.size());
    if (id1 < 0 || id2 < 0 || id1 >= n || id2 >= n) {
        return 0.0;
    }
    if (id1 == id2) {
        return 0.0;
    }
    const double fallback = std::abs(odom_cum_arc_[id2] - odom_cum_arc_[id1]);
    if (edge_loops_.empty()) {
        return fallback;
    }

    std::vector<std::vector<std::pair<int, double>>> adj(n);
    for (int i = 0; i + 1 < n; ++i) {
        const double w = std::max(0.0, odom_cum_arc_[i + 1] - odom_cum_arc_[i]);
        adj[i].emplace_back(i + 1, w);
        adj[i + 1].emplace_back(i, w);
    }
    for (const auto& e : edge_loops_) {
        if (!e || e->Level() != 0) {
            continue;
        }
        const int u = e->GetVertex(0)->GetId();
        const int v = e->GetVertex(1)->GetId();
        if (u < 0 || v < 0 || u >= n || v >= n || u == v) {
            continue;
        }
        const double w = std::max(0.0, e->GetMeasurement().translation().norm());
        adj[u].emplace_back(v, w);
        adj[v].emplace_back(u, w);
    }

    const double kInf = std::numeric_limits<double>::infinity();
    std::vector<double> dist(n, kInf);
    using Node = std::pair<double, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
    dist[id1] = 0.0;
    pq.emplace(0.0, id1);
    while (!pq.empty()) {
        const auto [d, u] = pq.top();
        pq.pop();
        if (d > dist[u]) {
            continue;
        }
        if (u == id2) {
            return d;
        }
        for (const auto& [v, w] : adj[u]) {
            const double nd = d + w;
            if (nd < dist[v]) {
                dist[v] = nd;
                pq.emplace(nd, v);
            }
        }
    }
    return fallback;
}

void LoopClosing::DetectLoopCandidates() {
    candidates_.clear();

    if (last_loop_kf_ && (cur_kf_->GetID() - last_loop_kf_->GetID()) <= options_.loop_kf_gap_) {
        LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetID();
        return;
    }
    if (last_attempt_kf_ && cur_kf_->GetID() - last_attempt_kf_->GetID() < options_.loop_retry_kf_gap_) {
        return;
    }

    const int cur_id = static_cast<int>(cur_kf_->GetID());
    const double search_range = std::min(options_.max_range_, 35.0);
    std::vector<std::pair<double, Keyframe::Ptr>> near_kfs;

    for (const auto& kf : all_keyframes_) {
        const int kf_id = static_cast<int>(kf->GetID());
        if (cur_id - kf_id < options_.closest_id_th_) {
            break;
        }
        Vec3d dt = kf->GetOptPose().translation() - cur_kf_->GetOptPose().translation();
        double t2d = dt.head<2>().norm();  // x-y distance
        if (t2d <= search_range) {
            near_kfs.emplace_back(t2d, kf);
        }
    }

    std::sort(near_kfs.begin(), near_kfs.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });

    std::vector<int> selected_ids;
    std::vector<double> selected_zs;
    // Pick up to 2 candidates with Z-band diversity (keeps CPU load bounded on single-core)
    for (const auto& [dist, kf] : near_kfs) {
        const int kf_id = static_cast<int>(kf->GetID());
        bool too_close = false;
        for (int sid : selected_ids) {
            if (std::abs(kf_id - sid) <= options_.min_id_interval_) {
                too_close = true;
                break;
            }
        }
        if (too_close) {
            continue;
        }
        const double kz = kf->GetOptPose().translation().z();
        if (selected_ids.size() == 1 && near_kfs.size() > 2 && std::abs(kz - selected_zs[0]) < 1.0) {
            // Keep scanning first for a Z-diverse candidate; fallback added below if none
            continue;
        }

        LoopCandidate c(kf->GetID(), cur_kf_->GetID());
        c.Tij_ = kf->GetOptPose().inverse() * cur_kf_->GetOptPose();
        candidates_.emplace_back(c);
        selected_ids.emplace_back(kf_id);
        selected_zs.emplace_back(kz);
        if (selected_ids.size() >= 2) {
            break;
        }
    }
    if (selected_ids.size() < 2) {
        for (const auto& [dist, kf] : near_kfs) {
            const int kf_id = static_cast<int>(kf->GetID());
            bool dup = false;
            for (int sid : selected_ids) {
                if (std::abs(kf_id - sid) <= options_.min_id_interval_) {
                    dup = true;
                    break;
                }
            }
            if (dup) continue;
            LoopCandidate c(kf->GetID(), cur_kf_->GetID());
            c.Tij_ = kf->GetOptPose().inverse() * cur_kf_->GetOptPose();
            candidates_.emplace_back(c);
            selected_ids.emplace_back(kf_id);
            if (selected_ids.size() >= 2) break;
        }
    }

    if (!candidates_.empty()) {
        last_attempt_kf_ = cur_kf_;
    }

    if (options_.verbose_ && !candidates_.empty()) {
        LOG(INFO) << "lc candi: " << candidates_.size();
    }
}

void LoopClosing::ComputeLoopCandidates() {
    loop_cand_quality_.clear();
    if (candidates_.empty()) {
        return;
    }

    // 执行计算
    std::for_each(candidates_.begin(), candidates_.end(), [this](LoopCandidate& c) { ComputeForCandidate(c); });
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

void LoopClosing::ComputeForCandidate(lightning::LoopCandidate& c) {
    LOG(INFO) << "aligning " << c.idx1_ << " with " << c.idx2_;
    const int submap_idx_range = 9;
    auto kf1 = all_keyframes_.at(c.idx1_), kf2 = all_keyframes_.at(c.idx2_);

    // Build history submap in kf1's local frame using rigid LIOPose, shifting forward near KF 0
    // so return-to-origin closures retain full target submap coverage without pose-graph bending.
    const int max_hist_id = static_cast<int>(kf2->GetID()) - options_.closest_id_th_;
    auto build_hist_submap = [this, max_hist_id](int given_id) -> CloudPtr {
        CloudPtr submap(new PointCloudType);
        const SE3 Tw1_lio_inv = all_keyframes_.at(given_id)->GetLIOPose().inverse();
        int lo = given_id - submap_idx_range;
        int hi = given_id + submap_idx_range;
        if (lo < 0) {
            hi = std::min(max_hist_id, hi - lo);
            lo = 0;
        }
        if (hi > max_hist_id) {
            lo = std::max(0, lo - (hi - max_hist_id));
            hi = max_hist_id;
        }
        for (int id = lo; id <= hi; ++id) {
            if (id < 0 || id >= static_cast<int>(all_keyframes_.size())) {
                continue;
            }

            auto kf = all_keyframes_[id];
            CloudPtr cloud = kf->GetCloud();
            if (!cloud || cloud->empty()) {
                continue;
            }

            SE3 T1i = Tw1_lio_inv * kf->GetLIOPose();
            CloudPtr cloud_trans(new PointCloudType);
            pcl::transformPointCloud(*cloud, *cloud_trans, T1i.matrix());
            *submap += *cloud_trans;
        }
        return submap;
    };

    auto submap_kf1 = build_hist_submap(kf1->GetID());
    CloudPtr submap_kf2(new PointCloudType);
    {
        const SE3 Tw2_lio_inv = kf2->GetLIOPose().inverse();
        const int id2 = static_cast<int>(kf2->GetID());
        for (int id = std::max(0, id2 - 4); id <= id2; ++id) {
            auto kf = all_keyframes_[id];
            CloudPtr cloud = kf->GetCloud();
            if (!cloud || cloud->empty()) {
                continue;
            }
            SE3 T2i = Tw2_lio_inv * kf->GetLIOPose();
            CloudPtr cloud_trans(new PointCloudType);
            pcl::transformPointCloud(*cloud, *cloud_trans, T2i.matrix());
            *submap_kf2 += *cloud_trans;
        }
    }

    if (!submap_kf1 || submap_kf1->empty() || !submap_kf2 || submap_kf2->empty()) {
        c.ndt_score_ = 0;
        return;
    }

    const SE3 T12_init_se3 = kf1->GetOptPose().inverse() * kf2->GetOptPose();
    Mat4f T12 = T12_init_se3.matrix().cast<float>();

    /// Coarse-to-fine NDT in kf1 local frame with smart 10m fallback for large 3D offsets
    const double init_xy = T12_init_se3.translation().head<2>().norm();
    const double init_3d = T12_init_se3.translation().norm();
    CloudPtr output(new PointCloudType);
    auto run_ndt = [&](const std::vector<double>& scales, Mat4f init_T, double& out_score) -> std::pair<bool, Mat4f> {
        Mat4f cur_T = init_T;
        out_score = 0.0;
        for (double r : scales) {
            pcl::NormalDistributionsTransform<PointType, PointType> ndt;
            ndt.setTransformationEpsilon(0.05);
            ndt.setStepSize(0.8);
            ndt.setMaximumIterations(25);
            ndt.setResolution(r);

            const float voxel = std::min(static_cast<float>(r * 0.25), 0.8f);
            CloudPtr rough_map1 = VoxelGrid(submap_kf1, voxel);
            CloudPtr rough_map2 = VoxelGrid(submap_kf2, voxel);
            if (rough_map1->size() < 20 || rough_map2->size() < 20) {
                out_score = 0.0;
                return {false, cur_T};
            }
            ndt.setInputTarget(rough_map1);
            ndt.setInputSource(rough_map2);
            ndt.align(*output, cur_T);
            cur_T = ndt.getFinalTransformation();
            out_score = ndt.getTransformationProbability();
        }
        return {true, cur_T};
    };

    auto ndt_rot_deg = [&](const Mat4f& T_mat) -> double {
        Mat3d R_d = T_mat.block<3, 3>(0, 0).cast<double>();
        Eigen::JacobiSVD<Mat3d> svd(R_d, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Mat3d R_o = svd.matrixU() * svd.matrixV().transpose();
        if (R_o.determinant() < 0) R_o.col(2) *= -1.0;
        return (T12_init_se3.so3().inverse() * SO3(R_o)).log().norm() * 180.0 / M_PI;
    };
    const Mat4f T12_seed = T12;
    double primary_score = 0.0;
    auto [ok_p, T_p] = run_ndt(init_xy >= 3.5 ? std::vector<double>{10.0, 5.0, 2.0, 1.0}
                                              : std::vector<double>{5.0, 2.0, 1.0},
                               T12_seed, primary_score);
    T12 = T_p;
    c.ndt_score_ = ok_p ? primary_score : 0.0;
    const double primary_rot = ok_p ? ndt_rot_deg(T_p) : 180.0;
    if (init_xy < 3.5 && init_3d >= 2.5 && (c.ndt_score_ < 1.0 || primary_rot > 10.0)) {
        double fb_score = 0.0;
        auto [ok_fb, T_fb] = run_ndt({10.0, 5.0, 2.0, 1.0}, T12_seed, fb_score);
        if (ok_fb) {
            const double fb_rot = ndt_rot_deg(T_fb);
            if ((primary_rot > 10.0 && fb_rot < primary_rot && fb_score > options_.ndt_score_th_) ||
                (primary_rot <= 10.0 && fb_rot <= 10.0 && fb_score > c.ndt_score_)) {
                T12 = T_fb;
                c.ndt_score_ = fb_score;
            }
        }
    } else if (init_xy >= 3.5 && (c.ndt_score_ <= options_.ndt_score_th_ || primary_rot > 8.0)) {
        double fb_score = 0.0;
        auto [ok_fb, T_fb] = run_ndt({5.0, 2.0, 1.0}, T12_seed, fb_score);
        if (ok_fb && fb_score > options_.ndt_score_th_) {
            const double fb_rot = ndt_rot_deg(T_fb);
            if ((primary_rot > 8.0 && fb_rot < primary_rot) ||
                (c.ndt_score_ <= options_.ndt_score_th_ && fb_rot <= 10.0)) {
                T12 = T_fb;
                c.ndt_score_ = fb_score;
            }
        }
    }

    // Large-drift yaw-augmented NDT fallback
    if (c.ndt_score_ <= options_.ndt_score_th_ && init_3d >= 6.0) {
        for (double deg : {-20.0, -10.0, 10.0, 20.0}) {
            const Mat3d Rz = Eigen::AngleAxisd(deg * M_PI / 180.0, Vec3d::UnitZ()).toRotationMatrix();
            SE3 T_pert(SO3(T12_init_se3.so3().matrix() * Rz), T12_init_se3.translation());
            double yaw_score = 0.0;
            auto [ok_y, T_y] = run_ndt({10.0, 5.0, 2.0, 1.0}, T_pert.matrix().cast<float>(), yaw_score);
            if (ok_y && yaw_score > c.ndt_score_) {
                T12 = T_y;
                c.ndt_score_ = yaw_score;
            }
        }
    }

    if (c.ndt_score_ <= options_.ndt_score_th_) {
        return;
    }

    // Two-stage fine 6-DoF refinement with bounded GICP and monotonic acceptance
    CloudPtr fine_tgt = VoxelGrid(submap_kf1, 0.25f);
    CloudPtr fine_src = VoxelGrid(submap_kf2, 0.25f);
    auto eval_ov_rmse = [&](const Mat4f& T_mat) -> std::pair<double, double> {
        if (fine_tgt->size() < 30 || fine_src->size() < 30) return {0.0, 1e9};
        CloudPtr aligned_s(new PointCloudType);
        pcl::transformPointCloud(*fine_src, *aligned_s, T_mat);
        pcl::KdTreeFLANN<PointType> kdt;
        kdt.setInputCloud(fine_tgt);
        std::vector<int> ni(1);
        std::vector<float> nd(1);
        const double md2 = 0.45 * 0.45;
        int inl = 0;
        double sd2 = 0.0;
        for (const auto& pt : aligned_s->points) {
            if (kdt.nearestKSearch(pt, 1, ni, nd) > 0 && nd[0] <= md2) {
                inl++;
                sd2 += nd[0];
            }
        }
        const double ov = static_cast<double>(inl) / static_cast<double>(aligned_s->size());
        const double rm = inl > 0 ? std::sqrt(sd2 / inl) : 1e9;
        return {ov, rm};
    };

    CloudPtr gicp_tgt1 = VoxelGrid(submap_kf1, 0.35f);
    CloudPtr gicp_src1 = VoxelGrid(submap_kf2, 0.35f);
    if (gicp_tgt1->size() >= 30 && gicp_src1->size() >= 30) {
        pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
        gicp.setMaxCorrespondenceDistance(options_.gicp_max_corr_dist_);
        gicp.setMaximumIterations(25);
        gicp.setTransformationEpsilon(1e-4);
        gicp.setEuclideanFitnessEpsilon(1e-4);
        gicp.setInputTarget(gicp_tgt1);
        gicp.setInputSource(gicp_src1);

        CloudPtr gicp_out(new PointCloudType);
        gicp.align(*gicp_out, T12);
        if (gicp.hasConverged()) {
            T12 = gicp.getFinalTransformation();
        }
    }
    const auto [ov1, rmse1] = eval_ov_rmse(T12);
    {
        CloudPtr gicp_tgt2 = VoxelGrid(submap_kf1, 0.18f);
        CloudPtr gicp_src2 = VoxelGrid(submap_kf2, 0.18f);
        if (gicp_tgt2->size() >= 30 && gicp_src2->size() >= 30) {
            pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
            gicp.setMaxCorrespondenceDistance(0.40);
            gicp.setMaximumIterations(20);
            gicp.setTransformationEpsilon(1e-4);
            gicp.setEuclideanFitnessEpsilon(1e-4);
            gicp.setInputTarget(gicp_tgt2);
            gicp.setInputSource(gicp_src2);

            CloudPtr gicp_out(new PointCloudType);
            gicp.align(*gicp_out, T12);
            if (gicp.hasConverged()) {
                const Mat4f T_stage2 = gicp.getFinalTransformation();
                const auto [ov2, rmse2] = eval_ov_rmse(T_stage2);
                if (ov2 >= ov1 - 0.01 && rmse2 <= rmse1 + 0.005) {
                    T12 = T_stage2;
                }
            }
        }
    }

    Mat4d T = T12.cast<double>();
    Eigen::JacobiSVD<Mat3d> svd(T.block<3, 3>(0, 0), Eigen::ComputeFullU | Eigen::ComputeFullV);
    Mat3d R = svd.matrixU() * svd.matrixV().transpose();
    if (R.determinant() < 0) {
        R.col(2) *= -1.0;
    }
    Quatd q(R);
    q.normalize();
    Vec3d t = T.block<3, 1>(0, 3);
    if (!t.allFinite() || !std::isfinite(q.w()) || !std::isfinite(q.x()) || !std::isfinite(q.y()) ||
        !std::isfinite(q.z())) {
        c.ndt_score_ = 0;
        return;
    }

    SE3 T12_final(q, t);
    const double d_rel = T12_final.translation().norm();
    if (d_rel > options_.loop_max_rel_dist_) {
        LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_ << ") rel_dist=" << d_rel;
        c.ndt_score_ = 0;
        return;
    }

    // Arc-length-scaled sanity bounds reject false short-arc loops (e.g. 9m/8deg jump over 60m)
    const double arc_len = ComputeGraphArcDistance(c.idx1_, c.idx2_);
    const double arc_corr_t = (arc_len >= 75.0) ? std::max(8.0, 0.09 * arc_len) : std::max(3.0, 0.06 * arc_len);
    const double max_corr_t = std::min(options_.loop_max_corr_trans_, arc_corr_t);
    const double max_corr_r_base = std::min(options_.loop_max_corr_rot_deg_, std::max(4.5, 0.05 * arc_len));
    const double max_corr_r = (arc_len >= 250.0) ? std::max(max_corr_r_base, 11.0) : max_corr_r_base;
    const double prov_max_corr_r = max_corr_r;
    SE3 corr = T12_init_se3.inverse() * T12_final;
    const double corr_t = corr.translation().norm();
    const double corr_r = corr.so3().log().norm() * 180.0 / M_PI;
    if (corr_t > max_corr_t || corr_r > prov_max_corr_r) {
        LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_ << ") excessive correction arc=" << arc_len
                  << " d_rel=" << d_rel << " corr_t=" << corr_t << "/" << max_corr_t
                  << " corr_r=" << corr_r << "/" << max_corr_r;
        c.ndt_score_ = 0;
        return;
    }

    // Geometric support check: stricter overlap & RMSE for short arcs and long cross-street matches
    double req_overlap = (arc_len < 150.0) ? std::max(options_.loop_min_overlap_, 0.62) : options_.loop_min_overlap_;
    if (d_rel > 4.0) {
        req_overlap = std::max(req_overlap, 0.64);
    }
    if (d_rel > 5.5) {
        req_overlap = std::max(req_overlap, 0.66);
    }
    if (d_rel > 8.0) {
        req_overlap = std::max(req_overlap, 0.68);
    }
    double overlap = 0.0;
    double rmse = 0.0;
    if (fine_tgt->size() >= 30 && fine_src->size() >= 30) {
        CloudPtr aligned_src(new PointCloudType);
        pcl::transformPointCloud(*fine_src, *aligned_src, T12_final.matrix());
        pcl::KdTreeFLANN<PointType> kdtree;
        kdtree.setInputCloud(fine_tgt);

        std::vector<int> nn_idx(1);
        std::vector<float> nn_sq_dist(1);
        const double max_d2 = 0.45 * 0.45;
        int inliers = 0;
        double sum_d2 = 0.0;
        for (const auto& pt : aligned_src->points) {
            if (kdtree.nearestKSearch(pt, 1, nn_idx, nn_sq_dist) > 0 && nn_sq_dist[0] <= max_d2) {
                inliers++;
                sum_d2 += nn_sq_dist[0];
            }
        }
        overlap = static_cast<double>(inliers) / static_cast<double>(aligned_src->size());
        rmse = inliers > 0 ? std::sqrt(sum_d2 / inliers) : 1e9;
        if (overlap < req_overlap || rmse > options_.loop_max_rmse_) {
            LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_ << ") overlap=" << overlap << "/" << req_overlap
                      << " rmse=" << rmse;
            c.ndt_score_ = 0;
            return;
        }
        if (corr_r > 3.5 && !(overlap >= 0.62 && rmse <= 0.232)) {
            LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_ << ") mid-rot low-support corr_r=" << corr_r
                      << " ov=" << overlap << " rmse=" << rmse;
            c.ndt_score_ = 0;
            return;
        }
        if (corr_r > max_corr_r && !(overlap >= 0.70 && rmse <= 0.22)) {
            LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_ << ") high-rot low-support corr_r=" << corr_r
                      << "/" << max_corr_r << " ov=" << overlap << " rmse=" << rmse;
            c.ndt_score_ = 0;
            return;
        }
        if (corr_r > 6.0 && !(overlap >= 0.71 && rmse <= 0.215)) {
            LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_ << ") high-rot low-support corr_r=" << corr_r
                      << " ov=" << overlap << " rmse=" << rmse;
            c.ndt_score_ = 0;
            return;
        }
        if (d_rel > 6.5 && !(overlap >= 0.70 && rmse <= 0.225)) {
            LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_ << ") wide-offset low-support d_rel=" << d_rel
                      << " ov=" << overlap << " rmse=" << rmse;
            c.ndt_score_ = 0;
            return;
        }
        if (d_rel > 6.8 && corr_t > 3.5) {
            LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_
                      << ") wide-offset corridor-shift d_rel=" << d_rel << " corr_t=" << corr_t
                      << " ov=" << overlap << " rmse=" << rmse;
            c.ndt_score_ = 0;
            return;
        }
        if (d_rel > 7.2 && !(overlap >= 0.78 && rmse <= 0.19)) {
            LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_
                      << ") very-wide-offset low-support d_rel=" << d_rel << " ov=" << overlap << " rmse=" << rmse;
            c.ndt_score_ = 0;
            return;
        }
    }

    LOG(INFO) << "accept loop (" << c.idx1_ << "," << c.idx2_ << ") ndt=" << c.ndt_score_ << " d_rel=" << d_rel
              << " corr_t=" << corr_t << " corr_r=" << corr_r << " ov=" << overlap << " rmse=" << rmse;
    c.Tij_ = T12_final;
    const double q_ov = std::clamp((overlap - 0.55) / 0.35, 0.25, 1.0);
    const double q_rm = std::clamp(0.16 / std::max(rmse, 0.16), 0.45, 1.0);
    const double q_loop = q_ov * q_rm;
    loop_cand_quality_[(static_cast<uint64_t>(c.idx1_) << 32) | static_cast<uint32_t>(c.idx2_)] = q_loop;
}

void LoopClosing::PoseOptimization() {
    auto v = std::make_shared<miao::VertexSE3>();
    v->SetId(cur_kf_->GetID());
    v->SetEstimate(cur_kf_->GetOptPose());

    optimizer_->AddVertex(v);
    kf_vert_.emplace_back(v);

    // Anchor vertex 0 gauge in incremental mode (SetFixed is unsupported in incremental mode)
    if (cur_kf_->GetID() == 0) {
        auto prior = std::make_shared<miao::EdgeSE3Prior>();
        prior->SetVertex(0, v);
        prior->SetMeasurement(cur_kf_->GetLIOPose());
        prior->SetInformation(Mat6d::Identity() * 1e6);
        optimizer_->AddEdge(prior);
    }

    /// 相邻关键帧运动约束 (单链 id-1 -> id): 物理运动噪声模型 (转角/坡度冲击/断流跨步自适应协方差)
    if (cur_kf_->GetID() > 0) {
        int id = cur_kf_->GetID() - 1;
        auto last_kf = all_keyframes_[id];
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(last_kf->GetID()));
        e->SetVertex(1, v);

        const SE3 motion = last_kf->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
        e->SetMeasurement(motion);

        const double d_trans = motion.translation().norm();
        const double gap_excess = std::max(0.0, d_trans - 2.45);
        const double gap_dt = std::max(0.0, cur_kf_->GetState().confidence_);
        const double d_rot_deg = motion.so3().log().norm() * 180.0 / M_PI;
        const double gap_scale = std::min(3.0, gap_excess + 0.65 * gap_dt * (1.0 + 0.08 * d_rot_deg));

        const double xy_sigma = options_.motion_trans_noise_ * (1.0 + 10.0 * gap_scale);
        const double z_sigma = 0.14 * (1.0 + 3.5 * gap_scale);
        const double rot_sigma_rad = options_.motion_rot_noise_ * (1.0 + 4.0 * gap_scale);

        Mat6d info = Mat6d::Zero();
        info(0, 0) = 1.0 / (xy_sigma * xy_sigma);
        info(1, 1) = 1.0 / (xy_sigma * xy_sigma);
        info(2, 2) = 1.0 / (z_sigma * z_sigma);
        info.block<3, 3>(3, 3) = Mat3d::Identity() * (1.0 / (rot_sigma_rad * rot_sigma_rad));
        e->SetInformation(info);
        optimizer_->AddEdge(e);
        edge_odom_.emplace_back(e);
    }

    if (options_.with_height_) {
        /// 高度约束
        auto e = std::make_shared<miao::EdgeHeightPrior>();
        e->SetVertex(0, v);
        e->SetMeasurement(0);
        e->SetInformation(Mat1d::Identity() * 1.0 / (options_.height_noise_ * options_.height_noise_));
        optimizer_->AddEdge(e);
    }

    /// 回环的约束
    for (auto& c : candidates_) {
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(c.idx1_));
        e->SetVertex(1, optimizer_->GetVertex(c.idx2_));
        e->SetMeasurement(c.Tij_);
        double q_loop = 1.0;
        auto qit = loop_cand_quality_.find((static_cast<uint64_t>(c.idx1_) << 32) | static_cast<uint32_t>(c.idx2_));
        if (qit != loop_cand_quality_.end()) {
            q_loop = qit->second;
        }
        e->SetInformation(info_loops_ * (q_loop * q_loop));

        auto rk = std::make_shared<miao::RobustKernelCauchy>();
        rk->SetDelta(options_.rk_loop_th_);
        e->SetRobustKernel(rk);

        optimizer_->AddEdge(e);
        edge_loops_.emplace_back(e);
    }

    if (optimizer_->GetEdges().empty()) {
        return;
    }

    // Only run full pose-graph solve when new loop candidates arrived (avoids redundant per-KF CPU spikes).
    if (candidates_.empty()) {
        all_keyframes_[v->GetId()]->SetOptPose(v->Estimate());
        return;
    }

    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);

    std::vector<SE3> before_solve;
    before_solve.reserve(kf_vert_.size());
    for (const auto& vertex : kf_vert_) before_solve.push_back(vertex->Estimate());
    const int opt_iters = !candidates_.empty() ? 40 : 5;
    optimizer_->Optimize(opt_iters);
    /// remove outliers
    int cnt_outliers = 0;
    bool rejected = false;
    for (auto& e : edge_loops_) {
        if (e->Level() != 0) {
            ++cnt_outliers;
            continue;
        }
        if (e->GetRobustKernel() == nullptr) {
            continue;
        }

        if (!std::isfinite(e->Chi2()) || e->Chi2() > e->GetRobustKernel()->Delta()) {
            LOG(INFO) << "reject outlier loop (" << e->GetVertex(0)->GetId() << "," << e->GetVertex(1)->GetId()
                      << ") chi2=" << e->Chi2();
            e->SetLevel(1);
            rejected = true;
            cnt_outliers++;
        } else {
            e->SetRobustKernel(nullptr);
        }
    }

    // Publish/export a solution that no longer contains the rejected constraints.
    if (rejected) {
        // Avoid retaining the free graph's gauge shift from a rejected solve.
        for (size_t i = 0; i < kf_vert_.size(); ++i) kf_vert_[i]->SetEstimate(before_solve[i]);
        optimizer_->InitializeOptimization();
        optimizer_->Optimize(40);
    }
    for (const auto& e : edge_loops_) {
        if (e->Level() == 0 && e->GetVertex(1)->GetId() == cur_kf_->GetID()) {
            last_loop_kf_ = cur_kf_;
            break;
        }
    }

    if (options_.verbose_) {
        LOG(INFO) << "loop outliers: " << cnt_outliers << "/" << edge_loops_.size();
    }

    /// get results
    for (auto& vert : kf_vert_) {
        SE3 pose = vert->Estimate();
        all_keyframes_[vert->GetId()]->SetOptPose(pose);
    }

    if (loop_cb_) {
        loop_cb_();
    }

    LOG(INFO) << "optimize finished, loops: " << edge_loops_.size();

    // LOG(INFO) << "lc: cur kf " << cur_kf_->GetID() << ", opt: " << cur_kf_->GetOptPose().translation().transpose()
    //           << ", lio: " << cur_kf_->GetLIOPose().translation().transpose();
}

void LoopClosing::AddSkipOdometryGICP() {
    const int n = static_cast<int>(all_keyframes_.size());
    if (n < 25) {
        return;
    }
    int gap_odom_cnt = 0;
    for (const auto& e : edge_odom_) {
        if (e && e->Level() == 0 && e->Information()(3, 3) < 0.5 * info_motion_(3, 3)) {
            gap_odom_cnt++;
        }
    }
    if (gap_odom_cnt >= 10) {
        LOG(INFO) << "AddSkipOdometryGICP: skipped (gap_odom_cnt=" << gap_odom_cnt << ")";
        return;
    }

    const auto t_start = std::chrono::steady_clock::now();
    std::vector<CloudPtr> kf_ds(n);
    for (int k = 0; k < n; ++k) {
        CloudPtr cloud = all_keyframes_[k]->GetCloud();
        if (!cloud || cloud->empty()) {
            continue;
        }
        CloudPtr ds = VoxelGrid(cloud, 0.15f);
        if (ds && ds->size() >= 60) {
            kf_ds[k] = ds;
        }
    }

    auto build_local_submap = [&](int center, int half_win, float leaf) -> CloudPtr {
        if (center < 0 || center >= n || !kf_ds[center]) {
            return nullptr;
        }
        CloudPtr raw(new PointCloudType());
        const SE3 T_center = all_keyframes_[center]->GetLIOPose();
        const SE3 T_center_inv = T_center.inverse();
        const int lo = std::max(0, center - half_win);
        const int hi = std::min(n - 1, center + half_win);
        for (int id = lo; id <= hi; ++id) {
            if (!kf_ds[id]) {
                continue;
            }
            const SE3 T_rel = T_center_inv * all_keyframes_[id]->GetLIOPose();
            if (id != center) {
                if (T_rel.translation().norm() > 14.0 ||
                    T_rel.so3().log().norm() * 180.0 / M_PI > 110.0) {
                    continue;
                }
            }
            CloudPtr tmp(new PointCloudType());
            pcl::transformPointCloud(*kf_ds[id], *tmp, T_rel.matrix().cast<float>());
            *raw += *tmp;
        }
        if (raw->empty()) {
            return nullptr;
        }
        CloudPtr ds = VoxelGrid(raw, leaf);
        return (ds && ds->size() >= 80) ? ds : nullptr;
    };

    Mat6d info_skip = Mat6d::Zero();
    const double xy_sigma = 0.08;
    const double z_sigma = 0.06;
    const double rot_sigma = 0.15 * M_PI / 180.0;
    info_skip(0, 0) = 1.0 / (xy_sigma * xy_sigma);
    info_skip(1, 1) = 1.0 / (xy_sigma * xy_sigma);
    info_skip(2, 2) = 1.0 / (z_sigma * z_sigma);
    info_skip.block<3, 3>(3, 3) = Mat3d::Identity() * (1.0 / (rot_sigma * rot_sigma));

    struct SkipDiag {
        int i = 0;
        int j = 0;
        double corr_t = 0.0;
        double corr_r = 0.0;
        double ov = 0.0;
        double rmse = 0.0;
    };
    struct SkipCand {
        int i = 0;
        int j = 0;
        bool is_bridge = false;
    };
    std::vector<SkipCand> cands;
    const std::pair<int, int> configs[] = {{6, 3}, {11, 4}};
    for (const auto& [stride, step] : configs) {
        for (int i = 0; i + stride < n; i += step) {
            cands.push_back({i, i + stride, false});
        }
    }
    for (int j = 18; j < n; j += 3) {
        const Vec3d pj = all_keyframes_[j]->GetOptPose().translation();
        int best_i = -1;
        double best_dxy = 32.0;
        const int i_lo = std::max(0, j - 55);
        const int i_hi = j - 16;
        for (int i = i_lo; i <= i_hi; ++i) {
            const Vec3d pi = all_keyframes_[i]->GetOptPose().translation();
            const double dxy = (pi.head<2>() - pj.head<2>()).norm();
            const double dz = std::abs(pi.z() - pj.z());
            if (dxy >= 3.0 && dxy <= best_dxy && dz <= 3.5) {
                best_dxy = dxy;
                best_i = i;
            }
        }
        if (best_i >= 0) {
            cands.push_back({best_i, j, true});
        }
    }

    std::vector<SkipDiag> diags;
    std::vector<CloudPtr> tgt_sub(n);
    std::vector<bool> tgt_built(n, false);
    std::vector<CloudPtr> tgt_sub2(n);
    std::vector<bool> tgt_built2(n, false);
    std::vector<CloudPtr> src_sub(n);
    std::vector<bool> src_built(n, false);
    std::vector<CloudPtr> tgt_fine(n);
    std::vector<bool> tgt_fine_built(n, false);
    std::vector<CloudPtr> tgt_fine2(n);
    std::vector<bool> tgt_fine_built2(n, false);
    std::vector<CloudPtr> src_fine(n);
    std::vector<bool> src_fine_built(n, false);
    std::vector<pcl::KdTreeFLANN<PointType>> kdtree_cache(n);
    std::vector<bool> kdtree_ready(n, false);
    std::vector<pcl::KdTreeFLANN<PointType>> kdtree_cache2(n);
    std::vector<bool> kdtree_ready2(n, false);
    const float max_d2 = 0.40f * 0.40f;
    int n_pairs = 0, rej_dist = 0, rej_conv = 0, rej_corr = 0, rej_ov = 0, rej_rmse = 0;
    int added = 0;
    double sum_dt2 = 0.0;
    double sum_dr2 = 0.0;
    double max_dr = 0.0;

    for (const auto& cand : cands) {
        const int i = cand.i;
        const int j = cand.j;
        const bool is_bridge = cand.is_bridge;
        const bool use_win2 = (!is_bridge && (j - i) < 9);
        n_pairs++;
        CloudPtr& cur_tgt_sub = use_win2 ? tgt_sub2[i] : tgt_sub[i];
        bool cur_tgt_built = use_win2 ? tgt_built2[i] : tgt_built[i];
        if (!cur_tgt_built) {
            cur_tgt_sub = build_local_submap(i, use_win2 ? 2 : 3, 0.25f);
            if (use_win2) {
                tgt_built2[i] = true;
            } else {
                tgt_built[i] = true;
            }
        }
        if (!src_built[j]) {
            src_sub[j] = build_local_submap(j, 2, 0.25f);
            src_built[j] = true;
        }
        if (!cur_tgt_sub || !src_sub[j]) {
            rej_dist++;
            continue;
        }
        const SE3 T_init = is_bridge
                               ? (all_keyframes_[i]->GetOptPose().inverse() * all_keyframes_[j]->GetOptPose())
                               : (all_keyframes_[i]->GetLIOPose().inverse() * all_keyframes_[j]->GetLIOPose());
        const double d_init = T_init.translation().norm();
        if (d_init < 2.5 || d_init > 34.0) {
            rej_dist++;
            continue;
        }

        pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
        gicp.setMaxCorrespondenceDistance(is_bridge ? 1.10 : 0.90);
        gicp.setMaximumIterations(20);
        gicp.setTransformationEpsilon(1e-4);
        gicp.setEuclideanFitnessEpsilon(1e-4);
        gicp.setInputTarget(cur_tgt_sub);
        gicp.setInputSource(src_sub[j]);
        CloudPtr aligned(new PointCloudType());
        gicp.align(*aligned, T_init.matrix().cast<float>());
        if (!gicp.hasConverged()) {
            rej_conv++;
            continue;
        }
        Mat4f T_est = gicp.getFinalTransformation();
        const double coarse_dt = (T_init.translation() - T_est.block<3, 1>(0, 3).cast<double>()).norm();
        if (coarse_dt > (is_bridge ? 3.0 : 1.5)) {
            rej_corr++;
            continue;
        }

        CloudPtr& cur_tgt_fine = use_win2 ? tgt_fine2[i] : tgt_fine[i];
        bool cur_tgt_fine_built = use_win2 ? tgt_fine_built2[i] : tgt_fine_built[i];
        if (!cur_tgt_fine_built) {
            cur_tgt_fine = build_local_submap(i, use_win2 ? 2 : 3, 0.18f);
            if (use_win2) {
                tgt_fine_built2[i] = true;
            } else {
                tgt_fine_built[i] = true;
            }
        }
        if (!src_fine_built[j]) {
            src_fine[j] = build_local_submap(j, 2, 0.18f);
            src_fine_built[j] = true;
        }
        if (cur_tgt_fine && src_fine[j]) {
            pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp2;
            gicp2.setMaxCorrespondenceDistance(0.40);
            gicp2.setMaximumIterations(12);
            gicp2.setTransformationEpsilon(1e-4);
            gicp2.setEuclideanFitnessEpsilon(1e-4);
            gicp2.setInputTarget(cur_tgt_fine);
            gicp2.setInputSource(src_fine[j]);
            CloudPtr aligned2(new PointCloudType());
            gicp2.align(*aligned2, T_est);
            if (gicp2.hasConverged()) {
                T_est = gicp2.getFinalTransformation();
            }
        }

        Mat4d T = T_est.cast<double>();
        Eigen::JacobiSVD<Mat3d> svd(T.block<3, 3>(0, 0), Eigen::ComputeFullU | Eigen::ComputeFullV);
        Mat3d R = svd.matrixU() * svd.matrixV().transpose();
        if (R.determinant() < 0) R.col(2) *= -1.0;
        Quatd q(R);
        q.normalize();
        const Vec3d t = T.block<3, 1>(0, 3);
        if (!t.allFinite() || !std::isfinite(q.w()) || !std::isfinite(q.x()) || !std::isfinite(q.y()) ||
            !std::isfinite(q.z())) {
            rej_conv++;
            continue;
        }

        const SE3 T_final(q, t);
        const SE3 corr = T_init.inverse() * T_final;
        const double corr_t = corr.translation().norm();
        const double corr_r = corr.so3().log().norm() * 180.0 / M_PI;
        if (!is_bridge) {
            if (corr_t > 0.90 || corr_r > 0.90) {
                rej_corr++;
                continue;
            }
        } else {
            if (corr_t > 1.20 || corr_r > 1.20) {
                rej_corr++;
                continue;
            }
        }

        CloudPtr eval_tgt = cur_tgt_fine ? cur_tgt_fine : cur_tgt_sub;
        CloudPtr eval_src = src_fine[j] ? src_fine[j] : src_sub[j];
        auto& cur_kdtree = use_win2 ? kdtree_cache2[i] : kdtree_cache[i];
        bool cur_kd_ready = use_win2 ? kdtree_ready2[i] : kdtree_ready[i];
        if (!cur_kd_ready) {
            cur_kdtree.setInputCloud(eval_tgt);
            if (use_win2) {
                kdtree_ready2[i] = true;
            } else {
                kdtree_ready[i] = true;
            }
        }
        CloudPtr aligned_src(new PointCloudType());
        pcl::transformPointCloud(*eval_src, *aligned_src, T_final.matrix().cast<float>());
        std::vector<int> nn_idx(1);
        std::vector<float> nn_sq_dist(1);
        int inliers = 0;
        double sum_d2 = 0.0;
        for (const auto& pt : aligned_src->points) {
            if (cur_kdtree.nearestKSearch(pt, 1, nn_idx, nn_sq_dist) > 0 && nn_sq_dist[0] <= max_d2) {
                inliers++;
                sum_d2 += nn_sq_dist[0];
            }
        }
        const double overlap = static_cast<double>(inliers) / static_cast<double>(aligned_src->size());
        const double rmse = inliers > 0 ? std::sqrt(sum_d2 / inliers) : 1e9;
        if (!is_bridge) {
            if (inliers < 120 || overlap < 0.32) {
                rej_ov++;
                continue;
            }
            if (rmse > 0.20) {
                rej_rmse++;
                continue;
            }
            if (corr_r > 0.50 && (overlap < 0.45 || rmse > 0.185)) {
                rej_corr++;
                continue;
            }
        } else {
            if (inliers < 120 || overlap < 0.32) {
                rej_ov++;
                continue;
            }
            if (rmse > 0.20) {
                rej_rmse++;
                continue;
            }
            if (corr_r > 0.60 && (overlap < 0.50 || rmse > 0.180)) {
                rej_corr++;
                continue;
            }
        }

        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(i));
        e->SetVertex(1, optimizer_->GetVertex(j));
        e->SetMeasurement(T_final);
        e->SetInformation(info_skip);
        auto rk = std::make_shared<miao::RobustKernelCauchy>();
        rk->SetDelta(15.0);
        e->SetRobustKernel(rk);
        optimizer_->AddEdge(e);
        edge_skip_.emplace_back(e);
        added++;
        sum_dt2 += corr_t * corr_t;
        sum_dr2 += corr_r * corr_r;
        max_dr = std::max(max_dr, corr_r);
        diags.push_back({i, j, corr_t, corr_r, overlap, rmse});
    }

    int rej_cnt = 0;
    if (!edge_skip_.empty()) {
        std::vector<SE3> before_solve;
        before_solve.reserve(kf_vert_.size());
        for (const auto& vertex : kf_vert_) before_solve.push_back(vertex->Estimate());

        optimizer_->InitializeOptimization();
        optimizer_->SetVerbose(false);
        optimizer_->Optimize(50);

        for (auto& e : edge_skip_) {
            if (!e || e->Level() != 0) continue;
            if (!std::isfinite(e->Chi2()) || e->Chi2() > 15.0) {
                e->SetLevel(1);
                rej_cnt++;
            } else {
                e->SetRobustKernel(nullptr);
            }
        }
        if (rej_cnt > 0) {
            for (size_t i = 0; i < kf_vert_.size(); ++i) kf_vert_[i]->SetEstimate(before_solve[i]);
        }
        optimizer_->InitializeOptimization();
        optimizer_->SetVerbose(false);
        optimizer_->Optimize(50);
        for (auto& vert : kf_vert_) {
            const int id = vert->GetId();
            if (id >= 0 && id < n) {
                all_keyframes_[id]->SetOptPose(vert->Estimate());
            }
        }
    }

    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    const double rms_dt_cm = added > 0 ? 100.0 * std::sqrt(sum_dt2 / added) : 0.0;
    const double rms_dr_deg = added > 0 ? std::sqrt(sum_dr2 / added) : 0.0;
    LOG(INFO) << "AddSkipOdometryGICP: pairs=" << n_pairs << " rej(dist=" << rej_dist << " conv=" << rej_conv
              << " corr=" << rej_corr << " ov=" << rej_ov << " rmse=" << rej_rmse << " chi2=" << rej_cnt
              << ") added=" << added << " rms_dt=" << rms_dt_cm << "cm rms_dr=" << rms_dr_deg
              << "deg max_dr=" << max_dr << "deg elapsed=" << elapsed << "s";
    if (!diags.empty()) {
        std::sort(diags.begin(), diags.end(),
                  [](const SkipDiag& a, const SkipDiag& b) { return a.corr_r > b.corr_r; });
        std::ostringstream oss;
        oss << "AddSkipOdometryGICP top15:";
        const size_t lim = std::min<size_t>(15, diags.size());
        for (size_t k = 0; k < lim; ++k) {
            const auto& d = diags[k];
            oss << " (" << d.i << "," << d.j << " dt=" << d.corr_t << "m dr=" << d.corr_r
                << "deg ov=" << d.ov << " rmse=" << d.rmse << ")";
        }
        LOG(INFO) << oss.str();
    }
}

void LoopClosing::DensifyRevisitConstraints(bool fine_polish_only) {
    const int n = static_cast<int>(all_keyframes_.size());
    if (n < options_.closest_id_th_ + 10) {
        return;
    }
    int active_loops = 0;
    std::vector<int> existing_v;
    for (const auto& e : edge_loops_) {
        if (e && e->Level() == 0) {
            active_loops++;
            existing_v.push_back(e->GetVertex(1)->GetId());
        }
    }
    if (active_loops == 0) {
        return;
    }

    // Settle pose graph before searching dense revisit correspondences
    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);
    optimizer_->Optimize(40);
    for (auto& vert : kf_vert_) {
        const int id = vert->GetId();
        if (id >= 0 && id < n) {
            all_keyframes_[id]->SetOptPose(vert->Estimate());
        }
    }

    // Pass 0 bridges wider corridor gaps; Pass 1 tightly snaps revisits; Pass 2 polishes every revisited KF.
    struct DensifyPass {
        int step;
        double max_xy;
        double max_dz;
        double corr_t_lim;
        double corr_r_lim;
        double ov_radius;
        double min_ov;
        double max_rmse;
        double gicp_max_corr;
        double trans_noise;
        double rot_noise_deg;
        double delta;
    };
    const std::vector<DensifyPass> passes = {
        {4, 13.0, 4.0, 6.0, 6.0, 0.45, 0.52, 0.24, 1.20, 0.035, 0.20, 20.0},
        {2,  9.0, 1.8, 1.8, 2.5, 0.40, 0.58, 0.22, 0.80, 0.025, 0.15, 15.0},
        {1,  9.0, 1.2, 1.2, 2.0, 0.35, 0.48, 0.22, 0.45, 0.025, 0.08, 15.0},
    };

    const size_t start_p = fine_polish_only ? 2 : 0;
    const size_t end_p = fine_polish_only ? 3 : 2;
    int total_added = 0;
    int total_rejected = 0;
    for (size_t p_idx = start_p; p_idx < end_p; ++p_idx) {
        const auto& cfg = passes[p_idx];
        Mat6d info_local = Mat6d::Identity();
        const double xy_noise = (p_idx == 2) ? 0.025 : cfg.trans_noise;
        const double z_noise = (p_idx == 2) ? 0.005 : cfg.trans_noise;
        info_local(0, 0) = 1.0 / (xy_noise * xy_noise);
        info_local(1, 1) = 1.0 / (xy_noise * xy_noise);
        info_local(2, 2) = 1.0 / (z_noise * z_noise);
        const double local_rot_rad = cfg.rot_noise_deg * M_PI / 180.0;
        info_local.block<3, 3>(3, 3) = Mat3d::Identity() * 1.0 / (local_rot_rad * local_rot_rad);

        const size_t start_edge_idx = edge_loops_.size();
        const int dup_gap = (p_idx == 0) ? 3 : ((p_idx == 1) ? 1 : 0);
        int added = 0;
        const float max_d2 = static_cast<float>(cfg.ov_radius * cfg.ov_radius);

        for (int j = options_.closest_id_th_; j < n; j += cfg.step) {
            const bool force_terminal = (p_idx == 2 && j >= n - 3);
            if (!fine_polish_only && !force_terminal) {
                bool near_existing = false;
                for (int ev : existing_v) {
                    if (std::abs(ev - j) <= dup_gap) {
                        near_existing = true;
                        break;
                    }
                }
                if (near_existing) {
                    continue;
                }
            }

            const Vec3d pj = all_keyframes_[j]->GetOptPose().translation();
            int best_i = -1;
            double best_xy = cfg.max_xy;
            const int max_i = j - options_.closest_id_th_;
            for (int i = 0; i <= max_i; ++i) {
                const Vec3d pi = all_keyframes_[i]->GetOptPose().translation();
                const double dxy = (pi.head<2>() - pj.head<2>()).norm();
                const double dz = std::abs(pi.z() - pj.z());
                if (dxy < best_xy && dz <= cfg.max_dz) {
                    best_xy = dxy;
                    best_i = i;
                }
            }
            if (best_i < 0) {
                continue;
            }

            auto kf_i = all_keyframes_[best_i];
            auto kf_j = all_keyframes_[j];

            CloudPtr raw_i(new PointCloudType());
            const SE3 Ti_opt_inv = kf_i->GetOptPose().inverse();
            const int i_lo = std::max(0, best_i - 4);
            const int i_hi = std::min(max_i, best_i + 4);
            for (int id = i_lo; id <= i_hi; ++id) {
                auto cloud = all_keyframes_[id]->GetCloud();
                if (!cloud || cloud->empty()) continue;
                CloudPtr tmp(new PointCloudType());
                pcl::transformPointCloud(*cloud, *tmp, (Ti_opt_inv * all_keyframes_[id]->GetOptPose()).matrix());
                *raw_i += *tmp;
            }

            CloudPtr raw_j(new PointCloudType());
            const SE3 Tj_opt_inv = kf_j->GetOptPose().inverse();
            const int j_lo = std::max(0, j - 2);
            const int j_hi = std::min(n - 1, j + 2);
            for (int id = j_lo; id <= j_hi; ++id) {
                auto cloud = all_keyframes_[id]->GetCloud();
                if (!cloud || cloud->empty()) continue;
                CloudPtr tmp(new PointCloudType());
                pcl::transformPointCloud(*cloud, *tmp, (Tj_opt_inv * all_keyframes_[id]->GetOptPose()).matrix());
                *raw_j += *tmp;
            }

            const float base_voxel = (p_idx == 2) ? 0.15f : ((p_idx == 1) ? 0.25f : 0.20f);
            CloudPtr sub_i = VoxelGrid(raw_i, base_voxel);
            CloudPtr sub_j = VoxelGrid(raw_j, base_voxel);
            if (sub_i->size() < 40 || sub_j->size() < 40) {
                continue;
            }

            const SE3 T_init = kf_i->GetOptPose().inverse() * kf_j->GetOptPose();
            Mat4f T_seed = T_init.matrix().cast<float>();
            CloudPtr aligned(new PointCloudType());

            // Bridge 1-4 m corridor offsets (e.g. east_bend Z gap) with coarse-to-fine NDT before GICP
            if (p_idx == 0 && (std::abs(T_init.translation().z()) > 0.7 || T_init.translation().norm() > 2.0)) {
                for (double res : {3.0, 1.5}) {
                    const float vx = (res > 2.0) ? 0.40f : 0.25f;
                    CloudPtr ntgt = VoxelGrid(raw_i, vx);
                    CloudPtr nsrc = VoxelGrid(raw_j, vx);
                    if (ntgt->size() < 30 || nsrc->size() < 30) break;
                    pcl::NormalDistributionsTransform<PointType, PointType> ndt;
                    ndt.setResolution(res);
                    ndt.setStepSize(0.8);
                    ndt.setTransformationEpsilon(0.03);
                    ndt.setMaximumIterations(20);
                    ndt.setInputTarget(ntgt);
                    ndt.setInputSource(nsrc);
                    ndt.align(*aligned, T_seed);
                    T_seed = ndt.getFinalTransformation();
                }
            }

            Mat4f T_est = T_seed;
            bool converged = false;
            {
                pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
                gicp.setMaxCorrespondenceDistance(cfg.gicp_max_corr);
                gicp.setMaximumIterations(p_idx == 1 ? 20 : 25);
                gicp.setTransformationEpsilon(1e-4);
                gicp.setEuclideanFitnessEpsilon(1e-4);
                gicp.setInputTarget(sub_i);
                gicp.setInputSource(sub_j);
                gicp.align(*aligned, T_seed);
                if (gicp.hasConverged()) {
                    T_est = gicp.getFinalTransformation();
                    converged = true;
                }
            }
            if (!converged) {
                continue;
            }
            if (p_idx == 1) {
                CloudPtr fine_i = VoxelGrid(raw_i, 0.15f);
                CloudPtr fine_j = VoxelGrid(raw_j, 0.15f);
                if (fine_i->size() >= 40 && fine_j->size() >= 40) {
                    pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp2;
                    gicp2.setMaxCorrespondenceDistance(0.35);
                    gicp2.setMaximumIterations(20);
                    gicp2.setTransformationEpsilon(1e-4);
                    gicp2.setEuclideanFitnessEpsilon(1e-4);
                    gicp2.setInputTarget(fine_i);
                    gicp2.setInputSource(fine_j);
                    gicp2.align(*aligned, T_est);
                    if (gicp2.hasConverged()) {
                        T_est = gicp2.getFinalTransformation();
                    }
                    sub_i = fine_i;
                    sub_j = fine_j;
                }
            }

            Mat4d T = T_est.cast<double>();
            Eigen::JacobiSVD<Mat3d> svd(T.block<3, 3>(0, 0), Eigen::ComputeFullU | Eigen::ComputeFullV);
            Mat3d R = svd.matrixU() * svd.matrixV().transpose();
            if (R.determinant() < 0) R.col(2) *= -1.0;
            Quatd q(R);
            q.normalize();
            const Vec3d t = T.block<3, 1>(0, 3);
            if (!t.allFinite() || !std::isfinite(q.w()) || !std::isfinite(q.x()) || !std::isfinite(q.y()) ||
                !std::isfinite(q.z())) {
                continue;
            }

            const SE3 T_final(q, t);
            const SE3 corr = T_init.inverse() * T_final;
            const double corr_t = corr.translation().norm();
            const double corr_r = corr.so3().log().norm() * 180.0 / M_PI;
            const double max_r_hard = (p_idx == 0) ? 12.0 : cfg.corr_r_lim;
            if (corr_t > cfg.corr_t_lim || corr_r > max_r_hard) {
                continue;
            }

            CloudPtr aligned_src(new PointCloudType());
            pcl::transformPointCloud(*sub_j, *aligned_src, T_final.matrix().cast<float>());
            pcl::KdTreeFLANN<PointType> kdtree;
            kdtree.setInputCloud(sub_i);
            std::vector<int> nn_idx(1);
            std::vector<float> nn_sq_dist(1);
            int inliers = 0;
            double sum_d2 = 0.0;
            for (const auto& pt : aligned_src->points) {
                if (kdtree.nearestKSearch(pt, 1, nn_idx, nn_sq_dist) > 0 && nn_sq_dist[0] <= max_d2) {
                    inliers++;
                    sum_d2 += nn_sq_dist[0];
                }
            }
            const double overlap = static_cast<double>(inliers) / static_cast<double>(aligned_src->size());
            const double rmse = inliers > 0 ? std::sqrt(sum_d2 / inliers) : 1e9;
            if (overlap < cfg.min_ov || rmse > cfg.max_rmse) {
                continue;
            }
            if (p_idx == 0 && corr_r > cfg.corr_r_lim && !(overlap >= 0.70 && rmse <= 0.21)) {
                continue;
            }

            auto e = std::make_shared<miao::EdgeSE3>();
            e->SetVertex(0, optimizer_->GetVertex(best_i));
            e->SetVertex(1, optimizer_->GetVertex(j));
            e->SetMeasurement(T_final);
            e->SetInformation(info_local);
            auto rk = std::make_shared<miao::RobustKernelCauchy>();
            rk->SetDelta(cfg.delta);
            e->SetRobustKernel(rk);
            optimizer_->AddEdge(e);
            edge_loops_.emplace_back(e);
            added++;
        }

        int rej_cnt = 0;
        if (added > 0) {
            std::vector<SE3> before_solve;
            before_solve.reserve(kf_vert_.size());
            for (const auto& vertex : kf_vert_) before_solve.push_back(vertex->Estimate());

            optimizer_->InitializeOptimization();
            optimizer_->SetVerbose(false);
            optimizer_->Optimize(50);

            for (size_t idx = start_edge_idx; idx < edge_loops_.size(); ++idx) {
                auto& e = edge_loops_[idx];
                if (!e || e->Level() != 0) continue;
                if (!std::isfinite(e->Chi2()) || e->Chi2() > cfg.delta) {
                    e->SetLevel(1);
                    rej_cnt++;
                } else {
                    e->SetRobustKernel(nullptr);
                    existing_v.push_back(e->GetVertex(1)->GetId());
                }
            }
            if (rej_cnt > 0) {
                for (size_t i = 0; i < kf_vert_.size(); ++i) kf_vert_[i]->SetEstimate(before_solve[i]);
            }
            optimizer_->InitializeOptimization();
            optimizer_->SetVerbose(false);
            optimizer_->Optimize(50);
            for (auto& vert : kf_vert_) {
                const int id = vert->GetId();
                if (id >= 0 && id < n) {
                    all_keyframes_[id]->SetOptPose(vert->Estimate());
                }
            }
        }
        total_added += added;
        total_rejected += rej_cnt;
        LOG(INFO) << "DensifyRevisitConstraints pass " << p_idx << ": added " << added << ", rejected " << rej_cnt
                  << " corridor edges";
    }
    LOG(INFO) << "DensifyRevisitConstraints: added " << total_added << ", rejected " << total_rejected
              << " corridor edges";
}

void LoopClosing::RefineMapWithPlanarBA() {
    const int n = static_cast<int>(all_keyframes_.size());
    if (n < 20) {
        return;
    }

    // 1. Pre-extract body-frame points once per KF (deterministic voxel downsample + range gate)
    std::vector<std::vector<Vec3d>> kf_pts(n);
    for (int k = 0; k < n; ++k) {
        CloudPtr cloud = all_keyframes_[k]->GetCloud();
        if (!cloud || cloud->empty()) {
            continue;
        }
        CloudPtr ds = VoxelGrid(cloud, 0.25f);
        auto& pts = kf_pts[k];
        pts.reserve(ds->size());
        for (const auto& pt : ds->points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
                continue;
            }
            const Vec3d p(pt.x, pt.y, pt.z);
            const double r = p.norm();
            if (r >= 1.5 && r <= 85.0) {
                pts.push_back(p);
            }
        }
    }

    // 2. Collect all active pose-graph edges (odometry + loop closures)
    struct PoseEdge {
        int i = 0;
        int j = 0;
        SE3 T_meas;
        Mat6d info;
        int edge_kind = 0;  // 0=odom, 1=skip, 2=loop, 3=post4_revisit
    };
    std::vector<PoseEdge> edges;
    int gap_odom_cnt = 0;
    for (const auto& e : edge_odom_) {
        if (e && e->Level() == 0 && e->Information()(3, 3) < 0.5 * info_motion_(3, 3)) {
            gap_odom_cnt++;
        }
    }
    const bool is_gap_run = (gap_odom_cnt >= 10);
    LOG(INFO) << "RefineMapWithPlanarBA: gap_odom_cnt=" << gap_odom_cnt << " is_gap_run=" << is_gap_run;
    const double odom_ba_scale = is_gap_run ? 0.55 : 0.20;
    const double min_rot_info = 1.0 / ((2.5 * M_PI / 180.0) * (2.5 * M_PI / 180.0));
    const double min_xy_info = 1.0 / (0.50 * 0.50);
    auto collect_edges = [&](const std::vector<std::shared_ptr<miao::EdgeSE3>>& elist, double trans_scale,
                             double rot_scale, bool relax_turns, bool clamp_odom_floor, int edge_kind) {
        for (const auto& e : elist) {
            if (!e || e->Level() != 0) {
                continue;
            }
            const int u = e->GetVertex(0)->GetId();
            const int v = e->GetVertex(1)->GetId();
            if (u < 0 || v < 0 || u >= n || v >= n || u == v) {
                continue;
            }
            Mat6d info = e->Information();
            const bool is_gap_edge = (e->Information()(3, 3) < 0.5 * info_motion_(3, 3));
            info.block<3, 3>(0, 0) *= trans_scale;
            info.block<3, 3>(3, 3) *= rot_scale;
            if (relax_turns && !is_gap_edge) {
                const double rot_deg = e->GetMeasurement().so3().log().norm() * 180.0 / M_PI;
                if (rot_deg > 4.0) {
                    const double r_relax = 1.0 / (1.0 + 0.35 * (rot_deg - 4.0));
                    info.block<3, 3>(3, 3) *= r_relax;
                }
            }
            if (clamp_odom_floor) {
                for (int d = 0; d < 2; ++d) info(d, d) = std::max(info(d, d), min_xy_info);
                for (int d = 3; d < 6; ++d) info(d, d) = std::max(info(d, d), min_rot_info);
            }
            edges.push_back({u, v, e->GetMeasurement(), info, edge_kind});
        }
    };
    const double odom_xy_scale = is_gap_run ? 0.55 : 0.35;
    const double odom_rot_scale = is_gap_run ? 0.55 : 0.35;
    collect_edges(edge_odom_, odom_xy_scale, odom_rot_scale, is_gap_run, true, 0);
    if (!is_gap_run && !edge_skip_.empty()) {
        collect_edges(edge_skip_, 0.50, 0.80, false, false, 1);
    }
    collect_edges(edge_loops_, 1.0, 1.0, false, false, 2);
    if (edges.empty()) {
        return;
    }

    // 3. Initialize poses from current optimized trajectory
    std::vector<SE3> poses(n);
    for (int k = 0; k < n; ++k) {
        poses[k] = all_keyframes_[k]->GetOptPose();
    }
    const std::vector<SE3> init_poses = poses;
    auto log_xray = [&](const char* tag, const std::vector<SE3>& P) {
        if (n <= 690) return;
        std::ostringstream oss;
        oss << "RefineMapWithPlanarBA " << tag;
        for (int k : {134, 220, 275, 296, 335, 357, 429, 633, 668, 690}) {
            const Vec3d& t = P[k].translation();
            oss << " " << k << ":(" << t.x() << "," << t.y() << "," << t.z() << ")";
        }
        LOG(INFO) << oss.str();
    };
    log_xray("pre_kf", poses);

    // Precompute clean-KF gravity-up reference (skipping blackout gap KFs)
    std::vector<bool> grav_valid(n, true);
    for (int k = 1; k < n; ++k) {
        if ((all_keyframes_[k - 1]->GetLIOPose().inverse() * all_keyframes_[k]->GetLIOPose()).translation().norm() >
            2.45) {
            grav_valid[k - 1] = false;
            grav_valid[k] = false;
        }
    }
    std::vector<Vec3d> u_lio_up(n);
    for (int k = 0; k < n; ++k) {
        u_lio_up[k] = init_poses[k].so3().inverse() * Vec3d::UnitZ();
    }
    const double sigma_grav = 3.0 * M_PI / 180.0;
    const double w_grav = 1.0 / (sigma_grav * sigma_grav);

    struct BaPass {
        double voxel_size;
        double shift;
        double max_thick;
        double max_ratio;
        double sigma_local;
        double sigma_macro;
        double cauchy_delta;
        double macro_delta;
        int max_iters;
        bool merge_vertical;
        double merge_ang_deg;
        double merge_dist_m;
        double stage2_ang_deg;
        double stage2_dist_m;
    };
    const std::vector<BaPass> passes = {
        {2.5, 0.0, 0.20, 0.045, 0.065, 0.036, 0.16, 0.40, 28, true,  6.0, 0.35, 6.0, 1.25},
        {2.5, 0.5, 0.18, 0.042, 0.058, 0.030, 0.14, 0.30, 28, true,  5.5, 0.30, 5.0, 1.00},
        {2.0, 0.0, 0.15, 0.038, 0.052, 0.024, 0.11, 0.24, 30, true,  4.5, 0.24, 4.0, 0.75},
        {2.0, 0.5, 0.15, 0.038, 0.048, 0.022, 0.10, 0.20, 30, true,  4.0, 0.22, 3.5, 0.55},
        {1.5, 0.0, 0.11, 0.030, 0.045, 0.022, 0.08, 0.18, 24, false, 0.0, 0.00, 0.0, 0.00},
        {1.0, 0.0, 0.16, 0.100, 0.0060, 0.022, 0.025, 0.18, 40, false, 0.0, 0.00, 0.0, 0.00},
    };

    struct VoxelPt {
        int32_t vx, vy, vz;
        int kf_id;
        Vec3d p_body;
    };
    struct KfCluster {
        int kf_id = 0;
        double cnt = 0.0;
        Vec3d sum_p = Vec3d::Zero();
        Mat3d sum_pp = Mat3d::Zero();
    };
    struct PlanarVoxel {
        std::vector<KfCluster> clusters;
        double total_pts = 0.0;
        double w_base = 0.0;
        double delta2 = 0.0;
        int macro_nvox = 0;
        double macro_span = 0.0;
        bool is_large_macro = false;
        Vec3d macro_c = Vec3d::Zero();
        Vec3d macro_n = Vec3d::UnitX();
    };
    struct RoadStepCluster {
        int kf_id = 0;
        double weight = 0.0;
        Vec3d mu_b = Vec3d::Zero();
    };
    struct RoadStepFactor {
        Vec3d n_road = Vec3d::UnitZ();
        std::vector<RoadStepCluster> early;
        std::vector<RoadStepCluster> late;
        double w_step = 0.0;
        double delta2 = 0.0;
    };

    auto compute_voxel_cov = [](const PlanarVoxel& v, const std::vector<SE3>& P, Vec3d& c, Mat3d& Cov) {
        Vec3d sum_w = Vec3d::Zero();
        Mat3d Q_w = Mat3d::Zero();
        for (const auto& cl : v.clusters) {
            const Mat3d R_k = P[cl.kf_id].so3().matrix();
            const Vec3d t_k = P[cl.kf_id].translation();
            const Vec3d Rs = R_k * cl.sum_p;
            sum_w += Rs + cl.cnt * t_k;
            Q_w += R_k * cl.sum_pp * R_k.transpose() + Rs * t_k.transpose() + t_k * Rs.transpose() +
                   cl.cnt * (t_k * t_k.transpose());
        }
        const double inv_n = 1.0 / v.total_pts;
        c = sum_w * inv_n;
        Cov = Q_w * inv_n - c * c.transpose();
        Cov = 0.5 * (Cov + Cov.transpose());
    };

    auto log_road_z = [&](const std::vector<SE3>& P, const char* tag, float max_r) {
        struct RoadCell {
            std::vector<float> z1;
            std::vector<float> z2;
            uint8_t reg_mask = 0;
        };
        std::unordered_map<uint64_t, RoadCell> cells;
        const float max_r2 = max_r * max_r;
        for (int k = 0; k < n; ++k) {
            CloudPtr cloud = all_keyframes_[k]->GetCloud();
            if (!cloud || cloud->empty()) continue;
            const bool is_p1 = (k < 380);
            uint8_t rmask = 0;
            if (!is_p1) {
                if (k >= 490 && k < 585) rmask |= 1;
                if (k >= 420 && k < 495) rmask |= 2;
                if (k >= 630) rmask |= 4;
            }
            const SE3& T_k = P[k];
            for (const auto& pt : cloud->points) {
                if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
                if (pt.z >= -0.15f || pt.z <= -1.5f) continue;
                const float r2 = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
                if (r2 > max_r2) continue;
                const Vec3d pw = T_k * Vec3d(pt.x, pt.y, pt.z);
                const int32_t ix = static_cast<int32_t>(std::floor(pw.x()));
                const int32_t iy = static_cast<int32_t>(std::floor(pw.y()));
                const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) |
                                     static_cast<uint32_t>(iy);
                auto& cell = cells[key];
                if (is_p1) {
                    cell.z1.push_back(static_cast<float>(pw.z()));
                } else {
                    cell.z2.push_back(static_cast<float>(pw.z()));
                    cell.reg_mask |= rmask;
                }
            }
        }
        auto pct = [](std::vector<float>& v, double q) -> double {
            std::sort(v.begin(), v.end());
            const double pos = q * static_cast<double>(v.size() - 1);
            const size_t lo = static_cast<size_t>(std::floor(pos));
            const size_t hi = std::min(lo + 1, v.size() - 1);
            const double frac = pos - static_cast<double>(lo);
            return static_cast<double>(v[lo]) * (1.0 - frac) + static_cast<double>(v[hi]) * frac;
        };
        struct WorstCell {
            float dz_cm;
            int32_t ix, iy;
            double p50_1, p50_2, sp1, sp2;
            size_t n1, n2;
        };
        std::vector<float> dz_all, dz_upper, dz_east, dz_west;
        std::vector<WorstCell> worst_upper, worst_east;
        const bool log_worst = (std::string(tag) == "Pass1vsPass2RoadZ_r12");
        for (auto& kv : cells) {
            auto& c = kv.second;
            if (c.z1.size() < 5 || c.z2.size() < 5) continue;
            const double p10_1 = pct(c.z1, 0.10), p50_1 = pct(c.z1, 0.50), p90_1 = pct(c.z1, 0.90);
            const double p10_2 = pct(c.z2, 0.10), p50_2 = pct(c.z2, 0.50), p90_2 = pct(c.z2, 0.90);
            const double sp1 = p90_1 - p10_1;
            const double sp2 = p90_2 - p10_2;
            if (sp1 > 0.15 || sp2 > 0.15) continue;
            const float dz_cm = static_cast<float>(std::abs(p50_1 - p50_2) * 100.0);
            dz_all.push_back(dz_cm);
            const int32_t ix = static_cast<int32_t>(static_cast<uint32_t>(kv.first >> 32));
            const int32_t iy = static_cast<int32_t>(static_cast<uint32_t>(kv.first & 0xffffffffu));
            if (c.reg_mask & 1) {
                dz_upper.push_back(dz_cm);
                if (log_worst) worst_upper.push_back({dz_cm, ix, iy, p50_1, p50_2, sp1, sp2, c.z1.size(), c.z2.size()});
            }
            if (c.reg_mask & 2) {
                dz_east.push_back(dz_cm);
                if (log_worst) worst_east.push_back({dz_cm, ix, iy, p50_1, p50_2, sp1, sp2, c.z1.size(), c.z2.size()});
            }
            if (c.reg_mask & 4) dz_west.push_back(dz_cm);
        }
        auto fmt_stat = [&](const char* name, std::vector<float>& v) -> std::string {
            std::ostringstream oss;
            if (v.empty()) {
                oss << name << "(n=0)";
            } else {
                oss << name << "(n=" << v.size() << ", p50=" << pct(v, 0.50) << "cm, p90=" << pct(v, 0.90) << "cm)";
            }
            return oss.str();
        };
        LOG(INFO) << tag << ": " << fmt_stat("combined", dz_all) << " "
                  << fmt_stat("upper_road", dz_upper) << " " << fmt_stat("east_bend", dz_east) << " "
                  << fmt_stat("west_leg", dz_west);
        if (log_worst) {
            auto dump_worst = [&](const char* name, std::vector<WorstCell>& wc) {
                std::sort(wc.begin(), wc.end(), [](const WorstCell& a, const WorstCell& b) { return a.dz_cm > b.dz_cm; });
                std::ostringstream wss;
                wss << tag << " worst_" << name << ":";
                const size_t lim = std::min<size_t>(6, wc.size());
                for (size_t i = 0; i < lim; ++i) {
                    const auto& w = wc[i];
                    wss << " (" << w.ix << "," << w.iy << " dz=" << w.dz_cm << "cm z=" << w.p50_1 << "/" << w.p50_2
                        << " sp=" << w.sp1 << "/" << w.sp2 << " n=" << w.n1 << "/" << w.n2 << ")";
                }
                LOG(INFO) << wss.str();
            };
            dump_worst("upper_road", worst_upper);
            dump_worst("east_bend", worst_east);
        }
    };

    if (n >= 500) {
        log_road_z(init_poses, "Pass1vsPass2RoadZ_preBA_r12", 12.0f);
    }

    std::vector<PlanarVoxel> carried_macros;
    std::vector<SE3> pass4_poses;
    std::vector<std::vector<Vec3d>> kf_pts_ground;
    for (size_t p_idx = 0; p_idx < passes.size(); ++p_idx) {
        const auto t_pass = std::chrono::steady_clock::now();
        const auto& cfg = passes[p_idx];
        const bool z_polish = (p_idx >= 5 && pass4_poses.size() == static_cast<size_t>(n));
        const double cur_w_grav = z_polish ? (0.75 * w_grav) : w_grav;
        const double odom_trans_scale = z_polish ? 0.05 : 1.0;
        const double odom_rot_scale_z = z_polish ? 0.18 : 1.0;
        const double skip_scale = z_polish ? 0.02 : 1.0;
        const double loop_scale = z_polish ? 0.02 : 1.0;
        const double w_lock_xy = 1.0 / (0.015 * 0.015);
        const double w_lock_z = 1.0 / (0.15 * 0.15);
        const double w_lock_yaw = 1.0 / ((0.025 * M_PI / 180.0) * (0.025 * M_PI / 180.0));
        const double inv_V = 1.0 / cfg.voxel_size;
        const double local_delta2 = cfg.cauchy_delta * cfg.cauchy_delta;
        const double macro_delta2 = cfg.macro_delta * cfg.macro_delta;
        struct MacroInfo {
            int nvox = 0;
            int nkfs = 0;
            double ang_deg = 0.0;
            double thick_cm = 0.0;
            double span_m = 0.0;
            double cx = 0.0;
            double cy = 0.0;
        };
        std::vector<MacroInfo> macro_infos;

        if (z_polish && kf_pts_ground.empty()) {
            kf_pts_ground.resize(n);
            for (int k = 0; k < n; ++k) {
                CloudPtr cloud = all_keyframes_[k]->GetCloud();
                if (!cloud || cloud->empty()) {
                    continue;
                }
                CloudPtr ds = VoxelGrid(cloud, 0.10f);
                auto& pts = kf_pts_ground[k];
                pts.reserve(ds->size());
                for (const auto& pt : ds->points) {
                    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
                        continue;
                    }
                    if (pt.z < -1.5f || pt.z > -0.15f) {
                        continue;
                    }
                    const Vec3d p(pt.x, pt.y, pt.z);
                    const double r = p.norm();
                    if (r >= 0.3 && r <= 12.0) {
                        pts.push_back(p);
                    }
                }
            }
        }
        const auto& src_pts = z_polish ? kf_pts_ground : kf_pts;

        // Deterministic voxel extraction via lexicographic sort
        std::vector<VoxelPt> vpts;
        size_t est_pts = 0;
        for (const auto& pts : src_pts) est_pts += pts.size();
        vpts.reserve(est_pts);

        for (int k = 0; k < n; ++k) {
            const SE3& T_k = poses[k];
            for (const auto& p : src_pts[k]) {
                const Vec3d pw = T_k * p;
                const int32_t vx = static_cast<int32_t>(std::floor(pw.x() * inv_V + cfg.shift));
                const int32_t vy = static_cast<int32_t>(std::floor(pw.y() * inv_V + cfg.shift));
                const int32_t vz = z_polish ? 0 : static_cast<int32_t>(std::floor(pw.z() * inv_V + cfg.shift));
                vpts.push_back({vx, vy, vz, k, p});
            }
        }
        std::sort(vpts.begin(), vpts.end(), [](const VoxelPt& a, const VoxelPt& b) {
            if (a.vx != b.vx) return a.vx < b.vx;
            if (a.vy != b.vy) return a.vy < b.vy;
            if (a.vz != b.vz) return a.vz < b.vz;
            return a.kf_id < b.kf_id;
        });

        struct RawVoxel {
            int32_t vx, vy, vz;
            Vec3d c;
            Vec3d n_w;
            bool is_vert = false;
            std::vector<KfCluster> clusters;
        };
        std::vector<RawVoxel> raw_voxels;
        std::vector<PlanarVoxel> voxels;
        std::vector<RoadStepFactor> road_steps;
        int vert_voxels = 0;
        int horiz_voxels = 0;
        int stage1_cnt = 0;
        int macro_planes = 0;
        size_t idx = 0;
        while (idx < vpts.size()) {
            const int32_t vx = vpts[idx].vx;
            const int32_t vy = vpts[idx].vy;
            const int32_t vz = vpts[idx].vz;
            size_t end = idx + 1;
            while (end < vpts.size() && vpts[end].vx == vx && vpts[end].vy == vy && vpts[end].vz == vz) {
                end++;
            }

            // Build per-KF clusters inside this voxel
            std::vector<KfCluster> raw_clusters;
            size_t c_idx = idx;
            while (c_idx < end) {
                const int kid = vpts[c_idx].kf_id;
                KfCluster cl;
                cl.kf_id = kid;
                while (c_idx < end && vpts[c_idx].kf_id == kid) {
                    const Vec3d& pb = vpts[c_idx].p_body;
                    cl.cnt += 1.0;
                    cl.sum_p += pb;
                    cl.sum_pp += pb * pb.transpose();
                    c_idx++;
                }
                if (cl.cnt >= 1.0) {
                    raw_clusters.push_back(cl);
                }
            }
            idx = end;

            const size_t min_cl = z_polish ? 2 : 3;
            if (raw_clusters.size() < min_cl) {
                continue;
            }
            if (raw_clusters.back().kf_id - raw_clusters.front().kf_id < 3) {
                continue;
            }
            double total_pts = 0.0;
            for (const auto& cl : raw_clusters) total_pts += cl.cnt;
            const double min_raw_pts = z_polish ? 6.0 : 15.0;
            if (total_pts < min_raw_pts) {
                continue;
            }

            PlanarVoxel pv_tmp;
            pv_tmp.clusters = raw_clusters;
            pv_tmp.total_pts = total_pts;

            Vec3d c;
            Mat3d Cov;
            compute_voxel_cov(pv_tmp, poses, c, Cov);
            Eigen::SelfAdjointEigenSolver<Mat3d> eig(Cov);
            if (eig.info() != Eigen::Success) {
                continue;
            }
            const Vec3d evals = eig.eigenvalues();
            const double min_lam2 = z_polish ? 0.03 : 0.06;
            if (evals(2) <= min_lam2 || evals(1) <= 0.06 * evals(2) || evals(0) < 0.0 ||
                evals(0) >= cfg.max_ratio * evals(1) || std::sqrt(evals(0)) > cfg.max_thick) {
                continue;
            }
            const Vec3d n_w = eig.eigenvectors().col(0);
            const bool is_vert = (std::abs(n_w.z()) < 0.25);
            if (is_vert) {
                vert_voxels++;
            } else if (std::abs(n_w.z()) > 0.80) {
                horiz_voxels++;
            }
            raw_voxels.push_back({vx, vy, vz, c, n_w, is_vert, std::move(raw_clusters)});
        }

        auto cap_and_push = [&](const std::vector<KfCluster>& src, size_t max_kfs, double w_base) {
            std::vector<KfCluster> capped;
            if (src.size() > max_kfs) {
                capped.reserve(max_kfs);
                const size_t M = src.size();
                for (size_t s = 0; s < max_kfs; ++s) {
                    const size_t pick = (s * (M - 1)) / (max_kfs - 1);
                    capped.push_back(src[pick]);
                }
            } else {
                capped = src;
            }
            double tot = 0.0;
            for (const auto& cl : capped) tot += cl.cnt;
            const double min_pts = z_polish ? 10.0 : 15.0;
            if (capped.size() < 2 || tot < min_pts) {
                return;
            }
            voxels.push_back({std::move(capped), tot, w_base, local_delta2});
        };

        if (cfg.merge_vertical) {
            auto pack_key = [](int32_t x, int32_t y, int32_t z) -> uint64_t {
                constexpr uint64_t kOff = (1ULL << 20);
                constexpr uint64_t kMask = (1ULL << 21) - 1ULL;
                return (((static_cast<uint64_t>(x) + kOff) & kMask) << 42) |
                       (((static_cast<uint64_t>(y) + kOff) & kMask) << 21) |
                       ((static_cast<uint64_t>(z) + kOff) & kMask);
            };
            std::unordered_map<uint64_t, int> vert_lut;
            vert_lut.reserve(vert_voxels * 2 + 16);
            for (int i = 0; i < static_cast<int>(raw_voxels.size()); ++i) {
                if (raw_voxels[i].is_vert) {
                    vert_lut.emplace(pack_key(raw_voxels[i].vx, raw_voxels[i].vy, raw_voxels[i].vz), i);
                }
            }
            struct Stage1Seg {
                std::vector<int> comp;
                Vec3d c = Vec3d::Zero();
                Vec3d n = Vec3d::UnitX();
                Vec3d bmin = Vec3d::Zero();
                Vec3d bmax = Vec3d::Zero();
            };
            std::vector<Stage1Seg> stage1_segs;

            auto build_combined_clusters = [&](const std::vector<int>& vox_ids, size_t max_kfs, double max_pts_per_kf,
                                               std::vector<KfCluster>& out_cl, double& out_tot) {
                std::vector<KfCluster> all_cl;
                for (int id : vox_ids) {
                    const auto& cls = raw_voxels[id].clusters;
                    for (auto cl : cls) {
                        if (cl.cnt > 3.0) {
                            const double s = 3.0 / cl.cnt;
                            cl.cnt = 3.0;
                            cl.sum_p *= s;
                            cl.sum_pp *= s;
                        }
                        all_cl.push_back(std::move(cl));
                    }
                }
                std::sort(all_cl.begin(), all_cl.end(),
                          [](const KfCluster& a, const KfCluster& b) { return a.kf_id < b.kf_id; });
                std::vector<KfCluster> merged_cl;
                merged_cl.reserve(all_cl.size());
                for (const auto& cl : all_cl) {
                    if (!merged_cl.empty() && merged_cl.back().kf_id == cl.kf_id) {
                        merged_cl.back().cnt += cl.cnt;
                        merged_cl.back().sum_p += cl.sum_p;
                        merged_cl.back().sum_pp += cl.sum_pp;
                    } else {
                        merged_cl.push_back(cl);
                    }
                }
                out_cl.clear();
                if (merged_cl.size() > max_kfs) {
                    out_cl.reserve(max_kfs);
                    const size_t M = merged_cl.size();
                    for (size_t s = 0; s < max_kfs; ++s) {
                        out_cl.push_back(merged_cl[(s * (M - 1)) / (max_kfs - 1)]);
                    }
                } else {
                    out_cl = std::move(merged_cl);
                }
                if (max_pts_per_kf > 0.0) {
                    for (auto& cl : out_cl) {
                        if (cl.cnt > max_pts_per_kf) {
                            const double s = max_pts_per_kf / cl.cnt;
                            cl.cnt = max_pts_per_kf;
                            cl.sum_p *= s;
                            cl.sum_pp *= s;
                        }
                    }
                }
                out_tot = 0.0;
                for (const auto& cl : out_cl) out_tot += cl.cnt;
            };

            auto push_stage1_seg = [&](const Stage1Seg& seg) -> bool {
                std::vector<KfCluster> capped;
                double tot = 0.0;
                build_combined_clusters(seg.comp, 160, 8.0, capped, tot);
                if (capped.size() >= 3 && tot >= 15.0) {
                    PlanarVoxel mpv;
                    mpv.clusters = std::move(capped);
                    mpv.total_pts = tot;
                    Vec3d mc;
                    Mat3d mCov;
                    compute_voxel_cov(mpv, poses, mc, mCov);
                    Eigen::SelfAdjointEigenSolver<Mat3d> meig(mCov);
                    if (meig.info() == Eigen::Success && meig.eigenvalues()(0) >= 0.0 &&
                        std::sqrt(meig.eigenvalues()(0)) <= cfg.max_thick * 1.8) {
                        const double span_m = (seg.bmax - seg.bmin).head<2>().norm();
                        const int nkfs = static_cast<int>(mpv.clusters.size());
                        const double thick_m = std::sqrt(meig.eigenvalues()(0));
                        const double max_large_thick = (p_idx <= 1) ? 0.18 : 0.13;
                        const bool is_large = (span_m >= 25.0 && nkfs >= 18 && thick_m <= max_large_thick);
                        const double comp_scale =
                            is_large ? std::min(360.0, std::max(2.8 * static_cast<double>(seg.comp.size()), 2.2 * span_m))
                                     : std::min(80.0, 1.5 * static_cast<double>(seg.comp.size()));
                        const double sig = is_large ? cfg.sigma_macro : cfg.sigma_local;
                        mpv.w_base = comp_scale / (sig * sig);
                        mpv.delta2 = macro_delta2;
                        mpv.macro_nvox = static_cast<int>(seg.comp.size());
                        mpv.macro_span = span_m;
                        mpv.is_large_macro = is_large;
                        mpv.macro_c = mc;
                        mpv.macro_n = meig.eigenvectors().col(0);
                        if (p_idx == 0 || p_idx == 2 || p_idx == 3) {
                            const Vec3d mn = meig.eigenvectors().col(0);
                            const double ang_deg = std::fmod(std::atan2(mn.y(), mn.x()) * 180.0 / M_PI + 180.0, 180.0);
                            macro_infos.push_back({static_cast<int>(seg.comp.size()),
                                                   nkfs,
                                                   ang_deg,
                                                   100.0 * thick_m,
                                                   span_m,
                                                   mc.x(),
                                                   mc.y()});
                        }
                        voxels.push_back(std::move(mpv));
                        return true;
                    }
                }
                for (int id : seg.comp) {
                    cap_and_push(raw_voxels[id].clusters, 24, 2.0 / (cfg.sigma_local * cfg.sigma_local));
                }
                return false;
            };

            const double cos_th = std::cos(cfg.merge_ang_deg * M_PI / 180.0);
            const double half_v = 0.5 * cfg.voxel_size;
            std::vector<char> visited(raw_voxels.size(), 0);
            for (int i = 0; i < static_cast<int>(raw_voxels.size()); ++i) {
                const auto& rv = raw_voxels[i];
                if (!rv.is_vert) {
                    cap_and_push(rv.clusters, 24, 1.0 / (cfg.sigma_local * cfg.sigma_local));
                    continue;
                }
                if (visited[i]) {
                    continue;
                }
                std::queue<int> q;
                std::vector<int> comp;
                visited[i] = 1;
                q.push(i);
                while (!q.empty()) {
                    const int cur = q.front();
                    q.pop();
                    comp.push_back(cur);
                    const auto& r1 = raw_voxels[cur];
                    for (int dx = -2; dx <= 2; ++dx) {
                        for (int dy = -2; dy <= 2; ++dy) {
                            for (int dz = -2; dz <= 2; ++dz) {
                                if (dx == 0 && dy == 0 && dz == 0) continue;
                                auto it = vert_lut.find(pack_key(r1.vx + dx, r1.vy + dy, r1.vz + dz));
                                if (it == vert_lut.end()) continue;
                                const int nb = it->second;
                                if (visited[nb]) continue;
                                const auto& r2 = raw_voxels[nb];
                                if (std::abs(r1.n_w.dot(r2.n_w)) < cos_th) continue;
                                if (std::abs(r1.n_w.dot(r2.c - r1.c)) > cfg.merge_dist_m) continue;
                                if (std::abs(r2.n_w.dot(r1.c - r2.c)) > cfg.merge_dist_m) continue;
                                visited[nb] = 1;
                                q.push(nb);
                            }
                        }
                    }
                }
                if (comp.size() >= 3) {
                    std::vector<KfCluster> seg_cl;
                    double seg_tot = 0.0;
                    build_combined_clusters(comp, 160, 8.0, seg_cl, seg_tot);
                    if (seg_cl.size() >= 3 && seg_tot >= 15.0) {
                        PlanarVoxel tmp_pv;
                        tmp_pv.clusters = std::move(seg_cl);
                        tmp_pv.total_pts = seg_tot;
                        Vec3d sc;
                        Mat3d sCov;
                        compute_voxel_cov(tmp_pv, poses, sc, sCov);
                        Eigen::SelfAdjointEigenSolver<Mat3d> seig(sCov);
                        if (seig.info() == Eigen::Success && seig.eigenvalues()(0) >= 0.0 &&
                            std::sqrt(seig.eigenvalues()(0)) <= cfg.max_thick * 1.8) {
                            Vec3d bmin = raw_voxels[comp[0]].c;
                            Vec3d bmax = raw_voxels[comp[0]].c;
                            for (int id : comp) {
                                bmin = bmin.cwiseMin(raw_voxels[id].c);
                                bmax = bmax.cwiseMax(raw_voxels[id].c);
                            }
                            bmin.array() -= half_v;
                            bmax.array() += half_v;
                            stage1_segs.push_back({std::move(comp), sc, seig.eigenvectors().col(0), bmin, bmax});
                            continue;
                        }
                    }
                }
                for (int id : comp) {
                    cap_and_push(raw_voxels[id].clusters, 24, 2.0 / (cfg.sigma_local * cfg.sigma_local));
                }
            }

            // Stage 2: Deterministic Union-Find coplanar segment association across doorways/courtyards
            stage1_cnt = static_cast<int>(stage1_segs.size());
            if (stage1_cnt > 0) {
                std::vector<int> parent(stage1_cnt);
                for (int i = 0; i < stage1_cnt; ++i) parent[i] = i;
                auto uf_find = [&](int x) {
                    while (parent[x] != x) {
                        parent[x] = parent[parent[x]];
                        x = parent[x];
                    }
                    return x;
                };
                const double s2_ang = (is_gap_run && p_idx == 3) ? 4.5 : cfg.stage2_ang_deg;
                const double s2_dist = (is_gap_run && p_idx == 3) ? 0.75 : cfg.stage2_dist_m;
                const double cos2 = std::cos(s2_ang * M_PI / 180.0);
                for (int i = 0; i < stage1_cnt; ++i) {
                    for (int j = i + 1; j < stage1_cnt; ++j) {
                        const auto& a = stage1_segs[i];
                        const auto& b = stage1_segs[j];
                        if (a.comp.size() < 3 || b.comp.size() < 3) continue;
                        const double dot_n = a.n.dot(b.n);
                        if (std::abs(dot_n) < cos2) continue;
                        const Vec3d n_avg = (a.n + (dot_n >= 0.0 ? 1.0 : -1.0) * b.n).normalized();
                        if (std::abs(n_avg.dot(b.c - a.c)) > s2_dist) continue;
                        const Vec3d pa = b.c.cwiseMax(a.bmin).cwiseMin(a.bmax);
                        const Vec3d pb = a.c.cwiseMax(b.bmin).cwiseMin(b.bmax);
                        const Vec3d mid = 0.5 * (pa + pb);
                        if (std::abs(a.n.dot(mid - a.c)) > s2_dist ||
                            std::abs(b.n.dot(mid - b.c)) > s2_dist) {
                            continue;
                        }
                        Vec3d gap = Vec3d::Zero();
                        for (int d = 0; d < 3; ++d) {
                            gap[d] = std::max(0.0, std::max(a.bmin[d] - b.bmax[d], b.bmin[d] - a.bmax[d]));
                        }
                        if (gap.norm() > 60.0) continue;
                        const int ri = uf_find(i);
                        const int rj = uf_find(j);
                        if (ri != rj) {
                            if (ri < rj) {
                                parent[rj] = ri;
                            } else {
                                parent[ri] = rj;
                            }
                        }
                    }
                }
                std::vector<std::vector<int>> groups(stage1_cnt);
                for (int i = 0; i < stage1_cnt; ++i) {
                    groups[uf_find(i)].push_back(i);
                }
                for (int r = 0; r < stage1_cnt; ++r) {
                    const auto& grp = groups[r];
                    if (grp.empty()) continue;
                    if (grp.size() == 1) {
                        if (stage1_segs[grp[0]].comp.size() >= 4) {
                            if (push_stage1_seg(stage1_segs[grp[0]])) {
                                macro_planes++;
                            }
                        } else {
                            for (int id : stage1_segs[grp[0]].comp) {
                                cap_and_push(raw_voxels[id].clusters, 24, 2.0 / (cfg.sigma_local * cfg.sigma_local));
                            }
                        }
                        continue;
                    }
                    std::vector<int> all_vox;
                    for (int si : grp) {
                        const auto& c_ids = stage1_segs[si].comp;
                        all_vox.insert(all_vox.end(), c_ids.begin(), c_ids.end());
                    }
                    std::vector<KfCluster> capped;
                    double tot = 0.0;
                    build_combined_clusters(all_vox, 160, 8.0, capped, tot);
                    bool merged_ok = false;
                    if (capped.size() >= 3 && tot >= 15.0) {
                        PlanarVoxel mpv;
                        mpv.clusters = std::move(capped);
                        mpv.total_pts = tot;
                        Vec3d mc;
                        Mat3d mCov;
                        compute_voxel_cov(mpv, poses, mc, mCov);
                        Eigen::SelfAdjointEigenSolver<Mat3d> meig(mCov);
                        if (meig.info() == Eigen::Success && meig.eigenvalues()(0) >= 0.0 &&
                            std::sqrt(meig.eigenvalues()(0)) <=
                                (p_idx <= 1 ? cfg.max_thick * 3.0 : cfg.max_thick * 2.5)) {
                            Vec3d g_bmin = stage1_segs[grp[0]].bmin;
                            Vec3d g_bmax = stage1_segs[grp[0]].bmax;
                            for (size_t gi = 1; gi < grp.size(); ++gi) {
                                g_bmin = g_bmin.cwiseMin(stage1_segs[grp[gi]].bmin);
                                g_bmax = g_bmax.cwiseMax(stage1_segs[grp[gi]].bmax);
                            }
                            const double span_m = (g_bmax - g_bmin).head<2>().norm();
                            const int nkfs = static_cast<int>(mpv.clusters.size());
                            const double thick_m = std::sqrt(meig.eigenvalues()(0));
                            const double max_large_thick = (p_idx <= 1) ? 0.18 : 0.13;
                            const bool is_large = (span_m >= 25.0 && nkfs >= 18 && thick_m <= max_large_thick);
                            const double comp_scale =
                                is_large ? std::min(360.0, std::max(2.8 * static_cast<double>(all_vox.size()), 2.2 * span_m))
                                         : std::min(140.0, 1.8 * static_cast<double>(all_vox.size()));
                            const double sig = is_large ? cfg.sigma_macro : cfg.sigma_local;
                            mpv.w_base = comp_scale / (sig * sig);
                            mpv.delta2 = macro_delta2;
                            mpv.macro_nvox = static_cast<int>(all_vox.size());
                            mpv.macro_span = span_m;
                            mpv.is_large_macro = is_large;
                            mpv.macro_c = mc;
                            mpv.macro_n = meig.eigenvectors().col(0);
                            if (p_idx == 0 || p_idx == 2 || p_idx == 3) {
                                const Vec3d mn = meig.eigenvectors().col(0);
                                const double ang_deg =
                                    std::fmod(std::atan2(mn.y(), mn.x()) * 180.0 / M_PI + 180.0, 180.0);
                                macro_infos.push_back({static_cast<int>(all_vox.size()),
                                                       nkfs,
                                                       ang_deg,
                                                       100.0 * thick_m,
                                                       span_m,
                                                       mc.x(),
                                                       mc.y()});
                            }
                            voxels.push_back(std::move(mpv));
                            macro_planes++;
                            merged_ok = true;
                        }
                    }
                    if (!merged_ok) {
                        for (int si : grp) {
                            if (push_stage1_seg(stage1_segs[si])) {
                                macro_planes++;
                            }
                        }
                    }
                }
            }
        } else {
            struct RoadCellStat {
                int32_t vx = 0, vy = 0;
                Vec3d ec = Vec3d::Zero(), lc = Vec3d::Zero();
                Mat3d eCov = Mat3d::Zero(), lCov = Mat3d::Zero();
                double ne = 0.0, nl = 0.0;
                std::vector<KfCluster> early_cl, late_cl;
            };
            std::vector<RoadCellStat> road_cells;
            std::unordered_map<uint64_t, size_t> road_cell_map;
            for (const auto& rv : raw_voxels) {
                if (z_polish) {
                    if (std::abs(rv.n_w.z()) <= 0.90) {
                        continue;
                    }
                    int max_gap = 0;
                    size_t split_idx = 0;
                    for (size_t ci = 1; ci < rv.clusters.size(); ++ci) {
                        const int gap = rv.clusters[ci].kf_id - rv.clusters[ci - 1].kf_id;
                        if (gap > max_gap) {
                            max_gap = gap;
                            split_idx = ci;
                        }
                    }
                    if (max_gap < 40 || split_idx < 1 || (rv.clusters.size() - split_idx) < 1) {
                        continue;
                    }
                    PlanarVoxel pv_early, pv_late;
                    pv_early.clusters.assign(rv.clusters.begin(), rv.clusters.begin() + static_cast<ptrdiff_t>(split_idx));
                    pv_late.clusters.assign(rv.clusters.begin() + static_cast<ptrdiff_t>(split_idx), rv.clusters.end());
                    for (const auto& cl : pv_early.clusters) pv_early.total_pts += cl.cnt;
                    for (const auto& cl : pv_late.clusters) pv_late.total_pts += cl.cnt;
                    if (pv_early.total_pts < 2.0 || pv_late.total_pts < 2.0) {
                        continue;
                    }
                    Vec3d ec, lc;
                    Mat3d eCov, lCov;
                    compute_voxel_cov(pv_early, poses, ec, eCov);
                    compute_voxel_cov(pv_late, poses, lc, lCov);
                    Eigen::SelfAdjointEigenSolver<Mat3d> eeig(eCov, Eigen::EigenvaluesOnly);
                    Eigen::SelfAdjointEigenSolver<Mat3d> leig(lCov, Eigen::EigenvaluesOnly);
                    if (eeig.info() != Eigen::Success || leig.info() != Eigen::Success ||
                        eeig.eigenvalues()(0) < -1e-6 || leig.eigenvalues()(0) < -1e-6) {
                        continue;
                    }
                    const double early_thick = std::sqrt(std::max(0.0, eeig.eigenvalues()(0)));
                    const double late_thick = std::sqrt(std::max(0.0, leig.eigenvalues()(0)));
                    if (early_thick > 0.055 || late_thick > 0.055 || std::abs(lc.z() - ec.z()) > 0.35) {
                        continue;
                    }
                    const uint64_t rkey = (static_cast<uint64_t>(static_cast<uint32_t>(rv.vx)) << 32) |
                                          static_cast<uint32_t>(rv.vy);
                    road_cell_map[rkey] = road_cells.size();
                    road_cells.push_back({rv.vx, rv.vy, ec, lc, eCov, lCov, pv_early.total_pts, pv_late.total_pts,
                                          pv_early.clusters, pv_late.clusters});
                    auto subsample_balance = [](const std::vector<KfCluster>& src) -> std::vector<KfCluster> {
                        constexpr size_t kMaxSide = 16;
                        std::vector<KfCluster> out;
                        if (src.size() > kMaxSide) {
                            out.reserve(kMaxSide);
                            const size_t M = src.size();
                            for (size_t s = 0; s < kMaxSide; ++s) {
                                out.push_back(src[(s * (M - 1)) / (kMaxSide - 1)]);
                            }
                        } else {
                            out = src;
                        }
                        double sum_cnt = 0.0;
                        for (auto& cl : out) {
                            if (cl.cnt > 5.0) {
                                const double sc = 5.0 / cl.cnt;
                                cl.cnt *= sc;
                                cl.sum_p *= sc;
                                cl.sum_pp *= sc;
                            }
                            sum_cnt += cl.cnt;
                        }
                        if (sum_cnt > 0.0) {
                            const double norm_s = 10.0 / sum_cnt;
                            for (auto& cl : out) {
                                cl.cnt *= norm_s;
                                cl.sum_p *= norm_s;
                                cl.sum_pp *= norm_s;
                            }
                        }
                        return out;
                    };
                    if (pv_early.total_pts >= 4.0 && pv_late.total_pts >= 4.0 &&
                        early_thick <= 0.050 && late_thick <= 0.050) {
                        std::vector<KfCluster> balanced = subsample_balance(pv_early.clusters);
                        std::vector<KfCluster> late_bal = subsample_balance(pv_late.clusters);
                        balanced.insert(balanced.end(), late_bal.begin(), late_bal.end());
                        voxels.push_back({std::move(balanced), 20.0, 3.0 / (cfg.sigma_local * cfg.sigma_local), local_delta2});
                    }
                } else {
                    const double horiz_w = 1.5;
                    const double vert_w = 2.0;
                    const double geom_w = rv.is_vert ? vert_w : horiz_w;
                    cap_and_push(rv.clusters, 24, geom_w / (cfg.sigma_local * cfg.sigma_local));
                }
            }
            if (z_polish && !road_cells.empty()) {
                road_steps.reserve(road_cells.size());
                auto build_side = [](const std::vector<KfCluster>& src) -> std::vector<RoadStepCluster> {
                    std::vector<RoadStepCluster> out;
                    out.reserve(src.size());
                    double sum_w = 0.0;
                    for (const auto& cl : src) {
                        if (cl.cnt <= 0.0) continue;
                        const Vec3d mu = cl.sum_p / cl.cnt;
                        const double w = cl.cnt / (1.0 + 0.02 * mu.squaredNorm());
                        out.push_back({cl.kf_id, w, mu});
                        sum_w += w;
                    }
                    if (sum_w > 0.0) {
                        const double inv_sw = 1.0 / sum_w;
                        for (auto& s : out) s.weight *= inv_sw;
                    }
                    return out;
                };
                for (const auto& rc : road_cells) {
                    std::vector<size_t> nb;
                    nb.reserve(9);
                    for (int dy = -1; dy <= 1; ++dy) {
                        for (int dx = -1; dx <= 1; ++dx) {
                            const uint64_t nkey =
                                (static_cast<uint64_t>(static_cast<uint32_t>(rc.vx + dx)) << 32) |
                                static_cast<uint32_t>(rc.vy + dy);
                            auto it = road_cell_map.find(nkey);
                            if (it != road_cell_map.end()) {
                                nb.push_back(it->second);
                            }
                        }
                    }
                    Vec3d n_road = Vec3d::UnitZ();
                    bool n_ok = false;
                    const size_t M_nb = nb.size();
                    if (M_nb >= 2) {
                        Vec3d bar_e = Vec3d::Zero();
                        Vec3d bar_l = Vec3d::Zero();
                        for (size_t ni : nb) {
                            bar_e += road_cells[ni].ec;
                            bar_l += road_cells[ni].lc;
                        }
                        const double inv_m = 1.0 / static_cast<double>(M_nb);
                        bar_e *= inv_m;
                        bar_l *= inv_m;
                        Mat3d S_e = Mat3d::Zero();
                        Mat3d S_l = Mat3d::Zero();
                        for (size_t ni : nb) {
                            const auto& nc = road_cells[ni];
                            const Vec3d de = nc.ec - bar_e;
                            const Vec3d dl = nc.lc - bar_l;
                            S_e += nc.eCov + de * de.transpose();
                            S_l += nc.lCov + dl * dl.transpose();
                        }
                        Mat3d Cov_patch = (S_e + S_l) / (2.0 * static_cast<double>(M_nb));
                        Cov_patch = 0.5 * (Cov_patch + Cov_patch.transpose());
                        Eigen::SelfAdjointEigenSolver<Mat3d> peig(Cov_patch);
                        if (peig.info() == Eigen::Success && peig.eigenvalues()(0) >= 0.0 &&
                            std::sqrt(peig.eigenvalues()(0)) <= 0.12) {
                            Vec3d cand = peig.eigenvectors().col(0);
                            if (cand.z() < 0.0) cand = -cand;
                            if (cand.z() >= 0.88) {
                                n_road = cand;
                                n_ok = true;
                            }
                        }
                    }
                    if (!n_ok) {
                        const double denom = rc.ne + rc.nl;
                        if (denom > 0.0) {
                            Mat3d Cov_w = (rc.ne * rc.eCov + rc.nl * rc.lCov) / denom;
                            Cov_w = 0.5 * (Cov_w + Cov_w.transpose());
                            Eigen::SelfAdjointEigenSolver<Mat3d> weig(Cov_w);
                            if (weig.info() == Eigen::Success && weig.eigenvalues()(0) >= 0.0) {
                                Vec3d cand = weig.eigenvectors().col(0);
                                if (cand.z() < 0.0) cand = -cand;
                                if (cand.z() >= 0.88) {
                                    n_road = cand;
                                }
                            }
                        }
                    }
                    std::vector<RoadStepCluster> early_s = build_side(rc.early_cl);
                    std::vector<RoadStepCluster> late_s = build_side(rc.late_cl);
                    if (!early_s.empty() && !late_s.empty()) {
                        const double conf = std::min(1.0, std::min(rc.ne, rc.nl) / 4.0);
                        const double step_sig = 0.0039;
                        const double step_del = 0.045;
                        const double w_step = conf / (step_sig * step_sig);
                        road_steps.push_back({n_road, std::move(early_s), std::move(late_s),
                                              w_step, step_del * step_del});
                    }
                }
            }
            for (const auto& cm : carried_macros) {
                PlanarVoxel mv = cm;
                if (p_idx == 4) {
                    mv.w_base *= 1.5;
                }
                voxels.push_back(std::move(mv));
            }
            macro_planes = static_cast<int>(carried_macros.size());
        }

        if (voxels.empty() && !z_polish) {
            LOG(INFO) << "RefineMapWithPlanarBA pass " << p_idx << ": 0 planar voxels, skipped";
            continue;
        }

        auto eval_cost = [&](const std::vector<SE3>& P, double& out_rms_cm, double* out_edge = nullptr,
                             double* out_grav = nullptr, double* out_plane = nullptr) -> double {
            double edge_cost = 0.0;
            for (const auto& e : edges) {
                if (e.edge_kind == 3 && !z_polish) continue;
                const Mat3d R_i = P[e.i].so3().matrix();
                const Mat3d R_m = e.T_meas.so3().matrix();
                const Vec3d t_ij = R_i.transpose() * (P[e.j].translation() - P[e.i].translation());
                const Vec3d e_t = R_m.transpose() * (t_ij - e.T_meas.translation());
                const Vec3d e_R = (e.T_meas.so3().inverse() * P[e.i].so3().inverse() * P[e.j].so3()).log();
                Vec6d err;
                err.head<3>() = e_t;
                err.tail<3>() = e_R;
                Mat6d eff_info = e.info;
                if (e.edge_kind == 3) {
                    const double r2 = err.dot(eff_info * err);
                    constexpr double kDelta2 = 25.0;
                    edge_cost += 0.5 * kDelta2 * std::log(1.0 + r2 / kDelta2);
                    continue;
                }
                if (e.edge_kind == 0) {
                    eff_info.block<2, 2>(0, 0) *= odom_trans_scale;
                    eff_info(2, 2) *= (z_polish ? 0.05 : 1.0);
                    eff_info.block<3, 3>(3, 3) *= odom_rot_scale_z;
                } else if (e.edge_kind == 1) {
                    eff_info *= skip_scale;
                } else {
                    eff_info *= loop_scale;
                }
                edge_cost += 0.5 * err.dot(eff_info * err);
            }
            double grav_cost = 0.0;
            for (int k = 1; k < n; ++k) {
                if (!grav_valid[k]) continue;
                const Vec3d uw = P[k].so3().matrix() * u_lio_up[k];
                grav_cost += 0.5 * cur_w_grav * (uw.x() * uw.x() + uw.y() * uw.y());
            }
            if (z_polish) {
                for (int k = 1; k < n; ++k) {
                    const Vec3d e_t = P[k].translation() - pass4_poses[k].translation();
                    edge_cost += 0.5 * (w_lock_xy * (e_t.x() * e_t.x() + e_t.y() * e_t.y()) +
                                        w_lock_z * e_t.z() * e_t.z());
                    const Vec3d e_r = (pass4_poses[k].so3().inverse() * P[k].so3()).log();
                    const Vec3d z_b = pass4_poses[k].so3().matrix().row(2).transpose();
                    const double e_yaw = z_b.dot(e_r);
                    edge_cost += 0.5 * w_lock_yaw * e_yaw * e_yaw;
                }
            }
            double plane_cost = 0.0;
            double sum_lam0 = 0.0;
            for (const auto& v : voxels) {
                Vec3d c;
                Mat3d Cov;
                compute_voxel_cov(v, P, c, Cov);
                Eigen::SelfAdjointEigenSolver<Mat3d> eig(Cov, Eigen::EigenvaluesOnly);
                const double lam0 = std::max(0.0, eig.eigenvalues()(0));
                plane_cost += 0.5 * v.w_base * v.delta2 * std::log(1.0 + lam0 / v.delta2);
                sum_lam0 += lam0;
            }
            for (const auto& f : road_steps) {
                Vec3d c1 = Vec3d::Zero();
                for (const auto& cl : f.early) {
                    c1 += cl.weight * (P[cl.kf_id] * cl.mu_b);
                }
                Vec3d c2 = Vec3d::Zero();
                for (const auto& cl : f.late) {
                    c2 += cl.weight * (P[cl.kf_id] * cl.mu_b);
                }
                const double r = f.n_road.dot(c2 - c1);
                plane_cost += 0.5 * f.w_step * f.delta2 * std::log(1.0 + (r * r) / f.delta2);
            }
            if (out_edge) *out_edge = edge_cost;
            if (out_grav) *out_grav = grav_cost;
            if (out_plane) *out_plane = plane_cost;
            out_rms_cm = voxels.empty() ? 0.0 : 100.0 * std::sqrt(sum_lam0 / static_cast<double>(voxels.size()));
            return edge_cost + grav_cost + plane_cost;
        };

        auto eval_step_rms_cm = [&](const std::vector<SE3>& P) -> double {
            if (road_steps.empty()) return 0.0;
            double sum_r2 = 0.0;
            for (const auto& f : road_steps) {
                Vec3d c1 = Vec3d::Zero();
                for (const auto& cl : f.early) c1 += cl.weight * (P[cl.kf_id] * cl.mu_b);
                Vec3d c2 = Vec3d::Zero();
                for (const auto& cl : f.late) c2 += cl.weight * (P[cl.kf_id] * cl.mu_b);
                const double r = f.n_road.dot(c2 - c1);
                sum_r2 += r * r;
            }
            return 100.0 * std::sqrt(sum_r2 / static_cast<double>(road_steps.size()));
        };
        const double init_step_rms = eval_step_rms_cm(poses);

        double init_rms = 0.0, init_edge = 0.0, init_grav = 0.0, init_plane = 0.0;
        const double init_cost = eval_cost(poses, init_rms, &init_edge, &init_grav, &init_plane);
        double cur_cost = init_cost;
        double cur_rms = init_rms;
        double cur_edge = init_edge, cur_grav = init_grav, cur_plane = init_plane;
        double lambda = 1e-2;
        int iters_done = 0;
        const char* stop_reason = "max_iters";

        for (int iter = 0; iter < cfg.max_iters; ++iter) {
            VecXd g = VecXd::Zero(6 * n);
            std::unordered_map<uint64_t, Mat6d> H_blocks;
            H_blocks.reserve(edges.size() * 3 + voxels.size() * 8 + road_steps.size() * 8);

            auto add_block = [&](int a, int b, const Mat6d& M) {
                if (a <= b) {
                    const uint64_t key = (static_cast<uint64_t>(a) << 32) | static_cast<uint32_t>(b);
                    auto it = H_blocks.find(key);
                    if (it == H_blocks.end()) {
                        H_blocks.emplace(key, M);
                    } else {
                        it->second += M;
                    }
                } else {
                    const uint64_t key = (static_cast<uint64_t>(b) << 32) | static_cast<uint32_t>(a);
                    auto it = H_blocks.find(key);
                    if (it == H_blocks.end()) {
                        H_blocks.emplace(key, M.transpose());
                    } else {
                        it->second += M.transpose();
                    }
                }
            };

            // Anchor KF 0
            add_block(0, 0, Mat6d::Identity() * 1e9);

            // Pose-graph edge factors
            for (const auto& e : edges) {
                if (e.edge_kind == 3 && !z_polish) continue;
                const Mat3d R_i = poses[e.i].so3().matrix();
                const Mat3d R_j = poses[e.j].so3().matrix();
                const Mat3d R_m = e.T_meas.so3().matrix();
                const Mat3d R_ij = R_i.transpose() * R_j;
                const Vec3d t_ij = R_i.transpose() * (poses[e.j].translation() - poses[e.i].translation());
                const Vec3d e_t = R_m.transpose() * (t_ij - e.T_meas.translation());
                const Vec3d e_R = (e.T_meas.so3().inverse() * poses[e.i].so3().inverse() * poses[e.j].so3()).log();
                Vec6d err;
                err.head<3>() = e_t;
                err.tail<3>() = e_R;

                const Mat3d Jr_inv = Mat3d::Identity() + 0.5 * SO3::hat(e_R);
                Mat6d Ji = Mat6d::Zero();
                Mat6d Jj = Mat6d::Zero();
                Ji.block<3, 3>(0, 0) = -R_m.transpose();
                Ji.block<3, 3>(0, 3) = R_m.transpose() * SO3::hat(t_ij);
                Ji.block<3, 3>(3, 3) = -Jr_inv * R_ij.transpose();
                Jj.block<3, 3>(0, 0) = R_m.transpose() * R_ij;
                Jj.block<3, 3>(3, 3) = Jr_inv;

                Mat6d eff_info = e.info;
                if (e.edge_kind == 3) {
                    const double r2 = err.dot(eff_info * err);
                    constexpr double kDelta2 = 25.0;
                    const double w_rob = 1.0 / (1.0 + r2 / kDelta2);
                    eff_info *= w_rob;
                } else if (e.edge_kind == 0) {
                    eff_info.block<2, 2>(0, 0) *= odom_trans_scale;
                    eff_info(2, 2) *= (z_polish ? 0.05 : 1.0);
                    eff_info.block<3, 3>(3, 3) *= odom_rot_scale_z;
                } else if (e.edge_kind == 1) {
                    eff_info *= skip_scale;
                } else {
                    eff_info *= loop_scale;
                }
                const Vec6d w_err = eff_info * err;
                g.segment<6>(6 * e.i) += Ji.transpose() * w_err;
                g.segment<6>(6 * e.j) += Jj.transpose() * w_err;

                add_block(e.i, e.i, Ji.transpose() * eff_info * Ji);
                add_block(e.j, e.j, Jj.transpose() * eff_info * Jj);
                add_block(e.i, e.j, Ji.transpose() * eff_info * Jj);
            }

            // Soft 2-DoF gravity-up prior (prevents global pitch/roll tipping while keeping yaw & Z free)
            for (int k = 1; k < n; ++k) {
                if (!grav_valid[k]) continue;
                const Mat3d R_k = poses[k].so3().matrix();
                const Vec3d uw = R_k * u_lio_up[k];
                const Vec2d eg = uw.head<2>();
                const Eigen::Matrix<double, 2, 3> Jg = (-R_k * SO3::hat(u_lio_up[k])).topRows<2>();
                g.segment<3>(6 * k + 3) += cur_w_grav * (Jg.transpose() * eg);
                Mat6d Hg = Mat6d::Zero();
                Hg.block<3, 3>(3, 3) = cur_w_grav * (Jg.transpose() * Jg);
                add_block(k, k, Hg);
            }

            if (z_polish) {
                for (int k = 1; k < n; ++k) {
                    const Mat3d R_k = poses[k].so3().matrix();
                    const Vec3d e_t = poses[k].translation() - pass4_poses[k].translation();
                    const Vec3d W_diag(w_lock_xy, w_lock_xy, w_lock_z);
                    g.segment<3>(6 * k) += R_k.transpose() * (W_diag.asDiagonal() * e_t);

                    const Vec3d e_r = (pass4_poses[k].so3().inverse() * poses[k].so3()).log();
                    const Vec3d z_b = pass4_poses[k].so3().matrix().row(2).transpose();
                    const double e_yaw = z_b.dot(e_r);
                    const Mat3d Jr_inv = Mat3d::Identity() + 0.5 * SO3::hat(e_r);
                    const Vec3d J_yaw = Jr_inv.transpose() * z_b;
                    g.segment<3>(6 * k + 3) += w_lock_yaw * e_yaw * J_yaw;

                    Mat6d Hl = Mat6d::Zero();
                    Hl.block<3, 3>(0, 0) = R_k.transpose() * W_diag.asDiagonal() * R_k;
                    Hl.block<3, 3>(3, 3) = w_lock_yaw * (J_yaw * J_yaw.transpose());
                    add_block(k, k, Hl);
                }
            }

            // BALM2 exact Schur-complement planar voxel factors
            std::vector<Eigen::Matrix<double, 3, 6>> B_list;
            for (const auto& v : voxels) {
                Vec3d c;
                Mat3d Cov;
                compute_voxel_cov(v, poses, c, Cov);
                Eigen::SelfAdjointEigenSolver<Mat3d> eig(Cov);
                if (eig.info() != Eigen::Success) {
                    continue;
                }
                const Vec3d evals = eig.eigenvalues();
                const double lam0 = std::max(0.0, evals(0));
                const double lam1 = evals(1);
                const double lam2 = evals(2);
                if (lam1 < 1e-5 || lam2 < 1e-5) {
                    continue;
                }
                const Vec3d n_w = eig.eigenvectors().col(0);
                const Vec3d u1_w = eig.eigenvectors().col(1);
                const Vec3d u2_w = eig.eigenvectors().col(2);

                const double Nv = v.total_pts;
                const double alpha = (v.w_base / Nv) / (1.0 + lam0 / v.delta2);
                const Vec3d inv_Hpp(1.0 / (Nv * lam1), 1.0 / (Nv * lam2), 1.0 / Nv);

                const size_t M = v.clusters.size();
                B_list.resize(M);
                for (size_t a = 0; a < M; ++a) {
                    const auto& cl = v.clusters[a];
                    const int k = cl.kf_id;
                    const Mat3d R_k = poses[k].so3().matrix();
                    const Vec3d t_k = poses[k].translation();
                    const double nk = cl.cnt;
                    const Vec3d& sk = cl.sum_p;
                    const Mat3d& Ck = cl.sum_pp;

                    const Vec3d n_b = R_k.transpose() * n_w;
                    const Vec3d u1_b = R_k.transpose() * u1_w;
                    const Vec3d u2_b = R_k.transpose() * u2_w;
                    const Mat3d K = -SO3::hat(n_b);
                    const Vec3d dt_w = t_k - c;
                    const double dn = n_w.dot(dt_w);
                    const double d1 = u1_w.dot(dt_w);
                    const double d2 = u2_w.dot(dt_w);

                    Vec6d gk;
                    gk.head<3>() = (n_b.dot(sk) + nk * dn) * n_b;
                    gk.tail<3>() = K * (Ck * n_b + dn * sk);
                    g.segment<6>(6 * k) += alpha * gk;

                    const Vec3d Ksk = K * sk;
                    Mat6d Hkk;
                    Hkk.block<3, 3>(0, 0) = nk * (n_b * n_b.transpose());
                    Hkk.block<3, 3>(0, 3) = n_b * Ksk.transpose();
                    Hkk.block<3, 3>(3, 0) = Hkk.block<3, 3>(0, 3).transpose();
                    Hkk.block<3, 3>(3, 3) = K * Ck * K.transpose();

                    Eigen::Matrix<double, 3, 6> Bk;
                    Bk.block<1, 3>(0, 0) = (u1_b.dot(sk) + nk * d1) * n_b.transpose();
                    Bk.block<1, 3>(0, 3) = (K * (Ck * u1_b + d1 * sk)).transpose();
                    Bk.block<1, 3>(1, 0) = (u2_b.dot(sk) + nk * d2) * n_b.transpose();
                    Bk.block<1, 3>(1, 3) = (K * (Ck * u2_b + d2 * sk)).transpose();
                    Bk.block<1, 3>(2, 0) = nk * n_b.transpose();
                    Bk.block<1, 3>(2, 3) = Ksk.transpose();
                    B_list[a] = Bk;

                    const Mat6d Hkk_s = alpha * (Hkk - Bk.transpose() * inv_Hpp.asDiagonal() * Bk);
                    add_block(k, k, Hkk_s);
                }

                for (size_t a = 0; a < M; ++a) {
                    const int ka = v.clusters[a].kf_id;
                    const Eigen::Matrix<double, 6, 3> BaT_inv = B_list[a].transpose() * inv_Hpp.asDiagonal();
                    for (size_t b = a + 1; b < M; ++b) {
                        const int kb = v.clusters[b].kf_id;
                        add_block(ka, kb, -alpha * (BaT_inv * B_list[b]));
                    }
                }
            }

            if (!road_steps.empty()) {
                std::vector<std::pair<int, Vec6d>> step_J;
                for (const auto& f : road_steps) {
                    step_J.clear();
                    step_J.reserve(f.early.size() + f.late.size());
                    Vec3d c1 = Vec3d::Zero();
                    for (const auto& cl : f.early) {
                        const Mat3d R_k = poses[cl.kf_id].so3().matrix();
                        c1 += cl.weight * (R_k * cl.mu_b + poses[cl.kf_id].translation());
                        const Vec3d n_b = R_k.transpose() * f.n_road;
                        Vec6d Jk;
                        Jk.head<3>() = -cl.weight * n_b;
                        Jk.tail<3>() = -cl.weight * cl.mu_b.cross(n_b);
                        step_J.emplace_back(cl.kf_id, Jk);
                    }
                    Vec3d c2 = Vec3d::Zero();
                    for (const auto& cl : f.late) {
                        const Mat3d R_k = poses[cl.kf_id].so3().matrix();
                        c2 += cl.weight * (R_k * cl.mu_b + poses[cl.kf_id].translation());
                        const Vec3d n_b = R_k.transpose() * f.n_road;
                        Vec6d Jk;
                        Jk.head<3>() = cl.weight * n_b;
                        Jk.tail<3>() = cl.weight * cl.mu_b.cross(n_b);
                        step_J.emplace_back(cl.kf_id, Jk);
                    }
                    const double r = f.n_road.dot(c2 - c1);
                    const double w_eff = f.w_step / (1.0 + (r * r) / f.delta2);
                    const size_t M = step_J.size();
                    for (size_t a = 0; a < M; ++a) {
                        const int ka = step_J[a].first;
                        const Vec6d& Ja = step_J[a].second;
                        g.segment<6>(6 * ka) += (w_eff * r) * Ja;
                        add_block(ka, ka, w_eff * (Ja * Ja.transpose()));
                        for (size_t b = a + 1; b < M; ++b) {
                            const int kb = step_J[b].first;
                            add_block(ka, kb, w_eff * (Ja * step_J[b].second.transpose()));
                        }
                    }
                }
            }

            g.segment<6>(0).setZero();

            // Deterministic sorted sparse assembly
            std::vector<std::pair<uint64_t, Mat6d>> sorted_blocks;
            sorted_blocks.reserve(H_blocks.size());
            for (const auto& kv : H_blocks) {
                sorted_blocks.push_back(kv);
            }
            std::sort(sorted_blocks.begin(), sorted_blocks.end(),
                      [](const auto& a, const auto& b) { return a.first < b.first; });

            VecXd diag_H = VecXd::Zero(6 * n);
            std::vector<Eigen::Triplet<double>> base_triplets;
            base_triplets.reserve(sorted_blocks.size() * 36);
            for (const auto& [key, M] : sorted_blocks) {
                const int r_kf = static_cast<int>(key >> 32);
                const int c_kf = static_cast<int>(key & 0xffffffffu);
                if (r_kf == c_kf) {
                    for (int rr = 0; rr < 6; ++rr) {
                        const int row = 6 * r_kf + rr;
                        diag_H(row) = M(rr, rr);
                        for (int cc = rr; cc < 6; ++cc) {
                            const double val = M(rr, cc);
                            if (val != 0.0) {
                                base_triplets.emplace_back(row, 6 * c_kf + cc, val);
                            }
                        }
                    }
                } else {
                    for (int rr = 0; rr < 6; ++rr) {
                        for (int cc = 0; cc < 6; ++cc) {
                            const double val = M(rr, cc);
                            if (val != 0.0) {
                                base_triplets.emplace_back(6 * r_kf + rr, 6 * c_kf + cc, val);
                            }
                        }
                    }
                }
            }

            bool accepted = false;
            double step_norm = 0.0;
            double prev_cost = cur_cost;
            for (int retry = 0; retry < 4; ++retry) {
                std::vector<Eigen::Triplet<double>> triplets = base_triplets;
                triplets.reserve(base_triplets.size() + 6 * n);
                for (int d = 0; d < 6 * n; ++d) {
                    triplets.emplace_back(d, d, lambda * std::max(diag_H(d), 1e-3));
                }
                Eigen::SparseMatrix<double> H(6 * n, 6 * n);
                H.setFromTriplets(triplets.begin(), triplets.end());

                Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Upper> solver;
                solver.compute(H);
                if (solver.info() != Eigen::Success) {
                    lambda = std::min(1e6, lambda * 10.0);
                    continue;
                }
                const VecXd dx = solver.solve(-g);
                if (solver.info() != Eigen::Success || !dx.allFinite()) {
                    lambda = std::min(1e6, lambda * 10.0);
                    continue;
                }

                std::vector<SE3> trial_poses = poses;
                for (int k = 1; k < n; ++k) {
                    const Vec3d dt = dx.segment<3>(6 * k);
                    const Vec3d dth = dx.segment<3>(6 * k + 3);
                    const SO3 R_k = poses[k].so3();
                    trial_poses[k] = SE3(R_k * SO3::exp(dth), poses[k].translation() + R_k * dt);
                }

                double trial_rms = 0.0, trial_edge = 0.0, trial_grav = 0.0, trial_plane = 0.0;
                const double trial_cost = eval_cost(trial_poses, trial_rms, &trial_edge, &trial_grav, &trial_plane);
                if (std::isfinite(trial_cost) && trial_cost < cur_cost) {
                    poses = std::move(trial_poses);
                    cur_cost = trial_cost;
                    cur_rms = trial_rms;
                    cur_edge = trial_edge;
                    cur_grav = trial_grav;
                    cur_plane = trial_plane;
                    step_norm = dx.norm();
                    lambda = std::max(1e-6, lambda * 0.3);
                    accepted = true;
                    break;
                }
                lambda = std::min(1e6, lambda * 5.0);
            }

            iters_done++;
            if (!accepted) {
                stop_reason = "rejected";
                break;
            }
            const double rel_tol = (p_idx >= 5) ? 1e-6 : ((p_idx <= 3) ? 2e-6 : 2e-5);
            if (step_norm < 1e-4) {
                stop_reason = "step_norm";
                break;
            }
            if ((prev_cost - cur_cost) <= rel_tol * std::max(1.0, prev_cost)) {
                stop_reason = "rel_tol";
                break;
            }
        }

        const double pass_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_pass).count();
        LOG(INFO) << "RefineMapWithPlanarBA pass " << p_idx << ": voxels=" << voxels.size()
                  << " vert=" << vert_voxels << " horiz=" << horiz_voxels
                  << " stage1=" << stage1_cnt << " macro=" << macro_planes
                  << " cost " << init_cost << "->" << cur_cost
                  << " (edge " << init_edge << "->" << cur_edge
                  << " grav " << init_grav << "->" << cur_grav
                  << " plane " << init_plane << "->" << cur_plane << ")"
                  << " plane_rms=" << init_rms << "->" << cur_rms
                  << "cm iters=" << iters_done << " stop=" << stop_reason << " elapsed=" << pass_s << "s";
        if (!road_steps.empty()) {
            double max_z_dz_cm = 0.0;
            if (pass4_poses.size() == static_cast<size_t>(n)) {
                for (int k = 0; k < n; ++k) {
                    max_z_dz_cm = std::max(max_z_dz_cm,
                                           std::abs(poses[k].translation().z() - pass4_poses[k].translation().z()) * 100.0);
                }
            }
            LOG(INFO) << "RefineMapWithPlanarBA pass " << p_idx << " TwoPassRoadStep: factors=" << road_steps.size()
                      << " step_rms=" << init_step_rms << "->" << eval_step_rms_cm(poses)
                      << "cm max_z_dz=" << max_z_dz_cm << "cm";
        }
        if (!macro_infos.empty() && (p_idx == 0 || p_idx == 2 || p_idx == 3)) {
            std::sort(macro_infos.begin(), macro_infos.end(), [](const MacroInfo& a, const MacroInfo& b) {
                if (a.nvox != b.nvox) return a.nvox > b.nvox;
                return a.nkfs > b.nkfs;
            });
            std::ostringstream moss;
            moss << "RefineMapWithPlanarBA pass " << p_idx << " top_macros:";
            const size_t lim = std::min<size_t>(6, macro_infos.size());
            for (size_t mi = 0; mi < lim; ++mi) {
                const auto& m = macro_infos[mi];
                moss << " " << m.nvox << "/" << m.nkfs << "/" << m.ang_deg << "/" << m.thick_cm << "/" << m.span_m
                     << "@(" << m.cx << "," << m.cy << ")";
            }
            LOG(INFO) << moss.str();
        }
        if (p_idx == 3) {
            carried_macros.clear();
            for (const auto& v : voxels) {
                if (v.is_large_macro) {
                    PlanarVoxel cv = v;
                    Mat3d pCov;
                    compute_voxel_cov(cv, poses, cv.macro_c, pCov);
                    Eigen::SelfAdjointEigenSolver<Mat3d> peig(pCov);
                    if (peig.info() == Eigen::Success && peig.eigenvalues()(0) >= 0.0) {
                        cv.macro_n = peig.eigenvectors().col(0);
                        carried_macros.push_back(std::move(cv));
                    }
                }
            }
        }
        if (p_idx == 4) {
            pass4_poses = poses;
            if (n >= 500) {
                log_road_z(pass4_poses, "Pass1vsPass2RoadZ_preZ_r12", 12.0f);
            }
        }
        if (p_idx == 3 || p_idx == 4 || p_idx == 5) {
            std::vector<size_t> m_idxs;
            for (size_t vi = 0; vi < voxels.size(); ++vi) {
                if (voxels[vi].macro_nvox > 0) {
                    m_idxs.push_back(vi);
                }
            }
            std::sort(m_idxs.begin(), m_idxs.end(), [&](size_t a, size_t b) {
                if (voxels[a].macro_nvox != voxels[b].macro_nvox) {
                    return voxels[a].macro_nvox > voxels[b].macro_nvox;
                }
                return voxels[a].clusters.size() > voxels[b].clusters.size();
            });
            if (!m_idxs.empty()) {
                std::ostringstream poss;
                poss << "RefineMapWithPlanarBA pass " << p_idx << " post_macros:";
                const size_t lim = std::min<size_t>(6, m_idxs.size());
                for (size_t mi = 0; mi < lim; ++mi) {
                    const auto& mv = voxels[m_idxs[mi]];
                    Vec3d pc;
                    Mat3d pCov;
                    compute_voxel_cov(mv, poses, pc, pCov);
                    Eigen::SelfAdjointEigenSolver<Mat3d> peig(pCov);
                    if (peig.info() != Eigen::Success || peig.eigenvalues()(0) < 0.0) continue;
                    const Vec3d pn = peig.eigenvectors().col(0);
                    const double ang_deg = std::fmod(std::atan2(pn.y(), pn.x()) * 180.0 / M_PI + 180.0, 180.0);
                    const double thick_cm = 100.0 * std::sqrt(peig.eigenvalues()(0));
                    poss << " " << mv.macro_nvox << "/" << mv.clusters.size() << "/" << ang_deg << "/" << thick_cm
                         << "/" << mv.macro_span << "@(" << pc.x() << "," << pc.y() << ")";
                }
                LOG(INFO) << poss.str();
            }
        }
    }

    // 4. Log displacement and write refined poses back to optimizer vertices and keyframes
    double max_dp = 0.0, max_dr_deg = 0.0;
    for (int k = 0; k < n; ++k) {
        const SE3 diff = init_poses[k].inverse() * poses[k];
        max_dp = std::max(max_dp, diff.translation().norm());
        max_dr_deg = std::max(max_dr_deg, diff.so3().log().norm() * 180.0 / M_PI);
    }
    LOG(INFO) << "RefineMapWithPlanarBA total shift: max_dp=" << max_dp << "m max_dr=" << max_dr_deg << "deg";
    log_xray("post_kf", poses);

    for (auto& vert : kf_vert_) {
        const int id = vert->GetId();
        if (id >= 0 && id < n) {
            vert->SetEstimate(poses[id]);
            all_keyframes_[id]->SetOptPose(poses[id]);
        }
    }

    // 5. Read-only diagnostic: true pass-1 vs pass-2 road surface Z P50/P90 per 1m XY cell
    if (n >= 500) {
        log_road_z(poses, "Pass1vsPass2RoadZ", 25.0f);
        log_road_z(poses, "Pass1vsPass2RoadZ_r12", 12.0f);
    }
}

void LoopClosing::FinalizeOptimization() {
    std::lock_guard<std::mutex> lock(graph_mtx_);
    if (!optimizer_ || optimizer_->GetEdges().empty()) {
        return;
    }
    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);
    optimizer_->Optimize(60);
    for (auto& vert : kf_vert_) {
        const int id = vert->GetId();
        if (id >= 0 && id < static_cast<int>(all_keyframes_.size())) {
            all_keyframes_[id]->SetOptPose(vert->Estimate());
        }
    }
    auto prune_inconsistent_loops = [&]() {
        int active_loops = 0;
        for (const auto& e : edge_loops_) {
            if (e && e->Level() == 0) {
                active_loops++;
            }
        }
        if (active_loops > 3) {
            int pruned = 0;
            for (auto& e : edge_loops_) {
                if (!e || e->Level() != 0 || active_loops - pruned <= 1) {
                    continue;
                }
                const int u = e->GetVertex(0)->GetId();
                const int v = e->GetVertex(1)->GetId();
                if (u < 0 || v < 0 || u >= static_cast<int>(all_keyframes_.size()) ||
                    v >= static_cast<int>(all_keyframes_.size())) {
                    continue;
                }
                const SE3 Ti = all_keyframes_[u]->GetOptPose();
                const SE3 Tj = all_keyframes_[v]->GetOptPose();
                const SE3 err = e->GetMeasurement().inverse() * (Ti.inverse() * Tj);
                const double dt_err = err.translation().norm();
                const double dr_err_deg = err.so3().log().norm() * 180.0 / M_PI;
                if (dt_err > 2.2 || dr_err_deg > 5.0) {
                    e->SetLevel(1);
                    pruned++;
                    LOG(WARNING) << "prune inconsistent loop (" << u << "," << v << ") dt=" << dt_err
                                 << "m dr=" << dr_err_deg << "deg";
                }
            }
            if (pruned > 0) {
                optimizer_->InitializeOptimization();
                optimizer_->SetVerbose(false);
                optimizer_->Optimize(60);
                for (auto& vert : kf_vert_) {
                    const int id = vert->GetId();
                    if (id >= 0 && id < static_cast<int>(all_keyframes_.size())) {
                        all_keyframes_[id]->SetOptPose(vert->Estimate());
                    }
                }
            }
        }
    };
    prune_inconsistent_loops();
    AddSkipOdometryGICP();
    if (!edge_loops_.empty()) {
        DensifyRevisitConstraints(false);
        DensifyRevisitConstraints(true);
    }
    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);
    optimizer_->Optimize(80);
    for (auto& vert : kf_vert_) {
        const int id = vert->GetId();
        if (id >= 0 && id < static_cast<int>(all_keyframes_.size())) {
            all_keyframes_[id]->SetOptPose(vert->Estimate());
        }
    }
    prune_inconsistent_loops();
    RefineMapWithPlanarBA();
}

}  // namespace lightning
