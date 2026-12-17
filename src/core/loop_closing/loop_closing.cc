//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "utils/cpu_affinity.h"
#include "utils/pointcloud_utils.h"
#ifdef _OPENMP
#include <omp.h>
#endif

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
        const auto raw_yaml = YAML::LoadFile(yaml_path);

        options_.loop_kf_gap_ = yaml.GetValue<int>("loop_closing", "loop_kf_gap");
        options_.loop_retry_kf_gap_ = raw_yaml["loop_closing"]["loop_retry_kf_gap"].as<int>(5);
        if (options_.loop_retry_kf_gap_ < 1) throw std::invalid_argument("loop_retry_kf_gap must be positive");
        options_.min_id_interval_ = yaml.GetValue<int>("loop_closing", "min_id_interval");
        options_.closest_id_th_ = yaml.GetValue<int>("loop_closing", "closest_id_th");
        options_.max_range_ = yaml.GetValue<double>("loop_closing", "max_range");
        options_.ndt_score_th_ = yaml.GetValue<double>("loop_closing", "ndt_score_th");
        options_.with_height_ = yaml.GetValue<bool>("loop_closing", "with_height");
        options_.optimize_on_every_keyframe_ =
            raw_yaml["loop_closing"]["optimize_on_every_keyframe"].as<bool>(true);
    }

    if (options_.online_mode_) {
        LOG(INFO) << "loop closing module is running in online mode";
        kf_thread_.SetProcFunc([this](Keyframe::Ptr kf) {
            static std::once_flag prio_flag;
            std::call_once(prio_flag, []() {
                LowerCurrentThreadPriority();
#ifdef _OPENMP
                if (AvailableCpuCount() <= 1) {
                    omp_set_num_threads(1);
                }
#endif
            });
            HandleKF(kf);
        });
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
    std::lock_guard<std::mutex> lock(graph_mutex_);
    if (kf == last_kf_) {
        return;
    }

    cur_kf_ = kf;
    if (all_keyframes_.empty()) {
        cumulative_path_len_.push_back(0.0);
    } else {
        const double step = (kf->GetLIOPose().translation() - all_keyframes_.back()->GetLIOPose().translation()).norm();
        cumulative_path_len_.push_back(cumulative_path_len_.back() + step);
    }
    all_keyframes_.emplace_back(kf);

    const bool backpressure = ShouldYieldForBackpressure();
    if (backpressure) {
        deferred_loop_check_ = true;
        candidates_.clear();
        PoseOptimization(true);
    } else {
        const Keyframe::Ptr prev_attempt_kf = last_attempt_kf_;
        // 检测回环候选
        DetectLoopCandidates();

        if (options_.verbose_) {
            LOG(INFO) << "lc: get kf " << cur_kf_->GetID() << " candi: " << candidates_.size();
        }

        // 计算回环位姿
        ComputeLoopCandidates();
        if (deferred_loop_check_) {
            last_attempt_kf_ = prev_attempt_kf;
        }

        // 位姿图优化
        PoseOptimization(false);
    }

    last_kf_ = kf;
}

void LoopClosing::DetectLoopCandidates() {
    candidates_.clear();
    const bool force_retry = deferred_loop_check_;
    deferred_loop_check_ = false;

    auto& kfs_mapping = all_keyframes_;

    if (last_loop_kf_ && (cur_kf_->GetID() - last_loop_kf_->GetID()) <= static_cast<uint64_t>(options_.loop_kf_gap_)) {
        LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetID();
        return;
    }
    if (!force_retry && last_attempt_kf_ &&
        cur_kf_->GetID() - last_attempt_kf_->GetID() < static_cast<uint64_t>(options_.loop_retry_kf_gap_)) {
        return;
    }

    // Collect all spatially close historical keyframes, then greedily select the
    // nearest 3D representative per temporal cluster (separated by min_id_interval_)
    // so multi-story revisits prefer the matching Z-level rather than a wrong-floor XY neighbor.
    struct NearbyKF {
        Keyframe::Ptr kf;
        double dist2d = 0.0;
        double dist3d = 0.0;
        double z = 0.0;
    };
    std::vector<NearbyKF> nearby;
    const double range_th = options_.max_range_;
    const Vec3d cur_opt_t = cur_kf_->GetOptPose().translation();

    const double cur_path_len = cumulative_path_len_.at(cur_kf_->GetID());
    for (const auto& kf : kfs_mapping) {
        if (abs(int(kf->GetID() - cur_kf_->GetID())) < options_.closest_id_th_) {
            break;
        }
        const Vec3d dt = kf->GetOptPose().translation() - cur_opt_t;
        const double t2d = dt.head<2>().norm();
        if (t2d >= range_th) {
            continue;
        }
        // Reject non-loop straight-path neighbors whose chord distance is nearly equal to
        // the traversed arc length between them (not a genuine geometric revisit).
        const double arc_len = std::max(0.0, cur_path_len - cumulative_path_len_.at(kf->GetID()));
        if (arc_len > 15.0 && dt.norm() > 0.6 * arc_len) {
            continue;
        }
        nearby.push_back({kf, t2d, dt.norm(), kf->GetOptPose().translation().z()});
    }

    std::sort(nearby.begin(), nearby.end(), [](const NearbyKF& a, const NearbyKF& b) { return a.dist3d < b.dist3d; });

    const size_t max_candidates = (options_.online_mode_ && AvailableCpuCount() <= 1) ? 1 : (options_.online_mode_ ? 2 : 3);
    std::vector<uint64_t> selected_ids;
    std::vector<double> selected_zs;
    for (const auto& item : nearby) {
        bool too_close_id = false;
        for (size_t i = 0; i < selected_ids.size(); ++i) {
            if (abs(int(item.kf->GetID()) - int(selected_ids[i])) <= options_.min_id_interval_ &&
                std::abs(item.z - selected_zs[i]) <= 1.0) {
                too_close_id = true;
                break;
            }
        }
        if (too_close_id) {
            continue;
        }
        LoopCandidate c(item.kf->GetID(), cur_kf_->GetID());
        c.Tij_ = item.kf->GetOptPose().inverse() * cur_kf_->GetOptPose();
        candidates_.emplace_back(c);
        selected_ids.push_back(item.kf->GetID());
        selected_zs.push_back(item.z);
        if (candidates_.size() >= max_candidates) {
            break;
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
    if (candidates_.empty()) {
        return;
    }

    std::vector<LoopCandidate> succ_candidates;
    for (auto& lc : candidates_) {
        if (ShouldYieldForBackpressure()) {
            deferred_loop_check_ = true;
            break;
        }
        ComputeForCandidate(lc);
        if (!lc.valid_ && ShouldYieldForBackpressure()) {
            deferred_loop_check_ = true;
            break;
        }
        LOG(INFO) << "candi " << lc.idx1_ << ", " << lc.idx2_ << " s: " << lc.ndt_score_
                  << " overlap: " << lc.overlap_ratio_ << " rmse: " << lc.inlier_rmse_ << " valid: " << lc.valid_;
        if (lc.valid_ && lc.ndt_score_ > options_.ndt_score_th_) {
            succ_candidates.emplace_back(lc);
            // In online mode (especially single-core), stop after 1 accepted loop to bound CPU lag.
            if (options_.online_mode_) {
                break;
            }
        }
    }

    if (options_.verbose_) {
        LOG(INFO) << "success: " << succ_candidates.size() << "/" << candidates_.size();
    }

    candidates_.swap(succ_candidates);
}

void LoopClosing::ComputeForCandidate(lightning::LoopCandidate& c) {
    LOG(INFO) << "aligning " << c.idx1_ << " with " << c.idx2_;
    c.valid_ = false;
    c.ndt_score_ = 0.0;
    c.overlap_ratio_ = 0.0;
    c.inlier_rmse_ = 0.0;

    auto kf1 = all_keyframes_.at(c.idx1_);
    auto kf2 = all_keyframes_.at(c.idx2_);

    // Build tight, low-drift local submaps in each keyframe's own local frame.
    // Using local relative LIO transforms avoids accumulating 100m+ world-frame drift
    // inside the target submap and provides richer 3D/ground geometry on the source side.
    auto build_local_submap = [this](int center_id, int back_range, int fwd_range, int step) -> CloudPtr {
        CloudPtr submap(new PointCloudType);
        const SE3 T_center_inv = all_keyframes_.at(center_id)->GetLIOPose().inverse();
        for (int delta = -back_range; delta <= fwd_range; delta += step) {
            const int id = center_id + delta;
            if (id < 0 || id >= static_cast<int>(all_keyframes_.size())) {
                continue;
            }
            auto kf = all_keyframes_[id];
            CloudPtr cloud = kf->GetCloud();
            if (!cloud || cloud->empty()) {
                continue;
            }
            const SE3 T_rel = T_center_inv * kf->GetLIOPose();
            CloudPtr cloud_trans(new PointCloudType);
            pcl::transformPointCloud(*cloud, *cloud_trans, T_rel.matrix());
            *submap += *cloud_trans;
        }
        return submap;
    };

    auto submap_kf1 = build_local_submap(static_cast<int>(kf1->GetID()), 20, 20, 2);
    auto submap_kf2 = build_local_submap(static_cast<int>(kf2->GetID()), 2, 0, 1);

    if (submap_kf1->empty() || submap_kf2->empty()) {
        return;
    }

    // Initialize registration from current optimized relative pose (not drifted raw LIO pose).
    const SE3 T12_init = kf1->GetOptPose().inverse() * kf2->GetOptPose();
    Mat4f T12_est = T12_init.matrix().cast<float>();

    /// Stage 1: Coarse-to-fine NDT (scale coarsest voxel to initial 3D drift so large XY/Z offsets stay in basin)
    CloudPtr output(new PointCloudType);
    std::vector<double> res;
    const double init_t_norm = T12_init.translation().norm();
    const double init_dz = std::abs(T12_init.translation().z());
    if (init_t_norm > 8.0 || init_dz > 4.0) {
        res = {12.0, 6.0, 3.0, 1.0};
    } else if (init_t_norm > 3.5 || init_dz > 1.5) {
        res = {10.0, 5.0, 2.0, 1.0};
    } else {
        res = {5.0, 2.0, 1.0};
    }

    bool ndt_converged = false;
    for (double r : res) {
        if (ShouldYieldForBackpressure()) {
            deferred_loop_check_ = true;
            return;
        }
        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        ndt.setTransformationEpsilon(0.02);
        ndt.setStepSize(0.5);
        ndt.setMaximumIterations(40);
        ndt.setResolution(static_cast<float>(r));

        CloudPtr rough_map1 = VoxelGrid(submap_kf1, static_cast<float>(r * 0.1));
        CloudPtr rough_map2 = VoxelGrid(submap_kf2, static_cast<float>(r * 0.1));
        if (rough_map1->size() < 30 || rough_map2->size() < 20) {
            return;
        }
        ndt.setInputTarget(rough_map1);
        ndt.setInputSource(rough_map2);

        ndt.align(*output, T12_est);
        const Mat4f T_cur = ndt.getFinalTransformation();
        if (!T_cur.allFinite()) {
            return;
        }
        T12_est = T_cur;
        ndt_converged = ndt.hasConverged();
        c.ndt_score_ = ndt.getTransformationProbability();
    }

    if (!ndt_converged || !std::isfinite(c.ndt_score_) || c.ndt_score_ <= options_.ndt_score_th_) {
        return;
    }
    if (ShouldYieldForBackpressure()) {
        deferred_loop_check_ = true;
        return;
    }

    /// Stage 2: Fine GICP (plane-to-plane) refinement to lock Z ground plane and walls cleanly
    CloudPtr fine_tgt = VoxelGrid(submap_kf1, 0.25f);
    CloudPtr fine_src = VoxelGrid(submap_kf2, 0.25f);
    if (fine_tgt->size() < 50 || fine_src->size() < 30) {
        return;
    }

    pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
    gicp.setMaxCorrespondenceDistance(1.2);
    gicp.setMaximumIterations(30);
    gicp.setTransformationEpsilon(1e-4);
    gicp.setEuclideanFitnessEpsilon(1e-4);
    gicp.setInputTarget(fine_tgt);
    gicp.setInputSource(fine_src);

    CloudPtr icp_out(new PointCloudType);
    gicp.align(*icp_out, T12_est);
    if (!gicp.hasConverged() || !gicp.getFinalTransformation().allFinite()) {
        return;
    }
    if (ShouldYieldForBackpressure()) {
        deferred_loop_check_ = true;
        return;
    }

    Mat4d T = gicp.getFinalTransformation().cast<double>();
    Quatd q(T.block<3, 3>(0, 0));
    if (!q.coeffs().allFinite() || q.norm() < 1e-6) {
        return;
    }
    q.normalize();
    Vec3d t = T.block<3, 1>(0, 3);
    if (!t.allFinite()) {
        return;
    }
    const SE3 T12_final(q, t);

    /// Stage 3: Geometric overlap & physical drift sanity verification
    CloudPtr eval_tgt = VoxelGrid(submap_kf1, 0.35f);
    CloudPtr eval_src = VoxelGrid(submap_kf2, 0.35f);
    if (eval_tgt->size() < 50 || eval_src->size() < 30) {
        return;
    }

    CloudPtr eval_src_aligned(new PointCloudType);
    pcl::transformPointCloud(*eval_src, *eval_src_aligned, T12_final.matrix());

    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(eval_tgt);
    std::vector<int> nn_idx(1);
    std::vector<float> nn_sqdist(1);

    constexpr float kInlierDistSq = 0.6f * 0.6f;
    size_t inliers = 0;
    double sq_err_sum = 0.0;
    for (const auto& pt : eval_src_aligned->points) {
        if (kdtree.nearestKSearch(pt, 1, nn_idx, nn_sqdist) > 0 && nn_sqdist[0] <= kInlierDistSq) {
            ++inliers;
            sq_err_sum += static_cast<double>(nn_sqdist[0]);
        }
    }

    c.overlap_ratio_ = static_cast<double>(inliers) / static_cast<double>(eval_src_aligned->size());
    c.inlier_rmse_ = inliers > 0 ? std::sqrt(sq_err_sum / static_cast<double>(inliers)) : 1e9;

    const SE3 delta = T12_init.inverse() * T12_final;
    const double path_len = std::max(0.0, cumulative_path_len_.at(c.idx2_) - cumulative_path_len_.at(c.idx1_));
    const double max_allowed_trans_corr = std::max(6.0, 0.05 * path_len);
    const double rot_corr_deg = delta.so3().log().norm() * 180.0 / M_PI;
    const double aligned_origin_dist = T12_final.translation().norm();

    if (delta.translation().norm() > max_allowed_trans_corr || rot_corr_deg > 20.0 ||
        aligned_origin_dist > options_.max_aligned_origin_dist_) {
        LOG(INFO) << "reject loop " << c.idx1_ << "->" << c.idx2_
                  << " implausible geometry: corr=" << delta.translation().norm() << "m (max "
                  << max_allowed_trans_corr << "m), rot=" << rot_corr_deg
                  << "deg, aligned_sep=" << aligned_origin_dist << "m";
        return;
    }

    if (c.overlap_ratio_ < options_.min_overlap_ratio_ || c.inlier_rmse_ > options_.max_inlier_rmse_) {
        return;
    }

    c.Tij_ = T12_final;
    c.valid_ = true;
}

void LoopClosing::PoseOptimization(bool skip_periodic_opt) {
    auto v = std::make_shared<miao::VertexSE3>();
    v->SetId(cur_kf_->GetID());
    v->SetEstimate(cur_kf_->GetOptPose());

    optimizer_->AddVertex(v);
    kf_vert_.emplace_back(v);

    // Anchor vertex 0 via a tight unary prior to eliminate the 6-DoF gauge nullspace
    // without calling SetFixed() (which is unsupported in Miao incremental mode).
    if (cur_kf_->GetID() == 0) {
        auto prior = std::make_shared<miao::EdgeSE3Prior>();
        prior->SetVertex(0, v);
        prior->SetMeasurement(cur_kf_->GetLIOPose());
        prior->SetInformation(Mat6d::Identity() * 1e6);
        optimizer_->AddEdge(prior);
    }

    /// Consecutive LIO odometry factor (clean Markov chain id-1 -> id)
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
        /// 高度约束
        auto e = std::make_shared<miao::EdgeHeightPrior>();
        e->SetVertex(0, v);
        e->SetMeasurement(0);
        e->SetInformation(Mat1d::Identity() * 1.0 / (options_.height_noise_ * options_.height_noise_));
        optimizer_->AddEdge(e);
    }

    /// Loop closure edges (with redescending Cauchy kernel calibrated for 6-DoF residuals)
    int added_loops = 0;
    for (auto& c : candidates_) {
        const auto pair_key = std::make_pair(std::min(c.idx1_, c.idx2_), std::max(c.idx1_, c.idx2_));
        if (added_loop_pairs_.count(pair_key)) {
            continue;
        }
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(c.idx1_));
        e->SetVertex(1, optimizer_->GetVertex(c.idx2_));
        e->SetMeasurement(c.Tij_);
        e->SetInformation(info_loops_);

        auto rk = std::make_shared<miao::RobustKernelCauchy>();
        rk->SetDelta(options_.rk_loop_th_);
        e->SetRobustKernel(rk);

        optimizer_->AddEdge(e);
        edge_loops_.emplace_back(e);
        added_loop_pairs_.insert(pair_key);
        ++added_loops;
    }

    if (optimizer_->GetEdges().empty()) {
        return;
    }

    // Only solve when a new loop edge was added, or if per-KF optimization is requested
    // and at least one loop already exists in the graph.
    if (added_loops == 0 && (!options_.optimize_on_every_keyframe_ || edge_loops_.empty())) {
        return;
    }
    if (added_loops == 0) {
        if (skip_periodic_opt || ShouldYieldForBackpressure()) {
            deferred_loop_check_ = true;
            return;
        }
        if (options_.online_mode_ && (++periodic_opt_counter_ % 5) != 0) {
            return;
        }
    }

    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);

    std::vector<SE3> before_solve;
    before_solve.reserve(kf_vert_.size());
    for (const auto& vertex : kf_vert_) before_solve.push_back(vertex->Estimate());

    if (added_loops > 0) {
        // Two-stage Graduated Non-Convexity (GNC) on Cauchy scale:
        // Stage 1 uses a wider scale so genuine multi-meter drifts pull closed cleanly
        // without stalling in Cauchy's flat tail; Stage 2 tightens to rk_loop_th_ (3.5)
        // so any contradictory false loop redescends and fails the chi2 gate.
        for (auto& e : edge_loops_) {
            if (e->Level() == 0 && e->GetRobustKernel()) {
                e->GetRobustKernel()->SetDelta(10.0);
            }
        }
        optimizer_->Optimize(20);
        for (auto& e : edge_loops_) {
            if (e->Level() == 0 && e->GetRobustKernel()) {
                e->GetRobustKernel()->SetDelta(options_.rk_loop_th_);
            }
        }
        optimizer_->Optimize(35);
    } else {
        optimizer_->Optimize(20);
    }

    /// Outlier check using 6-DoF chi-squared gate; retain Cauchy kernel on surviving edges
    int cnt_outliers = 0;
    bool rejected = false;
    for (auto& e : edge_loops_) {
        if (e->Level() != 0) {
            ++cnt_outliers;
            continue;
        }

        const double chi2 = e->Chi2();
        if (!std::isfinite(chi2) || chi2 > options_.loop_outlier_chi2_th_) {
            LOG(INFO) << "reject loop outlier edge " << e->GetVertex(0)->GetId() << "->" << e->GetVertex(1)->GetId()
                      << " chi2=" << chi2 << " > " << options_.loop_outlier_chi2_th_;
            e->SetLevel(1);
            rejected = true;
            cnt_outliers++;
        }
    }

    // Publish/export a solution that no longer contains rejected constraints.
    if (rejected) {
        for (size_t i = 0; i < kf_vert_.size(); ++i) kf_vert_[i]->SetEstimate(before_solve[i]);
        optimizer_->InitializeOptimization();
        optimizer_->Optimize(50);
    }

    for (const auto& e : edge_loops_) {
        if (e->Level() == 0 && static_cast<uint64_t>(e->GetVertex(1)->GetId()) == cur_kf_->GetID()) {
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
}

void LoopClosing::Finalize() {
    WaitUntilIdle();
    // In online mode new keyframes can still arrive on the worker thread while a
    // save request runs on another thread; never touch the graph concurrently.
    std::lock_guard<std::mutex> lock(graph_mutex_);
    if (!optimizer_ || kf_vert_.empty() || edge_loops_.empty()) {
        return;
    }

    bool has_active_loop = false;
    for (const auto& e : edge_loops_) {
        if (e->Level() == 0) {
            has_active_loop = true;
            break;
        }
    }
    if (!has_active_loop) {
        return;
    }

    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);
    optimizer_->Optimize(60);

    for (auto& vert : kf_vert_) {
        all_keyframes_[vert->GetId()]->SetOptPose(vert->Estimate());
    }
    LOG(INFO) << "loop closing final global refinement complete, active loops checked across "
              << kf_vert_.size() << " keyframes";
}

}  // namespace lightning
