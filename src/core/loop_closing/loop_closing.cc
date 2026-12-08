//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include <algorithm>
#include <chrono>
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
    std::lock_guard<std::mutex> lock(graph_mtx_);
    if (kf == last_kf_) {
        return;
    }

    last_kf_ = cur_kf_;
    cur_kf_ = kf;
    all_keyframes_.emplace_back(kf);

    if (last_kf_) {
        const SE3 delta_lio = last_kf_->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
        cur_kf_->SetOptPose(last_kf_->GetOptPose() * delta_lio);
    } else {
        cur_kf_->SetOptPose(cur_kf_->GetLIOPose());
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

        LoopCandidate c(kf->GetID(), cur_kf_->GetID());
        c.Tij_ = kf->GetOptPose().inverse() * cur_kf_->GetOptPose();
        candidates_.emplace_back(c);
        selected_ids.emplace_back(kf_id);
        if (selected_ids.size() >= 3) {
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
    const int submap_idx_range = 12;
    auto kf1 = all_keyframes_.at(c.idx1_), kf2 = all_keyframes_.at(c.idx2_);

    // Build history submap in kf1's local frame using OptPose, excluding recent frames near kf2
    const int max_hist_id = static_cast<int>(kf2->GetID()) - options_.closest_id_th_;
    auto build_hist_submap = [this, max_hist_id](int given_id) -> CloudPtr {
        CloudPtr submap(new PointCloudType);
        const SE3 Tw1_inv = all_keyframes_.at(given_id)->GetOptPose().inverse();
        for (int idx = -submap_idx_range; idx <= submap_idx_range; ++idx) {
            int id = idx + given_id;
            if (id < 0 || id >= static_cast<int>(all_keyframes_.size()) || id > max_hist_id) {
                continue;
            }

            auto kf = all_keyframes_[id];
            CloudPtr cloud = kf->GetCloud();
            if (!cloud || cloud->empty()) {
                continue;
            }

            SE3 T1i = Tw1_inv * kf->GetOptPose();
            CloudPtr cloud_trans(new PointCloudType);
            pcl::transformPointCloud(*cloud, *cloud_trans, T1i.matrix());
            *submap += *cloud_trans;
        }
        return submap;
    };

    auto submap_kf1 = build_hist_submap(kf1->GetID());
    CloudPtr submap_kf2(new PointCloudType);
    {
        const SE3 Tw2_inv = kf2->GetOptPose().inverse();
        const int id2 = static_cast<int>(kf2->GetID());
        for (int id = std::max(0, id2 - 4); id <= id2; ++id) {
            auto kf = all_keyframes_[id];
            CloudPtr cloud = kf->GetCloud();
            if (!cloud || cloud->empty()) {
                continue;
            }
            SE3 T2i = Tw2_inv * kf->GetOptPose();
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

    /// Coarse-to-fine NDT in kf1 local frame
    CloudPtr output(new PointCloudType);
    std::vector<double> res{10.0, 5.0, 2.0, 1.0};
    for (double r : res) {
        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        ndt.setTransformationEpsilon(0.05);
        ndt.setStepSize(0.8);
        ndt.setMaximumIterations(40);
        ndt.setResolution(r);

        const float voxel = std::min(static_cast<float>(r * 0.2), 0.8f);
        CloudPtr rough_map1 = VoxelGrid(submap_kf1, voxel);
        CloudPtr rough_map2 = VoxelGrid(submap_kf2, voxel);
        if (rough_map1->size() < 20 || rough_map2->size() < 20) {
            c.ndt_score_ = 0;
            return;
        }
        ndt.setInputTarget(rough_map1);
        ndt.setInputSource(rough_map2);
        ndt.align(*output, T12);
        T12 = ndt.getFinalTransformation();
        c.ndt_score_ = ndt.getTransformationProbability();
    }

    if (c.ndt_score_ <= options_.ndt_score_th_) {
        return;
    }

    // Fine 6-DoF refinement with GICP
    CloudPtr fine_tgt = VoxelGrid(submap_kf1, 0.25f);
    CloudPtr fine_src = VoxelGrid(submap_kf2, 0.25f);
    if (fine_tgt->size() >= 30 && fine_src->size() >= 30) {
        pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
        gicp.setMaxCorrespondenceDistance(options_.gicp_max_corr_dist_);
        gicp.setMaximumIterations(40);
        gicp.setTransformationEpsilon(1e-4);
        gicp.setEuclideanFitnessEpsilon(1e-4);
        gicp.setInputTarget(fine_tgt);
        gicp.setInputSource(fine_src);

        CloudPtr gicp_out(new PointCloudType);
        gicp.align(*gicp_out, T12);
        if (gicp.hasConverged()) {
            T12 = gicp.getFinalTransformation();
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

    SE3 corr = T12_init_se3.inverse() * T12_final;
    const double corr_t = corr.translation().norm();
    const double corr_r = corr.so3().log().norm() * 180.0 / M_PI;
    if (corr_t > options_.loop_max_corr_trans_ || corr_r > options_.loop_max_corr_rot_deg_) {
        LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_ << ") excessive correction d_rel=" << d_rel
                  << " corr_t=" << corr_t << " corr_r=" << corr_r;
        c.ndt_score_ = 0;
        return;
    }

    // Geometric support check: overlap ratio & inlier RMSE
    double overlap = 0.0;
    double rmse = 0.0;
    if (fine_tgt->size() >= 30 && fine_src->size() >= 30) {
        CloudPtr aligned_src(new PointCloudType);
        pcl::transformPointCloud(*fine_src, *aligned_src, T12_final.matrix());
        pcl::KdTreeFLANN<PointType> kdtree;
        kdtree.setInputCloud(fine_tgt);

        std::vector<int> nn_idx(1);
        std::vector<float> nn_sq_dist(1);
        const double max_d2 = 0.50 * 0.50;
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
        if (overlap < options_.loop_min_overlap_ || rmse > options_.loop_max_rmse_) {
            LOG(INFO) << "reject loop (" << c.idx1_ << "," << c.idx2_ << ") overlap=" << overlap << " rmse=" << rmse;
            c.ndt_score_ = 0;
            return;
        }
    }

    LOG(INFO) << "accept loop (" << c.idx1_ << "," << c.idx2_ << ") ndt=" << c.ndt_score_ << " d_rel=" << d_rel
              << " corr_t=" << corr_t << " corr_r=" << corr_r << " ov=" << overlap << " rmse=" << rmse;
    c.Tij_ = T12_final;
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

    /// 相邻关键帧运动约束 (单链 id-1 -> id)
    if (cur_kf_->GetID() > 0) {
        int id = cur_kf_->GetID() - 1;
        auto last_kf = all_keyframes_[id];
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

    /// 回环的约束
    for (auto& c : candidates_) {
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
    }

    if (optimizer_->GetEdges().empty()) {
        return;
    }

    // Skip open-chain optimization before any loops exist; OptPose is already propagated cleanly.
    if (edge_loops_.empty() && candidates_.empty()) {
        all_keyframes_[v->GetId()]->SetOptPose(v->Estimate());
        return;
    }

    // Odometry-only vertices already start at the relative-pose solution.
    if (!options_.optimize_on_every_keyframe_ && candidates_.empty()) {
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

void LoopClosing::FinalizeOptimization() {
    std::lock_guard<std::mutex> lock(graph_mtx_);
    if (!optimizer_ || edge_loops_.empty() || optimizer_->GetEdges().empty()) {
        return;
    }
    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);
    optimizer_->Optimize(40);
    for (auto& vert : kf_vert_) {
        all_keyframes_[vert->GetId()]->SetOptPose(vert->Estimate());
    }
}

}  // namespace lightning
