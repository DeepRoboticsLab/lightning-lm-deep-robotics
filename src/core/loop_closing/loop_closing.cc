#include "core/loop_closing/plane_bundle.h"
//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include <chrono>
#include <cmath>
#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "utils/pointcloud_utils.h"

#include <pcl/common/transforms.h>
#include <pcl/registration/ndt.h>

#include "core/opti_algo/algo_select.h"
#include "core/robust_kernel/cauchy.h"
#include "core/types/edge_se3.h"
#include "core/types/edge_se3_height_prior.h"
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
    // A stable accumulation order avoids perturbing future loop decisions.
    // The frontend and registration retain their normal worker settings.
    config.parallel_ = false;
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
    all_keyframes_.emplace_back(kf);

    // 检测回环候选
    DetectLoopCandidates();

    if (options_.verbose_) {
        LOG(INFO) << "lc: get kf " << cur_kf_->GetID() << " candi: " << candidates_.size();
    }

    // 计算回环位姿
    ComputeLoopCandidates();

    // 位姿图优化
    PoseOptimization();

    last_kf_ = kf;
}

void LoopClosing::DetectLoopCandidates() {
    candidates_.clear();

    auto& kfs_mapping = all_keyframes_;
    Keyframe::Ptr check_first = nullptr;

    if (last_loop_kf_ && (cur_kf_->GetID() - last_loop_kf_->GetID()) <= options_.loop_kf_gap_) {
        LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetID();
        return;
    }
    if (last_attempt_kf_ && cur_kf_->GetID() - last_attempt_kf_->GetID() < options_.loop_retry_kf_gap_) {
        return;
    }

    for (auto kf : kfs_mapping) {
        if (check_first != nullptr && abs(int(kf->GetID() - check_first->GetID())) <= options_.min_id_interval_) {
            // 同条轨迹内，跳过一定的ID区间
            continue;
        }

        if (abs(int(kf->GetID() - cur_kf_->GetID())) < options_.closest_id_th_) {
            /// 在同一条轨迹中，如果间隔太近，就不考虑回环
            break;
        }

        Vec3d dt = kf->GetOptPose().translation() - cur_kf_->GetOptPose().translation();
        double t2d = dt.head<2>().norm();  // x-y distance
        double range_th = options_.max_range_;

        if (t2d < range_th) {
            LoopCandidate c(kf->GetID(), cur_kf_->GetID());
            c.Tij_ = kf->GetOptPose().inverse() * cur_kf_->GetOptPose();

            candidates_.emplace_back(c);
            check_first = kf;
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
    constexpr int submap_idx_range = 40;
    auto kf1 = all_keyframes_.at(c.idx1_), kf2 = all_keyframes_.at(c.idx2_);
    c.ndt_score_ = 0.0;

    // The graph stores IMU poses; deskewed keyframe points remain in LiDAR axes.
    // Register in the historical IMU anchor to keep every term in one frame.
    const SE3 T_w_i1 = kf1->GetOptPose();
    const SE3 T_i1_w = T_w_i1.inverse();
    const auto source_state = kf2->GetState();
    const SE3 T_i2_l2(source_state.offset_R_lidar_, source_state.offset_t_lidar_);
    CloudPtr target(new PointCloudType);
    for (int offset = -submap_idx_range; offset < submap_idx_range; offset += 4) {
        const int64_t id = static_cast<int64_t>(c.idx1_) + offset;
        if (id < 0 || id >= static_cast<int64_t>(all_keyframes_.size())) continue;
        // A historical target must never include the query or its recent path.
        if (id >= static_cast<int64_t>(c.idx2_) ||
            static_cast<int64_t>(c.idx2_) - id < options_.closest_id_th_) continue;
        const auto& kf = all_keyframes_[id];
        const auto cloud = kf->GetCloud();
        if (!cloud || cloud->empty()) continue;
        const auto state = kf->GetState();
        const SE3 T_i_l(state.offset_R_lidar_, state.offset_t_lidar_);
        const SE3 T_i1_l = T_i1_w * kf->GetOptPose() * T_i_l;
        CloudPtr transformed(new PointCloudType);
        pcl::transformPointCloud(*cloud, *transformed, T_i1_l.matrix());
        *target += *transformed;
    }
    const auto source = kf2->GetCloud();
    if (target->empty() || !source || source->empty()) return;

    Mat4f T_i1_l2 = (T_i1_w * kf2->GetOptPose() * T_i2_l2).matrix().cast<float>();
    const auto valid_rigid = [](const Mat4f& T) {
        if (!T.allFinite()) return false;
        const Mat3f R = T.block<3, 3>(0, 0);
        return (T.row(3) - Eigen::RowVector4f(0, 0, 0, 1)).norm() < 1e-4f &&
               (R.transpose() * R - Mat3f::Identity()).norm() < 1e-3f &&
               std::abs(R.determinant() - 1.0f) < 1e-3f;
    };
    if (!valid_rigid(T_i1_l2)) return;
    CloudPtr output(new PointCloudType);
    double score = 0.0;
    for (double resolution : {10.0, 5.0, 2.0, 1.0}) {
        auto rough_target = VoxelGrid(target, resolution * 0.1);
        auto rough_source = VoxelGrid(source, resolution * 0.1);
        if (rough_target->size() < 6 || rough_source->size() < 6) return;
        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        ndt.setTransformationEpsilon(0.05);
        ndt.setStepSize(0.7);
        ndt.setMaximumIterations(40);
        ndt.setResolution(resolution);
        ndt.setInputTarget(rough_target);
        ndt.setInputSource(rough_source);
        ndt.align(*output, T_i1_l2);
        const Mat4f result = ndt.getFinalTransformation();
        score = ndt.getTransformationProbability();
        if (!ndt.hasConverged() || !valid_rigid(result) || !std::isfinite(score)) {
            LOG(INFO) << "loop registration rejected at resolution " << resolution
                      << ", converged=" << ndt.hasConverged() << ", score=" << score;
            return;
        }
        T_i1_l2 = result;
    }
    const Mat4d result = T_i1_l2.cast<double>();
    Quatd q(result.block<3, 3>(0, 0));
    q.normalize();
    // NDT estimates historical-IMU <- current-LiDAR. The graph needs IMU <- IMU.
    c.Tij_ = SE3(q, Vec3d(result.block<3, 1>(0, 3))) * T_i2_l2.inverse();
    c.ndt_score_ = score;
}

void LoopClosing::PoseOptimization() {
    auto v = std::make_shared<miao::VertexSE3>();
    v->SetId(cur_kf_->GetID());
    v->SetEstimate(cur_kf_->GetOptPose());

    optimizer_->AddVertex(v);
    kf_vert_.emplace_back(v);

    /// 上一个关键帧的运动约束
    /// TODO 3D激光最好是跟前面多个帧都有关联

    for (int i = 1; i < 3; i++) {
        int id = cur_kf_->GetID() - i;
        if (id >= 0) {
            auto last_kf = all_keyframes_[id];
            auto e = std::make_shared<miao::EdgeSE3>();
            e->SetVertex(0, optimizer_->GetVertex(last_kf->GetID()));
            e->SetVertex(1, v);

            SE3 motion = last_kf->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
            e->SetMeasurement(motion);
            e->SetInformation(info_motion_);
            optimizer_->AddEdge(e);
        }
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

    // Odometry-only vertices already start at the relative-pose solution.
    if (!options_.optimize_on_every_keyframe_ && candidates_.empty()) {
        return;
    }

    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);

    std::vector<SE3> before_solve;
    before_solve.reserve(kf_vert_.size());
    for (const auto& vertex : kf_vert_) before_solve.push_back(vertex->Estimate());
    optimizer_->Optimize(20);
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
        optimizer_->Optimize(20);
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

void LoopClosing::Finalize() {
    WaitUntilIdle();
    if (options_.with_height_ || all_keyframes_.empty() ||
        finalized_geometry_keyframes_ == all_keyframes_.size()) return;
    plane_bundle::Params parameters;
    parameters.pair_information = 100.;
    parameters.rounds = 1;
    parameters.keyframe_stride = 1;
    const auto result = plane_bundle::Refine(all_keyframes_, edge_loops_, info_motion_, info_loops_, parameters);
    // Keep the live pose graph and exported keyframes in the same state.
    if (result.changed) {
        for (size_t i = 0; i < kf_vert_.size(); ++i) kf_vert_[i]->SetEstimate(all_keyframes_[i]->GetOptPose());
        if (loop_cb_) loop_cb_();
    }
    // Saving twice without new data must not apply a second geometry pass.
    finalized_geometry_keyframes_ = all_keyframes_.size();
}

}  // namespace lightning
