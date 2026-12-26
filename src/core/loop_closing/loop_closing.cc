//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <utility>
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
namespace {

// Analytic derivatives of EdgeSE3::ComputeError for the exact VertexSE3
// perturbation (t + delta_t, R Exp(delta_theta)). Do not substitute an SE(3)
// logarithm here: the graph residual uses quaternion imaginary components.
class PoseGraphEdge final : public miao::EdgeSE3 {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    void LinearizeOplus() override {
        const auto* first = VertexXn<0>();
        const auto* second = VertexXn<1>();
        const SE3 from = first->Estimate();
        const SE3 relative = from.inverse() * second->Estimate();
        const Mat3d z_inv = measurement_.so3().matrix().transpose();
        const Mat3d a = z_inv * from.so3().matrix().transpose();
        const SO3 rotation_error = measurement_.so3().inverse() * relative.so3();
        const auto& q = rotation_error.unit_quaternion();
        const Mat3d w = q.w() * Mat3d::Identity();
        const Mat3d v = SO3::hat(q.vec());
        auto& Ji = jacobian_oplus_xi_;
        auto& Jj = jacobian_oplus_xj_;
        Ji.setZero();
        Jj.setZero();
        if (!first->Fixed()) {
            Ji.block<3, 3>(0, 0) = -a;
            Ji.block<3, 3>(0, 3) = z_inv * SO3::hat(relative.translation());
            Ji.block<3, 3>(3, 3) = -0.5 * (w - v) * z_inv;
        }
        if (!second->Fixed()) {
            Jj.block<3, 3>(0, 0) = a;
            Jj.block<3, 3>(3, 3) = 0.5 * (w + v);
        }
    }
};

}  // namespace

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
    // The graph is sparse. Accumulate edge blocks in their sorted order so
    // that scheduling cannot change a near-threshold loop decision.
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
    // In online mode this frame may have been queued while the previous
    // optimization was running. Propagate the latest correction serially.
    if (last_kf_) {
        const SE3 step = last_kf_->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
        cur_kf_->SetOptPose(last_kf_->GetOptPose() * step);
    }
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

    if (last_loop_kf_ && (cur_kf_->GetID() - last_loop_kf_->GetID()) <= options_.loop_kf_gap_) {
        LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetID();
        return;
    }
    if (last_attempt_kf_ && cur_kf_->GetID() - last_attempt_kf_->GetID() < options_.loop_retry_kf_gap_) {
        return;
    }

    const uint64_t now = cur_kf_->GetID();
    const uint64_t min_age = std::max(1, options_.closest_id_th_);
    const uint64_t separation = std::max(0, options_.min_id_interval_);
    const SE3 query = cur_kf_->GetOptPose();
    std::vector<std::pair<double, uint64_t>> nearby;
    for (const auto& kf : all_keyframes_) {
        const uint64_t id = kf->GetID();
        if (id >= now || now - id < min_age) break;
        const double distance = (kf->GetOptPose().translation() - query.translation()).norm();
        if (distance < options_.max_range_) nearby.emplace_back(distance, id);
    }

    // Match the two nearest distinct history neighbourhoods at most.
    // The keyframe ID provides deterministic tie breaking.
    std::sort(nearby.begin(), nearby.end());
    for (const auto& entry : nearby) {
        const uint64_t id = entry.second;
        if (!candidates_.empty()) {
            const uint64_t previous = candidates_.front().idx1_;
            if (std::max(id, previous) - std::min(id, previous) <= separation) continue;
        }
        candidates_.emplace_back(id, now);
        candidates_.back().Tij_ = all_keyframes_.at(id)->GetOptPose().inverse() * query;
        if (candidates_.size() == 2) break;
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
        // An unusable registration has zero score regardless of the
        // configured threshold. Never enqueue it as a valid measurement.
        if (lc.ndt_score_ > 0.0 && lc.ndt_score_ > options_.ndt_score_th_) {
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
    const auto start = std::chrono::steady_clock::now();
    c.ndt_score_ = 0.0;
    const auto anchor = all_keyframes_.at(c.idx1_);
    const auto query = all_keyframes_.at(c.idx2_);
    const auto extrinsic = [](const Keyframe::Ptr& frame) {
        const auto state = frame->GetState();
        return SE3(state.offset_R_lidar_, state.offset_t_lidar_);
    };

    // Use the corrected history to initialise registration. Express both the
    // target and the result in the anchor IMU frame, including T_imu_lidar.
    const SE3 anchor_inv = anchor->GetOptPose().inverse();
    const int64_t last_history = static_cast<int64_t>(c.idx2_) - std::max(1, options_.closest_id_th_);
    const int radius = 2 * std::min(5, std::max(1, options_.min_id_interval_ / 4));
    CloudPtr target(new PointCloudType);
    int target_frames = 0;
    for (int offset = -radius; offset <= radius; offset += 2) {
        const int64_t id = static_cast<int64_t>(c.idx1_) + offset;
        if (id < 0 || id > last_history) continue;
        const auto frame = all_keyframes_.at(static_cast<size_t>(id));
        const auto cloud = frame->GetCloud();
        if (!cloud || cloud->empty()) continue;
        const SE3 local = anchor_inv * frame->GetOptPose() * extrinsic(frame);
        PointCloudType transformed;
        pcl::transformPointCloud(*cloud, transformed, local.matrix());
        *target += transformed;
        ++target_frames;
    }
    const auto source = query->GetCloud();
    if (!source || source->empty() || target->empty()) return;

    const SE3 sensor = extrinsic(query);
    constexpr double coarsest_resolution = 10.0;
    // Graph corrections may move neighbouring passes apart. If raw odometry
    // predicts a closer encounter by at least a whole coarse cell, use it as
    // an alternative seed. The target, verification and edge tests stay fixed.
    const SE3 raw = anchor->GetLIOPose().inverse() * query->GetLIOPose();
    const bool use_raw = raw.translation().norm() + coarsest_resolution < c.Tij_.translation().norm();
    if (use_raw) LOG(INFO) << "loop seed from local odometry " << c.idx1_ << " -> " << c.idx2_;
    const SE3 seed_pose = use_raw ? raw : c.Tij_;
    Mat4f estimate = (seed_pose * sensor).matrix().cast<float>();
    double score = 0.0;
    PointCloudType output;
    for (const double resolution : {coarsest_resolution, 5.0, 2.0, 1.0}) {
        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        // Finish on the finest scale before accepting centimetre-level pose changes.
        ndt.setTransformationEpsilon(resolution == 1.0 ? 0.001 : 0.05);
        ndt.setStepSize(0.7);
        ndt.setMaximumIterations(40);
        ndt.setResolution(resolution);
        auto reference = VoxelGrid(target, resolution * 0.1);
        auto scan = VoxelGrid(source, resolution * 0.1);
        if (!reference || !scan || reference->empty() || scan->empty()) return;
        ndt.setInputTarget(reference);
        ndt.setInputSource(scan);
        ndt.align(output, estimate);
        estimate = ndt.getFinalTransformation();
        score = ndt.getTransformationProbability();
        if (!estimate.allFinite() || !std::isfinite(score) || (resolution == 1.0 && !ndt.hasConverged())) {
            LOG(WARNING) << "loop invalid registration " << c.idx1_ << " -> " << c.idx2_
                         << " at resolution " << resolution;
            return;
        }
    }
    const Mat4d transform = estimate.cast<double>();
    Quatd rotation(transform.block<3, 3>(0, 0));
    if (!(rotation.squaredNorm() > 1e-12)) return;
    rotation.normalize();
    const SE3 fit = SE3(rotation, Vec3d(transform.block<3, 1>(0, 3))) * sensor.inverse();
    const Vec3d shift = (anchor->GetOptPose() * fit).translation() - query->GetOptPose().translation();
    const auto elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start);
    LOG(INFO) << "loop fit " << c.idx1_ << " -> " << c.idx2_ << " score=" << score
              << " frames=" << target_frames << " shift_world_m=" << shift.transpose()
              << " angle_rad=" << (c.Tij_.so3().inverse() * fit.so3()).log().norm()
              << " fit_ms=" << elapsed.count();
    // An alignment that crosses a whole coarse cell can settle in a
    // different basin. Require independent geometric support for this
    // large correction before passing it to the ordinary pose-graph gate.
    if (score > options_.ndt_score_th_ && shift.norm() > coarsest_resolution) {
        constexpr uint64_t age = 2;
        if (c.idx2_ < age || static_cast<int64_t>(c.idx2_ - age) <= last_history) return;
        const auto check = all_keyframes_.at(c.idx2_ - age);
        const auto check_scan = check->GetCloud();
        if (!check_scan || check_scan->empty()) return;
        const SE3 step = query->GetLIOPose().inverse() * check->GetLIOPose();
        const SE3 expected = fit * step * extrinsic(check);
        const Mat4f seed = expected.matrix().cast<float>();
        auto reference = VoxelGrid(target, 0.1f);
        auto neighbour = VoxelGrid(check_scan, 0.1f);
        if (!reference || !neighbour || reference->empty() || neighbour->empty()) return;
        pcl::NormalDistributionsTransform<PointType, PointType> verify;
        verify.setTransformationEpsilon(0.001);
        verify.setStepSize(0.7);
        verify.setMaximumIterations(20);
        verify.setResolution(1.0);
        verify.setInputTarget(reference);
        verify.setInputSource(neighbour);
        verify.align(output, seed);
        const Mat4d found = verify.getFinalTransformation().cast<double>();
        const double quality = verify.getTransformationProbability();
        if (!found.allFinite() || !std::isfinite(quality)) return;
        Quatd q(found.block<3, 3>(0, 0));
        if (!(q.squaredNorm() > 1e-12)) return;
        q.normalize();
        const SE3 difference = expected.inverse() * SE3(q, Vec3d(found.block<3, 1>(0, 3)));
        const auto square = [](double x) { return x * x; };
        const double pos_var = 2 * square(options_.loop_trans_noise_) + age * square(options_.motion_trans_noise_);
        const double rot_var = 2 * square(options_.loop_rot_noise_) + age * square(options_.motion_rot_noise_);
        const double error = difference.translation().squaredNorm() / pos_var +
                             difference.so3().log().squaredNorm() / rot_var;
        // A six-component consistency gate. Score and graph rejection remain independent.
        const bool consistent = verify.hasConverged() && quality > options_.ndt_score_th_ && error <= 16.812;
        LOG(INFO) << "loop verify " << c.idx1_ << " -> " << c.idx2_
                  << " other_score=" << quality << " disagreement=" << error << " passing=" << consistent;
        if (!consistent) return;
    }
    c.ndt_score_ = score;
    c.Tij_ = fit;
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
            auto e = std::make_shared<PoseGraphEdge>();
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
        auto e = std::make_shared<PoseGraphEdge>();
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

}  // namespace lightning
