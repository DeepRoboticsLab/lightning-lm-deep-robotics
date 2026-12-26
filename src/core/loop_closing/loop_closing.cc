//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "utils/pointcloud_utils.h"

#include <pcl/common/transforms.h>
#include <pcl/registration/ndt.h>

#include "core/opti_algo/algo_select.h"
#include "core/robust_kernel/huber.h"
#include "core/types/edge_se3.h"
#include "core/types/edge_se3_height_prior.h"
#include "core/types/vertex_se3.h"
#include "core/types/edge_se3_prior.h"
#include "io/yaml_io.h"

namespace lightning {

namespace {
// Search translations in the historical sensor frame. Binary occupancy
// gives a wall and a dense ground return equal votes per occupied voxel.
// Bound both the search volume and the number of query votes.
bool SeedTranslation(const CloudPtr& target, const CloudPtr& source, Mat4f& pose) {
    constexpr int side = 80, radius = 10;
    constexpr int plane = side * side;
    auto index = [](int x, int y, int z) { return (z * side + y) * side + x; };
    auto raster = [&](const CloudPtr& cloud, const Mat4f& tf, int margin) {
        std::vector<unsigned char> grid(side * plane, 0);
        for (const auto& point : cloud->points) {
            const Eigen::Vector4f p = tf * Eigen::Vector4f(point.x, point.y, point.z, 1.0f);
            if (!p.allFinite() || p.head<3>().cwiseAbs().maxCoeff() >= side / 2 - margin) continue;
            const int x = static_cast<int>(std::floor(p.x())) + side / 2;
            const int y = static_cast<int>(std::floor(p.y())) + side / 2;
            const int z = static_cast<int>(std::floor(p.z())) + side / 2;
            grid[index(x, y, z)] = 1;
        }
        return grid;
    };
    const auto reference = raster(target, Mat4f::Identity(), 0);
    const auto moving = raster(source, pose, radius);
    std::vector<int> occupied;
    for (int k = 0; k < static_cast<int>(moving.size()); ++k) {
        if (moving[k]) occupied.push_back(k);
    }
    if (occupied.size() < 100) return false;
    std::vector<int> samples;
    const size_t stride = (occupied.size() + 767) / 768;
    for (size_t i = 0; i < occupied.size(); i += stride) samples.push_back(occupied[i]);
    int best = 0;
    Eigen::Vector3i shift = Eigen::Vector3i::Zero();
    for (int z = -radius; z <= radius; ++z) {
        for (int y = -radius; y <= radius; ++y) {
            for (int x = -radius; x <= radius; ++x) {
                const int offset = index(x, y, z);
                int votes = 0;
                for (int k : samples) votes += reference[k + offset];
                if (votes > best || (votes == best && x * x + y * y + z * z < shift.squaredNorm())) {
                    best = votes;
                    shift = Eigen::Vector3i(x, y, z);
                }
            }
        }
    }
    if (best < 0.55 * samples.size()) return false;
    pose.block<3, 1>(0, 3) += shift.cast<float>();
    return true;
}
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

    if (last_loop_kf_ && (cur_kf_->GetID() - last_loop_kf_->GetID()) <= options_.loop_kf_gap_) {
        LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetID();
        return;
    }
    if (last_attempt_kf_ && cur_kf_->GetID() - last_attempt_kf_->GetID() < options_.loop_retry_kf_gap_) {
        return;
    }

    // Select the closest member of each pass, rather than the first
    // historical keyframe that happens to fall within the search radius.
    const int current = static_cast<int>(cur_kf_->GetID());
    const SE3 query = cur_kf_->GetOptPose();
    std::vector<std::pair<double, int>> nearby;
    for (int i = 0; i <= current - std::max(1, options_.closest_id_th_); ++i) {
        const Vec3d delta = all_keyframes_[i]->GetOptPose().translation() - query.translation();
        const double distance = delta.head<2>().norm();
        if (distance < std::min(options_.max_range_, 28.0)) nearby.emplace_back(distance, i);
    }
    std::sort(nearby.begin(), nearby.end());
    for (const auto& entry : nearby) {
        const int id = entry.second;
        const auto same_pass = [&](const LoopCandidate& c) {
            return std::abs(id - static_cast<int>(c.idx1_)) <= options_.min_id_interval_;
        };
        if (std::any_of(candidates_.begin(), candidates_.end(), same_pass)) continue;
        LoopCandidate candidate(id, current);
        candidate.Tij_ = all_keyframes_[id]->GetOptPose().inverse() * query;
        candidates_.push_back(candidate);
        if (candidates_.size() == 3) break;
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
    // Registration and its seed are expressed in the historical sensor
    // frame. Use raw local motion within each submap, with a strict temporal
    // split so that a scan can never match a copy of itself.
    const int split = static_cast<int>((c.idx1_ + c.idx2_) / 2);
    auto local_map = [this](int center, int first, int last) {
        CloudPtr submap(new PointCloudType);
        const SE3 origin = all_keyframes_.at(center)->GetLIOPose().inverse();
        PointCloudType cloud;
        for (int i = first; i <= last; ++i) {
            auto& kf = all_keyframes_.at(i);
            if (kf->GetCloud()->empty()) continue;
            const SE3 relative = origin * kf->GetLIOPose();
            pcl::transformPointCloud(*kf->GetCloud(), cloud, relative.matrix());
            *submap += cloud;
        }
        return submap;
    };
    const int target = static_cast<int>(c.idx1_), source = static_cast<int>(c.idx2_);
    auto submap_kf1 = local_map(target, std::max(0, target - 10), std::min(split, target + 10));
    auto submap_kf2 = local_map(source, std::max(split + 1, source - 6), source);

    if (submap_kf1->empty() || submap_kf2->empty()) {
        c.ndt_score_ = 0;
        return;
    }

    Mat4f estimate = c.Tij_.matrix().cast<float>();

    if (!SeedTranslation(submap_kf1, submap_kf2, estimate)) {
        c.ndt_score_ = 0;
        return;
    }

    const Vec3d seed = estimate.block<3, 1>(0, 3).cast<double>();
    /// 不同分辨率下的匹配
    CloudPtr output(new PointCloudType);
    std::vector<double> res{3.0, 2.0, 1.0};

    CloudPtr rough_map1, rough_map2;

    for (auto& r : res) {
        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        ndt.setTransformationEpsilon(0.05);
        ndt.setStepSize(0.7);
        ndt.setMaximumIterations(40);

        ndt.setResolution(r);
        rough_map1 = VoxelGrid(submap_kf1, r * 0.1);
        rough_map2 = VoxelGrid(submap_kf2, r * 0.1);
        ndt.setInputTarget(rough_map1);
        ndt.setInputSource(rough_map2);

        ndt.align(*output, estimate);
        if ((!ndt.hasConverged() && r == res.back()) || !ndt.getFinalTransformation().allFinite()) {
            c.ndt_score_ = 0;
            return;
        }
        estimate = ndt.getFinalTransformation();

        c.ndt_score_ = ndt.getTransformationProbability();
    }

    Mat4d T = estimate.cast<double>();
    Quatd q(T.block<3, 3>(0, 0));
    q.normalize();
    Vec3d t = T.block<3, 1>(0, 3);

    const SE3 measured(q, t);
    const SE3 correction = c.Tij_.inverse() * measured;
    // A distant unrelated facade may also produce a high NDT score.
    if (!std::isfinite(c.ndt_score_) || (t - seed).norm() > 1.5 || correction.translation().norm() > 10.0 ||
        correction.so3().log().norm() > 6.0 * M_PI / 180.0) {
        c.ndt_score_ = 0;
        return;
    }
    LOG(INFO) << "loop correction " << c.idx1_ << " " << c.idx2_ << ": "
              << correction.translation().transpose() << " angle " << correction.so3().log().norm();
    c.Tij_ = measured;
}

void LoopClosing::PoseOptimization() {
    auto v = std::make_shared<miao::VertexSE3>();
    v->SetId(cur_kf_->GetID());
    v->SetEstimate(cur_kf_->GetOptPose());

    // Fix only the graph gauge. Later poses keep all six degrees of freedom.
    v->SetFixed(kf_vert_.empty());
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

    // Gravity observes tilt, not heading or elevation. Penalize only the
    // component of the local rotation error perpendicular to measured gravity.
    const SE3 raw = cur_kf_->GetLIOPose();
    const Vec3d gravity = cur_kf_->GetState().grav_.vec_;
    if (!v->Fixed() && gravity.allFinite() && gravity.norm() > 1e-6) {
        const Vec3d axis = raw.so3().inverse() * gravity.normalized();
        constexpr double sigma = 0.35 * M_PI / 180.0;
        Mat6d tilt_info = Mat6d::Zero();
        tilt_info.bottomRightCorner<3, 3>() = (Mat3d::Identity() - axis * axis.transpose()) / (sigma * sigma);
        auto prior = std::make_shared<miao::EdgeSE3Prior>();
        prior->SetVertex(0, v);
        prior->SetMeasurement(raw);
        prior->SetInformation(tilt_info);
        optimizer_->AddEdge(prior);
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

        auto rk = std::make_shared<miao::RobustKernelHuber>();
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

        if (!std::isfinite(e->Chi2()) || e->Chi2() > std::pow(e->GetRobustKernel()->Delta(), 2)) {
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
