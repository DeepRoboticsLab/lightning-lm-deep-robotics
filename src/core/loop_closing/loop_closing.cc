//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include <chrono>
#include <iomanip>
#include "core/loop_closing/revisit.h"
#include "core/loop_closing/surfaces.h"
#include "core/loop_closing/surface_track.h"
#include "core/loop_closing/relative_edge.h"
#include "core/loop_closing/overlap.h"
#include "core/loop_closing/plane_fit.h"
#include "core/loop_closing/translation_seed.h"
#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "utils/pointcloud_utils.h"

#include <pcl/common/transforms.h>
#include "core/loop_closing/target_grid.h"
#include <pcl/kdtree/kdtree_flann.h>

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
    // Reduce Hessian blocks in edge order. Small variations in a graph
    // update can move the next query across voxel boundaries.
    config.parallel_ = false;
    optimizer_ = miao::SetupOptimizer<6, 3>(config);

    structure_ = std::make_shared<structure::History>();
    track_ = std::make_shared<structure::SurfaceTrack>();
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
        kf_thread_.SetMaxSize(24);
        kf_thread_.Start();
    }
}

void LoopClosing::AddKF(Keyframe::Ptr kf) {
    if (options_.online_mode_) {
        kf_thread_.AddOrdered(kf);
    } else {
        HandleKF(kf);
    }
}

void LoopClosing::HandleKF(Keyframe::Ptr kf) {
    if (kf == last_kf_) {
        return;
    }

    cur_kf_ = kf;
    // The producer and display can be ahead of the graph worker. Predict
    // from the last primary estimate, never from a locally refined output.
    if (last_kf_) {
        const SE3 increment = last_kf_->GetLIOPose().inverse() * kf->GetLIOPose();
        const SE3 seed = primary_.back() * increment;
        primary_.push_back(seed);
    } else {
        primary_.push_back(kf->GetOptPose());
    }
    all_keyframes_.emplace_back(kf);

    // Keep every odometry vertex. During sustained load, skip the
    // optional search on stale queries, with no false cooldown.
    if (options_.online_mode_ && kf_thread_.HasPending(4)) {
        LOG(WARNING) << "skipping congested loop search at " << kf->GetID();
        candidates_.clear();
    } else {
        DetectLoopCandidates();
    }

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

    if (last_loop_kf_ && (cur_kf_->GetID() - last_loop_kf_->GetID()) <= options_.loop_kf_gap_) {
        LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetID();
        return;
    }
    // Allow one fresh view between regular attempts, only after a
    // score just below the gate. Keep the original attempt clock on
    // failure and never apply a rejected registration to a new scan.
    if (last_attempt_kf_ && cur_kf_->GetID() - last_attempt_kf_->GetID() < options_.loop_retry_kf_gap_) {
        if (!revisit_pending_ || cur_kf_->GetID() - last_attempt_kf_->GetID() != 2) return;
        revisit_pending_ = false;
        if (options_.sensor_busy_ && options_.sensor_busy_()) return;
        const SE3 delta = last_attempt_kf_->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
        if (delta.translation().norm() < 1. && delta.so3().log().norm() < M_PI / 6) return;
        double range = options_.max_range_;
        const size_t query = cur_kf_->GetID();
        const auto position = primary_.back().translation().eval();
        size_t closest = query;
        for (const auto& past : kfs_mapping) {
            if (query - past->GetID() < static_cast<size_t>(std::max(7, options_.closest_id_th_))) break;
            const Vec3d offset = primary_.at(past->GetID()).translation() - position;
            if (offset.head<2>().norm() >= 6.) continue;
            const double d = offset.norm();
            if (d < range) {
                range = d;
                closest = past->GetID();
            }
        }
        if (closest < query) {
            candidates_.emplace_back(closest, query);
            LOG(INFO) << "revisit second view " << closest << " -> " << query << " range=" << range;
        }
        return;
    }
    revisit_pending_ = false;

    const auto current = primary_.back();
    std::vector<Revisit> pool;
    for (const auto& kf : kfs_mapping) {
        if (cur_kf_->GetID() - kf->GetID() < static_cast<size_t>(std::max(7, options_.closest_id_th_))) break;
        const Vec3d d = primary_.at(kf->GetID()).translation() - current.translation();
        if (d.head<2>().norm() < options_.max_range_) pool.push_back({kf->GetID(), d.norm()});
    }
    const auto choices = SelectRevisits(std::move(pool), std::max(0, options_.min_id_interval_));
    for (const auto& item : choices) candidates_.emplace_back(item.id, cur_kf_->GetID());

    // A close pass may have ended during cooldown. At the next eligible
    // attempt, compare the fresh query to the latter half of that interval.
    // Replace one registration, keeping the attempt frequency and work cap.
    if (last_loop_kf_ && last_loop_kf_ == last_attempt_kf_ && options_.loop_kf_gap_ > 1) {
        double best = 0.5 * (choices.empty() ? options_.max_range_ : choices.front().distance);
        const size_t end = cur_kf_->GetID();
        const size_t span = std::min<size_t>(16, options_.loop_kf_gap_ / 2);
        const size_t age = std::max(7, options_.closest_id_th_);
        LoopCandidate previous;
        for (size_t lag = 1; lag <= span && lag < end; ++lag) {
            const size_t j = end - lag;
            const Vec3d q = primary_.at(j).translation();
            for (size_t i = 0; i + age <= j; ++i) {
                const double d = (primary_.at(i).translation() - q).norm();
                if (d < best && d < options_.max_range_) {
                    best = d;
                    previous = LoopCandidate(i, j);
                }
            }
        }
        if (previous.idx2_) {
            if (candidates_.empty()) candidates_.push_back(previous);
            else candidates_.front() = previous;
            LOG(INFO) << "revisit from cooldown " << previous.idx1_ << " -> " << previous.idx2_
                      << " at " << end << " distance=" << best;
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

    if (succ_candidates.empty() && last_attempt_kf_ == cur_kf_) {
        for (const auto& candidate : candidates_) {
            if (candidate.idx2_ == cur_kf_->GetID() && candidate.ndt_score_ >= 0.8 * options_.ndt_score_th_ &&
                candidate.ndt_score_ <= options_.ndt_score_th_) {
                revisit_pending_ = true;
            }
        }
    }
    candidates_.swap(succ_candidates);
}

void LoopClosing::ComputeForCandidate(lightning::LoopCandidate& c) {
    LOG(INFO) << "aligning " << c.idx1_ << " with " << c.idx2_;
    const auto start = std::chrono::steady_clock::now();
    auto yield = [this]() {
        if (options_.sensor_busy_) {
            const int waits = YieldToSensors(options_.sensor_busy_);
            if (waits) LOG(INFO) << "loop yield steps=" << waits;
        }
    };
    yield();
    auto kf1 = all_keyframes_.at(c.idx1_), kf2 = all_keyframes_.at(c.idx2_);

    // Work in the historical anchor frame. Exclude the entire recent
    // neighbourhood, including the query itself, even near the age cutoff.
    CloudPtr submap_kf1(new PointCloudType);
    // Keep each short submap internally consistent with the local
    // odometry that created it. Use global corrections only between anchors.
    const SE3 anchor_inv = kf1->GetLIOPose().inverse();
    for (int offset = -12; offset <= 12; offset += 2) {
        const int id = static_cast<int>(c.idx1_) + offset;
        if (id < 0 || id > static_cast<int>(c.idx2_) - std::max(7, options_.closest_id_th_)) continue;
        const auto& kf = all_keyframes_.at(id);
        const auto cloud = kf->GetCloud();
        if (!cloud || cloud->empty()) continue;
        PointCloudType local;
        const SE3 rel = anchor_inv * kf->GetLIOPose();
        pcl::transformPointCloud(*cloud, local, rel.matrix());
        *submap_kf1 += local;
    }

    // A causal submap supplies structure when most of the current scan
    // hits the ground. Reserve the interleaved scans for validation.
    const SE3 query_inv = kf2->GetLIOPose().inverse();
    auto recent = [&](int first_offset) {
        CloudPtr map(new PointCloudType);
        for (int offset = first_offset; offset <= 0; offset += 2) {
            const int id = static_cast<int>(c.idx2_) + offset;
            if (id < 0) continue;
            const auto& kf = all_keyframes_.at(id);
            const auto cloud = kf->GetCloud();
            if (!cloud || cloud->empty()) continue;
            PointCloudType local;
            pcl::transformPointCloud(*cloud, local, (query_inv * kf->GetLIOPose()).matrix());
            *map += local;
        }
        return map;
    };
    CloudPtr submap_kf2 = recent(-4);

    if (submap_kf1->empty() || submap_kf2->empty()) {
        c.ndt_score_ = 0;
        return;
    }

    Mat4f Tw2 = (primary_.at(c.idx1_).inverse() * primary_.at(c.idx2_)).matrix().cast<float>();

    const Mat4f initial = Tw2;
    /// 不同分辨率下的匹配
    CloudPtr output(new PointCloudType);
    const std::vector<double> res{10.0, 5.0, 2.0, 1.0};

    CloudPtr rough_map1, rough_map2;

    for (auto r : res) {
        yield();
        LoopNdt<PointType> ndt;
        ndt.setTransformationEpsilon(0.05);
        ndt.setStepSize(0.7);
        ndt.setMaximumIterations(18);

        ndt.setResolution(r);
        rough_map1 = VoxelGrid(submap_kf1, r * 0.1);
        rough_map2 = VoxelGrid(submap_kf2, r * 0.1);
        if (!rough_map1 || !rough_map2 || rough_map1->size() < 32 || rough_map2->size() < 32) return;
        if (r == res.front()) {
            const Vec3f shift = TranslationSeed(*rough_map1, *rough_map2, initial);
            Tw2.block<3, 1>(0, 3) += shift;
            LOG(INFO) << "loop translation seed " << shift.transpose();
        }
        if (!ndt.SetSearchableTarget(rough_map1)) {
            c.ndt_score_ = 0;
            LOG(INFO) << "No NDT target cells at resolution " << r;
            return;
        }
        ndt.setInputSource(rough_map2);

        ndt.align(*output, Tw2);
        Tw2 = ndt.getFinalTransformation();

        if (!Tw2.allFinite()) return;
        if (r == res.back()) {
            const double score = ndt.getTransformationProbability();
            if (!ndt.hasConverged() || !std::isfinite(score)) return;
            c.ndt_score_ = score;
        }
    }

    if (c.ndt_score_ <= options_.ndt_score_th_) return;
    // This is local registration around a relative odometry prediction.
    // A horizontal surface can support a very different yaw or a translation
    // far outside the search radius. Do not feed such a mode to the graph.
    // Use the central source scan for the last, small point-to-plane step.
    // Its neighbours remain independent witnesses for the proposed motion.
    yield();
    auto target = VoxelGrid(submap_kf1, 0.15f);
    auto scan = kf2->GetCloud();
    if (!scan || scan->empty()) {
        c.ndt_score_ = 0;
        return;
    }
    const bool refined = RefinePlanes(target, VoxelGrid(scan, 0.20f), Tw2, &c.plane_metric_);
    LOG(INFO) << "loop plane refinement=" << refined;
    const Eigen::Matrix3f innovation = initial.topLeftCorner<3, 3>().transpose() * Tw2.topLeftCorner<3, 3>();
    const float angle = Eigen::AngleAxisf(innovation).angle();
    const float shift = (Tw2.topRightCorner<3, 1>() - initial.topRightCorner<3, 1>()).norm();
    LOG(INFO) << "loop innovation m=" << shift << " deg=" << angle * 180 / M_PI;
    if (!std::isfinite(angle) || angle > 12 * M_PI / 180 || shift > 26.0f) {
        c.ndt_score_ = 0;
        return;
    }
    // A dense swath of pavement alone does not constrain yaw or in-plane
    // translation. Verify elevated returns against disjoint historical scans.
    CloudPtr validation(new PointCloudType);
    // All odd offsets are disjoint from the registration set. Use both
    // neighbours of each training scan to reduce directional occlusion and
    // parity effects when the scan density varies. Each query votes once.
    for (int offset = -13; offset <= 13; offset += 2) {
        const int id = static_cast<int>(c.idx1_) + offset;
        if (id < 0 || id > static_cast<int>(c.idx2_) - std::max(7, options_.closest_id_th_)) continue;
        const auto& kf = all_keyframes_.at(id);
        const auto cloud = kf->GetCloud();
        if (!cloud || cloud->empty()) continue;
        PointCloudType local;
        pcl::transformPointCloud(*cloud, local, (anchor_inv * kf->GetLIOPose()).matrix());
        *validation += local;
    }
    if (validation->empty()) {
        c.ndt_score_ = 0;
        return;
    }
    const auto witnesses = VoxelGrid(validation, 0.2f);
    if (!witnesses || witnesses->empty()) {
        c.ndt_score_ = 0;
        return;
    }
    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(witnesses);
    std::vector<int> indices(1);
    std::vector<float> distances(1);
    const auto query = VoxelGrid(recent(-5), 0.5f);
    const auto supported = [&](const Vec3f& p, const Mat4f& T) {
        PointType x;
        x.getVector3fMap() = T.topLeftCorner<3, 3>() * p + T.topRightCorner<3, 1>();
        return tree.nearestKSearch(x, 1, indices, distances) == 1 && distances[0] < 0.25f;
    };
    int tested = 0, before = 0, after = 0;
    Eigen::Vector2d sum = Eigen::Vector2d::Zero();
    double sum_sq = 0;
    for (const auto& x : *query) {
        const Vec3f p = x.getVector3fMap();
        if (p.z() < 0.3f || p.squaredNorm() < 4 || p.squaredNorm() > 35 * 35) continue;
        ++tested;
        before += supported(p, initial);
        if (supported(p, Tw2)) {
            ++after;
            sum += p.head<2>().cast<double>();
            sum_sq += p.head<2>().squaredNorm();
        }
    }
    LOG(INFO) << "loop disjoint support " << before << " -> " << after << " of " << tested;
    if (after < 16 || sum_sq / after - (sum / after).squaredNorm() < 4.0 ||
        after < 0.35f * tested || after < before ||
        ((shift > 2.0f || angle > 3 * M_PI / 180) && after < before + 0.1f * tested)) {
        c.ndt_score_ = 0;
        return;
    }
    Mat4d T = Tw2.cast<double>();
    Quatd q(T.block<3, 3>(0, 0));
    q.normalize();
    Vec3d t = T.block<3, 1>(0, 3);

    c.Tij_ = SE3(q, t);
    if (options_.verbose_) {
        LOG(INFO) << std::setprecision(16) << "loop registered " << c.idx1_ << " " << c.idx2_ << " "
                  << t.transpose() << " " << q.coeffs().transpose();
    }
    LOG(INFO) << "loop alignment_ms="
              << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

    // pcl::io::savePCDFileBinaryCompressed(
    //     "./data/lc_" + std::to_string(c.idx1_) + "_" + std::to_string(c.idx2_) + "_out.pcd", *output);
    // pcl::io::savePCDFileBinaryCompressed(
    //     "./data/lc_" + std::to_string(c.idx1_) + "_" + std::to_string(c.idx2_) + "_tgt.pcd", *rough_map1);
}

void LoopClosing::PoseOptimization() {
    auto v = std::make_shared<miao::VertexSE3>();
    v->SetId(cur_kf_->GetID());
    v->SetEstimate(primary_.back());
    // The entire graph is relative. Resolve its six global gauge freedoms
    // by retaining the first odometry frame as the map coordinate frame.
    v->SetFixed(cur_kf_->GetID() == 0);

    optimizer_->AddVertex(v);
    kf_vert_.emplace_back(v);
    structure_->Append(cur_kf_, last_kf_);
    track_->Append(cur_kf_->GetCloud());

    /// 上一个关键帧的运动约束
    /// TODO 3D激光最好是跟前面多个帧都有关联

    for (int i = 1; i < 3; i++) {
        int id = cur_kf_->GetID() - i;
        if (id >= 0) {
            auto last_kf = all_keyframes_[id];
            auto e = std::make_shared<structure::RelativeEdge>();
            e->SetVertex(0, optimizer_->GetVertex(last_kf->GetID()));
            e->SetVertex(1, v);

            SE3 motion = last_kf->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
            e->SetMeasurement(motion);
            // A two-step relative pose spans both odometry increments.
            // Accumulate their variances in the terminal keyframe, including
            // the lever arm from the intermediate rotation to the endpoint.
            const SE3& target = cur_kf_->GetLIOPose();
            const Vec3d arm = target.so3().inverse() *
                              (target.translation() - all_keyframes_[cur_kf_->GetID() - 1]->GetLIOPose().translation());
            e->SetInformation(structure_->MotionInformation(id, cur_kf_->GetID(), target.so3(), arm,
                                                            options_.motion_trans_noise_, options_.motion_rot_noise_));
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
    const size_t new_begin = edge_loops_.size();
    for (auto& c : candidates_) {
        auto e = std::make_shared<structure::RelativeEdge>();
        e->SetVertex(0, optimizer_->GetVertex(c.idx1_));
        e->SetVertex(1, optimizer_->GetVertex(c.idx2_));
        e->SetMeasurement(c.Tij_);
        e->SetInformation(RegistrationInformation(info_loops_, c.plane_metric_));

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
        Publish({}, false);
        return;
    }

    const auto poses = [&]() {
        std::vector<SE3> saved;
        saved.reserve(kf_vert_.size());
        for (const auto& vertex : kf_vert_) saved.push_back(vertex->Estimate());
        return saved;
    };
    const auto restore = [&](const std::vector<SE3>& saved) {
        for (size_t i = 0; i < saved.size(); ++i) kf_vert_[i]->SetEstimate(saved[i]);
    };

    optimizer_->SetVerbose(false);
    const auto before_solve = poses();
    const auto first = edge_loops_.begin() + new_begin;
    const auto last = edge_loops_.end();
    const auto active = [](const auto& e) { return e->Level() == 0; };
    const auto invalid = [&](const auto& e) {
        // A rejected LM step rolls the vertices back. Refresh the edge
        // error on the restored state before testing it.
        if (active(e)) e->ComputeError();
        return active(e) && (!std::isfinite(e->Chi2()) || e->Chi2() > options_.rk_loop_th_);
    };
    // Classify only the new edges. Each failed pass disables at least one
    // edge. Restore the original estimates and solve the surviving graph
    // before adding any new structural information or publishing poses.
    for (;;) {
        optimizer_->InitializeOptimization();
        if (std::any_of(first, last, active)) {
            // Graduated initialization reduces saturation on a long revisit.
            // Always restore the production kernel before classification.
            auto set_delta = [&](double delta) {
                for (auto it = first; it != last; ++it) {
                    if (active(*it)) (*it)->GetRobustKernel()->SetDelta(delta);
                }
            };
            set_delta(18.0 * options_.rk_loop_th_);
            optimizer_->Optimize(28);
            set_delta(options_.rk_loop_th_);
        }
        optimizer_->Optimize(20);
        if (std::none_of(first, last, invalid)) break;
        for (auto it = first; it != last; ++it) {
            if (invalid(*it)) {
                LOG(INFO) << "loop rollback " << (*it)->GetVertex(0)->GetId() << " -> "
                          << (*it)->GetVertex(1)->GetId() << " chi2=" << (*it)->Chi2();
                (*it)->SetLevel(1);
            }
        }
        restore(before_solve);
    }

    std::vector<LoopCandidate> verified;
    bool drift = false;
    for (size_t i = new_begin; i < edge_loops_.size(); ++i) {
        if (!active(edge_loops_[i])) continue;
        const auto& c = candidates_.at(i - new_begin);
        verified.push_back(c);
        const SE3 expected = before_solve[c.idx1_].inverse() * before_solve[c.idx2_];
        drift |= (c.Tij_.translation() - expected.translation()).norm() > 1.0 ||
                 (c.Tij_.so3().inverse() * expected.so3()).log().norm() > 3 * structure::rad;
        edge_loops_[i]->SetRobustKernel(nullptr);
    }

    // A rejected registration must not activate directions, select anchors,
    // consume historical observations or advance the successful cooldown.
    if (!verified.empty()) {
        last_loop_kf_ = cur_kf_;
        std::vector<std::shared_ptr<structure::BearingEdge>> bearings;
        structure_->Connect(verified, drift, [&](const auto& a, const auto& b, const Vec3d& up) {
            // An earlier surface factor may already occupy this block.
            for (const auto& edge : optimizer_->GetEdges()) {
                if (edge->Level() || edge->GetVertices().size() != 2) continue;
                const size_t m = edge->GetVertex(0)->GetId(), n = edge->GetVertex(1)->GetId();
                if (std::minmax(m, n) == std::minmax(a.id, b.id)) return;
            }
            auto edge = std::make_shared<structure::BearingEdge>(a.local, b.local, up);
            edge->SetVertex(0, kf_vert_.at(a.id));
            edge->SetVertex(1, kf_vert_.at(b.id));
            edge->SetInformation(Mat1d::Identity() * b.weight / std::pow(structure::rad, 2));
            auto rk = std::make_shared<miao::RobustKernelCauchy>();
            rk->SetDelta(2.5);
            edge->SetRobustKernel(rk);
            optimizer_->AddEdge(edge);
            bearings.push_back(edge);
        });
        if (!bearings.empty()) {
            const auto without_bearings = poses();
            optimizer_->InitializeOptimization();
            optimizer_->Optimize(20);
            if (std::any_of(first, last, invalid)) {
                // Repeated directions are optional. Prefer a verified loop
                // if the new observations are inconsistent with it.
                for (auto& edge : bearings) edge->SetLevel(1);
                restore(without_bearings);
                optimizer_->InitializeOptimization();
                optimizer_->Optimize(20);
            }
        }
    }

    // Complement each accepted revisit with local point-to-plane evidence
    // on neighboring pairs. Never add another active factor to an occupied
    // Hessian block. An unobserved direction receives no plane information.
    if (!verified.empty()) {
        const auto base = poses();
        const size_t age = std::max(7, options_.closest_id_th_);
        std::set<std::pair<size_t, size_t>> occupied;
        for (const auto& e : optimizer_->GetEdges()) {
            if (e->Level() || e->GetVertices().size() != 2) continue;
            const size_t i = e->GetVertex(0)->GetId(), j = e->GetVertex(1)->GetId();
            occupied.insert(std::minmax(i, j));
        }
        std::vector<std::shared_ptr<miao::EdgeSE3>> added;
        std::vector<double> baseline;
        for (const auto& e : edge_loops_) {
            if (active(e)) e->ComputeError();
            baseline.push_back(active(e) ? std::max(e->Chi2(), options_.rk_loop_th_) : 0.);
        }
        size_t attempts = 0;
        for (const auto& loop : verified) {
            const size_t left = loop.idx1_ > 26 ? loop.idx1_ - 26 : 0;
            for (size_t offset = 3; offset <= 30 && offset + age <= loop.idx2_; offset += 3) {
                if (attempts >= 10) break;
                if (options_.sensor_busy_ && options_.sensor_busy_()) {
                    const int waits = YieldToSensors(options_.sensor_busy_);
                    LOG(INFO) << "local surface yield steps=" << waits;
                    if (options_.sensor_busy_()) {
                        LOG(WARNING) << "sensor pressure curtailed local refinement at " << cur_kf_->GetID();
                        break;
                    }
                }
                const size_t j = loop.idx2_ - offset;
                size_t i = j;
                double best = 8.;
                for (size_t k = left; k <= loop.idx1_ + 26 && k + age <= j; ++k) {
                    const double d = (base[k].translation() - base[j].translation()).norm();
                    if (d < best) {
                        i = k;
                        best = d;
                    }
                }
                if (i >= j || !occupied.emplace(i, j).second) continue;
                ++attempts;
                structure::Overlap patch;
                if (!patch.Fit(all_keyframes_, i, j, age, base[i].inverse() * base[j], options_.ndt_score_th_))
                    continue;
                auto e = std::make_shared<structure::RelativeEdge>();
                e->SetVertex(0, kf_vert_[i]);
                e->SetVertex(1, kf_vert_[j]);
                e->SetMeasurement(patch.measurement);
                constexpr double sigma = 0.040;
                e->SetInformation((.5 / (sigma * sigma)) * (patch.metric + patch.metric.transpose()));
                auto rk = std::make_shared<miao::RobustKernelCauchy>();
                rk->SetDelta(1.5);
                e->SetRobustKernel(rk);
                optimizer_->AddEdge(e);
                added.push_back(e);
            }
        }
        if (!added.empty()) {
            optimizer_->InitializeOptimization();
            optimizer_->Optimize(12);
            bool discard = false;
            for (size_t i = 0; i < edge_loops_.size(); ++i) {
                const auto& e = edge_loops_[i];
                if (!active(e)) continue;
                e->ComputeError();
                discard |= !std::isfinite(e->Chi2()) || e->Chi2() > baseline[i] + 1e-8;
            }
            for (size_t i = 0; i < base.size(); ++i) {
                const SE3 step = base[i].inverse() * kf_vert_[i]->Estimate();
                discard |= !step.matrix().allFinite() || step.translation().norm() > .5 ||
                           step.so3().log().norm() > .06;
            }
            for (const auto& edge : added) {
                edge->ComputeError();
                discard |= !std::isfinite(edge->Chi2()) || edge->Chi2() > options_.rk_loop_th_;
            }
            if (discard) {
                for (const auto& e : added) e->SetLevel(1);
                restore(base);
                optimizer_->InitializeOptimization();
                optimizer_->Optimize(12);
            }
            LOG(INFO) << "Local surface factors=" << added.size() << "/" << attempts
                      << " rejected=" << discard;
        }
    }


    if (options_.verbose_) {
        LOG(INFO) << "loop outliers: " << std::count_if(edge_loops_.begin(), last,
                     [&](const auto& e) { return !active(e); }) << "/" << edge_loops_.size();
    }

    if (options_.verbose_) {
        for (const auto& e : edge_loops_) {
            if (!active(e)) continue;
            e->ComputeError();
            LOG(INFO) << "loop posterior " << e->GetVertex(0)->GetId() << " -> "
                      << e->GetVertex(1)->GetId() << " chi2=" << e->Chi2();
        }
    }

    Publish(verified, true);
    LOG(INFO) << "optimize finished, loops: " << edge_loops_.size();
}

// The primary pose graph supplies the initial means and the loop decision.
// Do not feed a scan correspondence back as a new loop or an odometry step.
void LoopClosing::Publish(const std::vector<LoopCandidate>& verified, bool moved) {
    const auto tick = std::chrono::steady_clock::now();
    if (moved) {
        for (const auto& v : kf_vert_) primary_.at(v->GetId()) = v->Estimate();
    }
    bool busy = false;
    if (options_.sensor_busy_ && options_.sensor_busy_()) {
        if (!verified.empty()) YieldToSensors(options_.sensor_busy_);
        busy = options_.sensor_busy_();
    }
    std::vector<SE3> proposal;
    structure::SurfaceTrack::Statistics stats;
    bool changed = track_->Update(primary_, verified, std::max(7, options_.closest_id_th_), moved,
                                  busy, proposal, stats);
    // Check the full nonlinear residual in the same coordinates and metric
    // as EdgeSE3. A refinement may not invalidate a verified constraint.
    const auto preserves_loops = [&](const std::vector<SE3>& poses) {
        for (const auto& e : edge_loops_) {
            if (e->Level()) continue;
            auto from = e->GetVertex(0)->GetId(), to = e->GetVertex(1)->GetId();
            const SE3 d = e->GetMeasurement().inverse() * (poses.at(from).inverse() * poses.at(to));
            Vec6d r;
            r.head<3>() = d.translation();
            r.tail<3>() = d.so3().unit_quaternion().vec();
            e->ComputeError();
            const double cost = r.dot(e->Information() * r);
            if (!std::isfinite(cost) || cost > std::max(options_.rk_loop_th_, e->Chi2()) + 1e-8) return false;
        }
        return true;
    };
    double fraction = changed ? 1. : 0.;
    while (changed && !preserves_loops(proposal)) {
        if (fraction <= .125) {
            changed = false;
            fraction = 0.;
            break;
        }
        fraction *= .5;
        for (size_t k = 0; k < primary_.size(); ++k) {
            const SE3& anchor = primary_[k];
            const SE3& p = proposal[k];
            const SO3 delta = SO3::exp(.5 * (p.so3() * anchor.so3().inverse()).log());
            proposal[k] = SE3(delta * anchor.so3(), .5 * (anchor.translation() + p.translation()));
        }
    }
    const auto& output = changed ? proposal : primary_;
    if (moved || changed) {
        for (size_t k = 0; k < output.size(); ++k) all_keyframes_[k]->SetOptPose(output[k]);
        if (loop_cb_) loop_cb_();
    } else {
        cur_kf_->SetOptPose(primary_.back());
    }
    if (options_.verbose_ && (stats.pairs || stats.attempted)) {
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tick).count();
        LOG(INFO) << "contact update id=" << cur_kf_->GetID() << " tested=" << stats.attempted
                  << " pairs=" << stats.pairs << " points=" << stats.observations << " nodes=" << stats.vertices
                  << " before=" << stats.before << " after=" << stats.after << " m=" << stats.max_translation
                  << " rad=" << stats.max_angle << " fraction=" << fraction << " ms=" << ms;
    }
}

}  // namespace lightning
