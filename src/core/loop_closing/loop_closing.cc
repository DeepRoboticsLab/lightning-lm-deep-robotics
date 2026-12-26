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
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>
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
    optimizer_ = miao::SetupOptimizer<6, 3>(config);

    info_motion_.setZero();
    const double inv_xy2 = 1.0 / (options_.motion_trans_noise_ * options_.motion_trans_noise_);
    const double inv_z2 = 1.0 / (options_.motion_z_noise_ * options_.motion_z_noise_);
    const double inv_rp2 = 1.0 / (options_.motion_rot_noise_ * options_.motion_rot_noise_);
    const double inv_yaw2 = 1.0 / (options_.motion_yaw_noise_ * options_.motion_yaw_noise_);
    info_motion_(0, 0) = inv_xy2;
    info_motion_(1, 1) = inv_xy2;
    info_motion_(2, 2) = inv_z2;
    info_motion_(3, 3) = inv_rp2;
    info_motion_(4, 4) = inv_rp2;
    info_motion_(5, 5) = inv_yaw2;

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

    // On resource-constrained single-core online runs, defer expensive NDT loop
    // registration whenever the frontend sensor queue is backing up.
    const bool frontend_backed_up =
        options_.online_mode_ && backlog_cb_ && (backlog_cb_() >= 120);

    candidates_.clear();
    if (!frontend_backed_up) {
        // 检测回环候选
        DetectLoopCandidates(false);

        if (options_.verbose_) {
            LOG(INFO) << "lc: get kf " << cur_kf_->GetID() << " candi: " << candidates_.size();
        }

        // 计算回环位姿
        ComputeLoopCandidates();
    } else {
        LOG_EVERY_N(WARNING, 10) << "lc: defer loop registration due to sensor queue backlog="
                                 << backlog_cb_();
    }

    // 位姿图优化
    PoseOptimization(true, false);

    last_kf_ = kf;
}

void LoopClosing::Flush() {
    WaitUntilIdle();
    if (all_keyframes_.empty() || !cur_kf_) {
        return;
    }

    // Run one final loop check on the last keyframe (ignoring cooldown/backpressure)
    // unless it already closed a loop, and ensure the pose graph is freshly optimized before map export.
    candidates_.clear();
    if (last_loop_kf_ != cur_kf_) {
        DetectLoopCandidates(true);
        ComputeLoopCandidates();
    }
    if (!candidates_.empty() || (has_pending_opt_ && !edge_loops_.empty())) {
        PoseOptimization(false, true);
    }
}

void LoopClosing::DetectLoopCandidates(bool ignore_cooldown) {
    candidates_.clear();

    auto& kfs_mapping = all_keyframes_;

    bool origin_return = false;
    if (!kfs_mapping.empty() && static_cast<int>(cur_kf_->GetID()) >= options_.closest_id_th_) {
        const double d0 =
            (kfs_mapping.front()->GetOptPose().translation() - cur_kf_->GetOptPose().translation()).head<2>().norm();
        const bool origin_cooled =
            !last_origin_loop_kf_ || static_cast<int>(cur_kf_->GetID() - last_origin_loop_kf_->GetID()) > options_.loop_kf_gap_;
        if (d0 < 3.5 && origin_cooled) {
            origin_return = true;
        }
    }

    if (!ignore_cooldown && !origin_return) {
        if (last_loop_kf_ && static_cast<int>(cur_kf_->GetID() - last_loop_kf_->GetID()) <= options_.loop_kf_gap_) {
            LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetID();
            return;
        }
        if (last_attempt_kf_ && static_cast<int>(cur_kf_->GetID() - last_attempt_kf_->GetID()) < options_.loop_retry_kf_gap_) {
            return;
        }
    }

    struct ScoredCandidate {
        double dist2d;
        int id_gap;
        LoopCandidate cand;
    };
    std::vector<ScoredCandidate> long_range;
    std::vector<ScoredCandidate> short_range;

    for (auto kf : kfs_mapping) {
        const int id_gap = abs(int(cur_kf_->GetID() - kf->GetID()));
        if (id_gap < options_.closest_id_th_) {
            /// 在同一条轨迹中，如果间隔太近，就不考虑回环
            break;
        }

        Vec3d dt = kf->GetOptPose().translation() - cur_kf_->GetOptPose().translation();
        double t2d = dt.head<2>().norm();  // x-y distance
        double range_th = std::min(options_.max_range_, 32.0);

        if (t2d < range_th) {
            LoopCandidate c(kf->GetID(), cur_kf_->GetID());
            c.Tij_ = kf->GetOptPose().inverse() * cur_kf_->GetOptPose();

            if (id_gap >= 50) {
                long_range.push_back({t2d, id_gap, c});
            } else {
                short_range.push_back({t2d, id_gap, c});
            }
        }
    }

    auto by_dist = [](const ScoredCandidate& a, const ScoredCandidate& b) { return a.dist2d < b.dist2d; };
    std::sort(long_range.begin(), long_range.end(), by_dist);
    std::sort(short_range.begin(), short_range.end(), by_dist);

    // Non-maximum suppression by min_id_interval_ AFTER sorting by distance so we always
    // test the true local distance minimum rather than the first frame entering range_th.
    auto far_enough_in_id = [&](const LoopCandidate& cand) {
        for (const auto& chosen : candidates_) {
            if (abs(int(cand.idx1_) - int(chosen.idx1_)) <= options_.min_id_interval_) {
                return false;
            }
        }
        return true;
    };

    // Always prioritize genuine long-range revisits (id_gap >= 50) over nearby
    // short-range trajectory neighbors, so trivial local edges never crowd out
    // or lock out real loop closures via loop_kf_gap cooldown.
    const size_t max_candidates = options_.online_mode_ ? 1 : 2;
    for (const auto& sc : long_range) {
        if (candidates_.size() >= max_candidates) break;
        if (far_enough_in_id(sc.cand)) {
            candidates_.emplace_back(sc.cand);
        }
    }
    if (candidates_.empty()) {
        // Only fall back to short-range candidates when no long-range revisit is in range,
        // and require close 2D proximity (< 15m).
        for (const auto& sc : short_range) {
            if (sc.dist2d < 15.0 && candidates_.size() < 1 && far_enough_in_id(sc.cand)) {
                candidates_.emplace_back(sc.cand);
            }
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
    // 保存成功的候选 — keep at most the single highest-scoring verified loop per keyframe
    // so two conflicting candidates at the same keyframe never fight in the same solve.
    std::vector<LoopCandidate> succ_candidates;
    for (const auto& lc : candidates_) {
        LOG(INFO) << "candi " << lc.idx1_ << ", " << lc.idx2_ << " s: " << lc.ndt_score_;
        if (lc.ndt_score_ > options_.ndt_score_th_) {
            succ_candidates.emplace_back(lc);
        }
    }
    if (succ_candidates.size() > 1) {
        auto best_it = std::max_element(succ_candidates.begin(), succ_candidates.end(),
                                        [](const LoopCandidate& a, const LoopCandidate& b) {
                                            return a.ndt_score_ < b.ndt_score_;
                                        });
        LoopCandidate best = *best_it;
        succ_candidates.clear();
        succ_candidates.push_back(best);
    }

    if (options_.verbose_) {
        LOG(INFO) << "success: " << succ_candidates.size() << "/" << candidates_.size();
    }

    candidates_.swap(succ_candidates);
}

void LoopClosing::ComputeForCandidate(lightning::LoopCandidate& c) {
    LOG(INFO) << "aligning " << c.idx1_ << " with " << c.idx2_;
    auto kf1 = all_keyframes_.at(c.idx1_), kf2 = all_keyframes_.at(c.idx2_);

    // Build both target (kf1) and source (kf2) submaps in their respective local
    // keyframe coordinate frames using short-window local LIO relative poses.
    // This eliminates long-window LIO drift and keeps target/source symmetric for Z alignment.
    auto build_local_submap = [this](int center_id, int half_window, int step) -> CloudPtr {
        CloudPtr submap(new PointCloudType);
        const SE3 T_center_inv = all_keyframes_.at(center_id)->GetLIOPose().inverse();
        for (int idx = -half_window; idx <= half_window; idx += step) {
            int id = center_id + idx;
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

    auto submap_kf1 = build_local_submap(static_cast<int>(kf1->GetID()), 12, 2);
    auto submap_kf2 = build_local_submap(static_cast<int>(kf2->GetID()), 8, 2);

    if (submap_kf1->empty() || submap_kf2->empty()) {
        c.ndt_score_ = 0;
        return;
    }

    // Initialize NDT in kf1's local frame using the latest optimized pose (OptPose).
    // Only zero out initial Z offset when vertical drift exceeds 1.5m; preserve XY
    // so distinct parallel roads or corners are never falsely teleported together.
    const SE3 T12_opt = kf1->GetOptPose().inverse() * kf2->GetOptPose();
    SE3 T12_init = T12_opt;
    const bool z_leveled = (std::abs(T12_init.translation().z()) > 1.5);
    if (z_leveled) {
        Vec3d t_init = T12_init.translation();
        t_init.z() = 0.0;
        T12_init = SE3(T12_init.so3(), t_init);
    }
    Mat4f T12 = T12_init.matrix().cast<float>();

    CloudPtr output(new PointCloudType);
    std::vector<double> res;
    if (T12_init.translation().head<2>().norm() > 5.0 || std::abs(T12_opt.translation().z()) > 0.8) {
        res = {8.0, 4.0, 2.0, 1.0};
    } else {
        res = {4.0, 2.0, 1.0};
    }

    CloudPtr rough_map1, rough_map2;
    bool converged = false;
    double best_fine_score = 0.0;

    for (auto& r : res) {
        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        ndt.setTransformationEpsilon(r <= 1.0 ? 0.01 : 0.03);
        ndt.setStepSize(0.5);
        ndt.setMaximumIterations(r <= 1.0 ? 30 : 25);

        ndt.setResolution(r);
        rough_map1 = VoxelGrid(submap_kf1, static_cast<float>(std::max(0.25, r * 0.25)));
        rough_map2 = VoxelGrid(submap_kf2, static_cast<float>(std::max(0.25, r * 0.25)));
        if (rough_map1->size() < 20 || rough_map2->size() < 20) {
            c.ndt_score_ = 0;
            return;
        }
        ndt.setInputTarget(rough_map1);
        ndt.setInputSource(rough_map2);

        ndt.align(*output, T12);
        T12 = ndt.getFinalTransformation();
        converged = ndt.hasConverged();
        const double sc_r = ndt.getTransformationProbability();
        if (r <= 2.0 && std::isfinite(sc_r)) {
            best_fine_score = std::max(best_fine_score, sc_r);
        }
        c.ndt_score_ = sc_r;
    }
    if (best_fine_score > c.ndt_score_) {
        c.ndt_score_ = best_fine_score;
    }

    Mat4d T = T12.cast<double>();
    if (!converged || !T.allFinite() || !std::isfinite(c.ndt_score_)) {
        c.ndt_score_ = 0;
        return;
    }

    Quatd q(T.block<3, 3>(0, 0));
    q.normalize();
    Vec3d t = T.block<3, 1>(0, 3);
    SE3 T12_est(q, t);

    // Geometric sanity check relative to Z-leveled initial guess:
    SE3 delta = T12_init.inverse() * T12_est;
    double delta_xy = delta.translation().head<2>().norm();
    double delta_z = std::abs(T12_opt.translation().z() - T12_est.translation().z());
    double delta_r_deg = delta.so3().log().norm() * 180.0 / M_PI;
    // Bound allowed XY jump by accumulated travel since the last accepted loop closure
    // (~8 cm/KF + 2.5 m margin, capped at 16 m for first/long-range closures) so flat-facade
    // 1D sliding false positives immediately after a recent loop are rejected cleanly.
    const int kfs_since_loop =
        last_loop_kf_ ? std::max(0, static_cast<int>(c.idx2_) - static_cast<int>(last_loop_kf_->GetID()))
                      : static_cast<int>(c.idx2_);
    const double max_dxy = std::min(16.0, 2.5 + 0.12 * kfs_since_loop);
    const double max_dr = (c.idx1_ < 15) ? 15.0 : std::min(9.0, 3.5 + 0.04 * kfs_since_loop);
    if (delta_xy > max_dxy || delta_z > 15.0 || delta_r_deg > max_dr) {
        LOG(WARNING) << "lc reject candidate " << c.idx1_ << "->" << c.idx2_
                     << " due to large correction: dxy=" << delta_xy << " m (max=" << max_dxy
                     << "), dz=" << delta_z << " m, dr=" << delta_r_deg << " deg (max=" << max_dr
                     << "), s=" << c.ndt_score_;
        c.ndt_score_ = 0;
        return;
    }

    // Verify 3D overlap and refine with plane-to-plane GICP only if it strictly
    // improves geometric overlap without drifting into surrounding foliage.
    if (c.ndt_score_ > options_.ndt_score_th_ && !output->empty() && !rough_map1->empty()) {
        pcl::KdTreeFLANN<PointType> kdtree;
        kdtree.setInputCloud(rough_map1);
        auto eval_overlap_on = [](const pcl::KdTreeFLANN<PointType>& tree, const CloudPtr& aligned, float max_d2) {
            std::vector<int> nn_idx(1);
            std::vector<float> nn_dist2(1);
            const size_t total = aligned->size();
            const size_t stride = std::max<size_t>(1, total / 800);
            size_t checked = 0, inliers = 0;
            double sum_dist = 0.0;
            for (size_t i = 0; i < total; i += stride) {
                ++checked;
                if (tree.nearestKSearch(aligned->points[i], 1, nn_idx, nn_dist2) > 0 && nn_dist2[0] <= max_d2) {
                    ++inliers;
                    sum_dist += std::sqrt(nn_dist2[0]);
                }
            }
            const double inl = checked > 0 ? static_cast<double>(inliers) / checked : 0.0;
            const double md = inliers > 0 ? sum_dist / inliers : 99.0;
            return std::make_pair(inl, md);
        };

        auto [inlier_ratio, mean_dist] = eval_overlap_on(kdtree, output, 0.64f);
        double gicp_dt = 0.0, gicp_dz = 0.0, gicp_dr = 0.0;
        bool gicp_accepted = false;

        // Refine promising candidates with plane-to-plane GICP on tight, low-drift
        // local submaps (+-6 / +-4 KFs, step=1, 0.20m voxel) so long-window LIO pitch
        // or curvature never biases the Z / roll / pitch alignment at (kf1, kf2).
        if (inlier_ratio >= 0.45 && rough_map1->size() >= 100 && rough_map2->size() >= 100) {
            auto fine_sub1 = build_local_submap(static_cast<int>(kf1->GetID()), 6, 1);
            auto fine_sub2 = build_local_submap(static_cast<int>(kf2->GetID()), 4, 1);
            CloudPtr fine_map1 = VoxelGrid(fine_sub1, 0.20f);
            CloudPtr fine_map2 = VoxelGrid(fine_sub2, 0.20f);
            if (fine_map1->size() >= 100 && fine_map2->size() >= 100) {
                pcl::KdTreeFLANN<PointType> fine_tree;
                fine_tree.setInputCloud(fine_map1);
                CloudPtr fine_init(new PointCloudType);
                pcl::transformPointCloud(*fine_map2, *fine_init, T12);
                auto [base_tinl, base_tmd] = eval_overlap_on(fine_tree, fine_init, 0.25f);

                pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
                gicp.setMaxCorrespondenceDistance(0.6);
                gicp.setMaximumIterations(25);
                gicp.setTransformationEpsilon(1e-4);
                gicp.setEuclideanFitnessEpsilon(1e-4);
                gicp.setCorrespondenceRandomness(15);
                gicp.setInputTarget(fine_map1);
                gicp.setInputSource(fine_map2);
                CloudPtr gicp_out(new PointCloudType);
                gicp.align(*gicp_out, T12);
                Mat4d T_g = gicp.getFinalTransformation().cast<double>();
                if (gicp.hasConverged() && T_g.allFinite()) {
                    Quatd qg(T_g.block<3, 3>(0, 0));
                    qg.normalize();
                    SE3 T12_g(qg, T_g.block<3, 1>(0, 3));
                    const SE3 g_step = T12_est.inverse() * T12_g;
                    const double step_t = g_step.translation().norm();
                    const double step_r = g_step.so3().log().norm() * 180.0 / M_PI;
                    if (step_t < 0.28 && step_r < 2.2) {
                        auto [g_tinl, g_tmd] = eval_overlap_on(fine_tree, gicp_out, 0.25f);
                        if (g_tmd <= base_tmd + 0.008 && g_tinl >= base_tinl - 0.02) {
                            CloudPtr rough_g(new PointCloudType);
                            pcl::transformPointCloud(*rough_map2, *rough_g, T_g.cast<float>());
                            auto [g_inl, g_md] = eval_overlap_on(kdtree, rough_g, 0.64f);
                            gicp_accepted = true;
                            gicp_dt = step_t;
                            gicp_dz = T12_g.translation().z() - T12_est.translation().z();
                            gicp_dr = step_r;
                            T12_est = T12_g;
                            output = rough_g;
                            inlier_ratio = g_inl;
                            mean_dist = g_md;
                            delta = T12_init.inverse() * T12_est;
                            delta_xy = delta.translation().head<2>().norm();
                            delta_z = std::abs(T12_opt.translation().z() - T12_est.translation().z());
                            delta_r_deg = delta.so3().log().norm() * 180.0 / M_PI;
                        }
                    }
                }
            }
        }

        LOG(INFO) << "lc verify " << c.idx1_ << "->" << c.idx2_
                  << " s=" << c.ndt_score_ << " inlier=" << inlier_ratio
                  << " mean_d=" << mean_dist << " dxy=" << delta_xy
                  << " dz=" << delta_z << " dr=" << delta_r_deg
                  << " gicp_dt=" << gicp_dt << " gicp_dz=" << gicp_dz << " gicp_dr=" << gicp_dr;
        const bool large_corr = (delta_r_deg > 4.0 || delta_xy > 8.0);
        const bool is_origin = (c.idx1_ < 15);
        const double min_score = is_origin ? std::max(options_.ndt_score_th_, 0.80)
                                           : (large_corr ? std::max(options_.ndt_score_th_, 0.85)
                                                         : std::max(options_.ndt_score_th_, 0.80));
        const double min_inlier = is_origin ? 0.58 : (large_corr ? 0.78 : 0.76);
        const double max_mean_d = is_origin ? 0.30 : (large_corr ? 0.235 : 0.24);
        const bool need_gicp_confirm =
            (large_corr && !is_origin && !gicp_accepted) ||
            (large_corr && is_origin && !gicp_accepted && c.ndt_score_ < 1.5);
        if (c.ndt_score_ < min_score || inlier_ratio < min_inlier || mean_dist > max_mean_d || need_gicp_confirm) {
            LOG(WARNING) << "lc reject candidate " << c.idx1_ << "->" << c.idx2_
                         << " low 3D overlap: s=" << c.ndt_score_
                         << " inlier=" << inlier_ratio << " mean_d=" << mean_dist;
            c.ndt_score_ = 0;
            return;
        }
    }

    c.Tij_ = T12_est;
}

void LoopClosing::PoseOptimization(bool add_vertex, bool force_optimize) {
    if (add_vertex) {
        auto v = std::make_shared<miao::VertexSE3>();
        v->SetId(cur_kf_->GetID());
        SE3 init_est = cur_kf_->GetOptPose();
        if (last_kf_) {
            const SE3 delta = last_kf_->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
            init_est = last_kf_->GetOptPose() * delta;
            cur_kf_->SetOptPose(init_est);
        }
        v->SetEstimate(init_est);
        if (cur_kf_->GetID() == 0) {
            // Anchor the gauge freedom at the first keyframe.
            v->SetFixed(true);
        }

        optimizer_->AddVertex(v);
        kf_vert_.emplace_back(v);

        /// 上一个关键帧的运动约束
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
    }

    /// 回环的约束
    for (auto& c : candidates_) {
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(c.idx1_));
        e->SetVertex(1, optimizer_->GetVertex(c.idx2_));
        e->SetMeasurement(c.Tij_);

        // Scale loop information smoothly with NDT confidence, and scale the Cauchy
        // outlier threshold proportionally so higher-confidence loops are not falsely rejected.
        const double score_ratio = c.ndt_score_ / std::max(options_.ndt_score_th_, 0.1);
        const double weight = std::min(2.5, std::max(1.0, score_ratio));
        e->SetInformation(info_loops_ * weight);

        auto rk = std::make_shared<miao::RobustKernelCauchy>();
        rk->SetDelta(std::max(options_.rk_loop_th_, 120.0) * weight);
        e->SetRobustKernel(rk);

        optimizer_->AddEdge(e);
        edge_loops_.emplace_back(e);
    }

    if (optimizer_->GetEdges().empty()) {
        return;
    }

    // Avoid redundant full-graph solves on pure odometry trees (which are already exact),
    // and throttle periodic solves when no new loop edges were added.
    const bool has_new_loops = !candidates_.empty();
    if (!force_optimize && !has_new_loops) {
        if (edge_loops_.empty()) {
            return;
        }
        if (!options_.optimize_on_every_keyframe_ || (cur_kf_->GetID() % 10 != 0)) {
            has_pending_opt_ = true;
            return;
        }
    }

    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);

    std::vector<SE3> before_solve;
    before_solve.reserve(kf_vert_.size());
    for (const auto& vertex : kf_vert_) before_solve.push_back(vertex->Estimate());
    optimizer_->Optimize(40);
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
            LOG(WARNING) << "lc outlier edge " << e->GetVertex(0)->GetId() << "->" << e->GetVertex(1)->GetId()
                         << " chi2=" << e->Chi2() << " > delta=" << e->GetRobustKernel()->Delta();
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
        if (e->Level() == 0 && e->GetVertex(1)->GetId() == static_cast<int>(cur_kf_->GetID())) {
            last_loop_kf_ = cur_kf_;
            if (e->GetVertex(0)->GetId() <= 2) {
                last_origin_loop_kf_ = cur_kf_;
            }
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
    has_pending_opt_ = false;

    if (loop_cb_) {
        loop_cb_();
    }

    LOG(INFO) << "optimize finished, loops: " << edge_loops_.size();
}

}  // namespace lightning
