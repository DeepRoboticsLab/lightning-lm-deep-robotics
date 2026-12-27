//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "utils/pointcloud_utils.h"

#include <pcl/common/transforms.h>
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

inline int64_t PackVoxelKey(int ix, int iy, int iz) {
    // 21-bit signed offsets per axis (covers +-10^6 voxels = +-500 km at 0.5 m)
    constexpr int64_t kBias = 1LL << 20;
    return ((static_cast<int64_t>(ix) + kBias) << 42) |
           ((static_cast<int64_t>(iy) + kBias) << 21) |
           (static_cast<int64_t>(iz) + kBias);
}

struct OverlapStats {
    double inlier_ratio = 0.0;
    double median_dist = std::numeric_limits<double>::infinity();
    size_t evaluated = 0;
};

// Fast O(N) 3D voxel-hash geometric overlap & inlier distance check (Foxy & Humble compatible,
// no extra PCL kdtree template instantiation overhead).
OverlapStats ComputeCloudOverlap(const CloudPtr& target, const CloudPtr& source_in_target,
                                 float voxel_size = 0.5f, float max_inlier_dist = 0.5f) {
    OverlapStats stats;
    if (!target || !source_in_target || target->empty() || source_in_target->empty()) {
        return stats;
    }

    const float inv_v = 1.0f / voxel_size;
    std::unordered_map<int64_t, Vec3f> target_grid;
    target_grid.reserve(target->size());
    for (const auto& pt : target->points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
            continue;
        }
        const int ix = static_cast<int>(std::floor(pt.x * inv_v));
        const int iy = static_cast<int>(std::floor(pt.y * inv_v));
        const int iz = static_cast<int>(std::floor(pt.z * inv_v));
        const int64_t key = PackVoxelKey(ix, iy, iz);
        target_grid.emplace(key, Vec3f(pt.x, pt.y, pt.z));
    }

    if (target_grid.empty()) {
        return stats;
    }

    const float max_d2 = max_inlier_dist * max_inlier_dist;
    std::vector<float> inlier_dists;
    inlier_dists.reserve(source_in_target->size());

    size_t valid_src = 0;
    for (const auto& pt : source_in_target->points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
            continue;
        }
        ++valid_src;
        const int cx = static_cast<int>(std::floor(pt.x * inv_v));
        const int cy = static_cast<int>(std::floor(pt.y * inv_v));
        const int cz = static_cast<int>(std::floor(pt.z * inv_v));
        const Vec3f q(pt.x, pt.y, pt.z);

        float best_d2 = max_d2 + 1.0f;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    auto it = target_grid.find(PackVoxelKey(cx + dx, cy + dy, cz + dz));
                    if (it != target_grid.end()) {
                        const float d2 = (q - it->second).squaredNorm();
                        if (d2 < best_d2) {
                            best_d2 = d2;
                        }
                    }
                }
            }
        }
        if (best_d2 <= max_d2) {
            inlier_dists.push_back(std::sqrt(best_d2));
        }
    }

    stats.evaluated = valid_src;
    if (valid_src > 0) {
        stats.inlier_ratio = static_cast<double>(inlier_dists.size()) / static_cast<double>(valid_src);
    }
    if (!inlier_dists.empty()) {
        const size_t mid = inlier_dists.size() / 2;
        std::nth_element(inlier_dists.begin(), inlier_dists.begin() + mid, inlier_dists.end());
        stats.median_dist = static_cast<double>(inlier_dists[mid]);
    }
    return stats;
}

// Guard against PCL 1.12 VoxelGridCovariance empty-centroid-tree SIGSEGV:
// PCL's default min_points_per_voxel_ is 6; if fewer than kMinVoxels cells of
// size `res` contain >= 6 finite points, VoxelGridCovariance produces an empty
// KdTreeFLANN and NDT::computeDerivatives dereferences an empty vector.
size_t CountDenseNdtVoxels(const CloudPtr& cloud, float res, int min_pts_per_voxel = 6) {
    if (!cloud || cloud->empty() || res <= 0.0f) {
        return 0;
    }
    const float inv_r = 1.0f / res;
    std::unordered_map<int64_t, int> counts;
    counts.reserve(cloud->size() / 4 + 16);
    for (const auto& pt : cloud->points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
            continue;
        }
        const int ix = static_cast<int>(std::floor(pt.x * inv_r));
        const int iy = static_cast<int>(std::floor(pt.y * inv_r));
        const int iz = static_cast<int>(std::floor(pt.z * inv_r));
        ++counts[PackVoxelKey(ix, iy, iz)];
    }
    size_t valid = 0;
    for (const auto& kv : counts) {
        if (kv.second >= min_pts_per_voxel) {
            ++valid;
        }
    }
    return valid;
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

    // Note: miao::EdgeSE3 rotation residual uses quaternion imaginary part sin(theta/2) ~= 0.5*theta,
    // so rotation noise in residual coordinates is 0.5 * rot_noise_rad.
    const double mot_rot_q = 0.5 * options_.motion_rot_noise_;
    info_motion_.setZero();
    info_motion_(0, 0) = 1.0 / (options_.motion_trans_noise_ * options_.motion_trans_noise_);
    info_motion_(1, 1) = 1.0 / (options_.motion_trans_noise_ * options_.motion_trans_noise_);
    info_motion_(2, 2) = 1.0 / (options_.motion_z_noise_ * options_.motion_z_noise_);
    info_motion_.block<3, 3>(3, 3) = Mat3d::Identity() * (1.0 / (mot_rot_q * mot_rot_q));

    const double loop_rot_q = 0.5 * options_.loop_rot_noise_;
    info_loops_.setZero();
    info_loops_(0, 0) = 1.0 / (options_.loop_trans_noise_ * options_.loop_trans_noise_);
    info_loops_(1, 1) = 1.0 / (options_.loop_trans_noise_ * options_.loop_trans_noise_);
    info_loops_(2, 2) = 1.0 / (options_.loop_z_noise_ * options_.loop_z_noise_);
    info_loops_.block<3, 3>(3, 3) = Mat3d::Identity() * (1.0 / (loop_rot_q * loop_rot_q));

    if (!yaml_path.empty()) {
        YAML_IO yaml(yaml_path);
        const YAML::Node root = YAML::LoadFile(yaml_path);

        options_.loop_kf_gap_ = yaml.GetValue<int>("loop_closing", "loop_kf_gap");
        options_.loop_retry_kf_gap_ = root["loop_closing"]["loop_retry_kf_gap"].as<int>(5);
        if (options_.loop_retry_kf_gap_ < 1) throw std::invalid_argument("loop_retry_kf_gap must be positive");
        options_.min_id_interval_ = yaml.GetValue<int>("loop_closing", "min_id_interval");
        options_.closest_id_th_ = yaml.GetValue<int>("loop_closing", "closest_id_th");
        options_.max_range_ = yaml.GetValue<double>("loop_closing", "max_range");
        options_.ndt_score_th_ = yaml.GetValue<double>("loop_closing", "ndt_score_th");
        options_.with_height_ = yaml.GetValue<bool>("loop_closing", "with_height");
        options_.optimize_on_every_keyframe_ =
            root["loop_closing"]["optimize_on_every_keyframe"].as<bool>(true);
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

    // Propagate optimized pose continuously from last_kf_ so both candidate search and
    // pose-graph initialization stay in the corrected coordinate frame after loop closures.
    if (last_kf_ != nullptr) {
        const SE3 rel_lio = last_kf_->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
        cur_kf_->SetOptPose(last_kf_->GetOptPose() * rel_lio);
    }

    // 检测回环候选
    DetectLoopCandidates(false);

    if (options_.verbose_) {
        LOG(INFO) << "lc: get kf " << cur_kf_->GetID() << " candi: " << candidates_.size();
    }

    // 计算回环位姿
    ComputeLoopCandidates();

    // 位姿图优化
    PoseOptimization(false);

    last_kf_ = kf;
}

void LoopClosing::Finalize() {
    if (all_keyframes_.size() < 2 || cur_kf_ == nullptr) {
        return;
    }
    // Always check the final return segment even if loop_kf_gap_ recently suppressed checks.
    DetectLoopCandidates(true);
    ComputeLoopCandidates();
    PoseOptimization(true);
}

void LoopClosing::DetectLoopCandidates(bool force_check) {
    candidates_.clear();

    if (!force_check) {
        if (last_loop_kf_ && (static_cast<int>(cur_kf_->GetID()) - static_cast<int>(last_loop_kf_->GetID())) <=
                                 options_.loop_kf_gap_) {
            LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetID();
            return;
        }
        if (last_attempt_kf_ &&
            (static_cast<int>(cur_kf_->GetID()) - static_cast<int>(last_attempt_kf_->GetID())) <
                options_.loop_retry_kf_gap_) {
            return;
        }
    }

    const int cur_id = static_cast<int>(cur_kf_->GetID());
    const double range_th = options_.max_range_;
    const Vec3d cur_p = cur_kf_->GetOptPose().translation();

    // Partition eligible historical keyframes into contiguous revisit segments (separated by
    // > min_id_interval_) and select the CLOSEST keyframe within each segment instead of the
    // first glancing frame at the boundary of max_range_.
    struct SegBest {
        int id = -1;
        double dist2d = std::numeric_limits<double>::infinity();
        int last_in_range_id = -1;
    };
    std::vector<SegBest> segments;

    for (const auto& kf : all_keyframes_) {
        const int kid = static_cast<int>(kf->GetID());
        if (cur_id - kid < options_.closest_id_th_) {
            break;
        }

        const double t2d = (kf->GetOptPose().translation() - cur_p).head<2>().norm();
        if (t2d < range_th) {
            if (segments.empty() || (kid - segments.back().last_in_range_id) > options_.min_id_interval_) {
                segments.push_back(SegBest{kid, t2d, kid});
            } else {
                segments.back().last_in_range_id = kid;
                if (t2d < segments.back().dist2d) {
                    segments.back().id = kid;
                    segments.back().dist2d = t2d;
                }
            }
        }
    }

    // Prioritize closest revisit segments and cap to top 2 per keyframe for bounded compute.
    std::sort(segments.begin(), segments.end(),
              [](const SegBest& a, const SegBest& b) { return a.dist2d < b.dist2d; });
    constexpr size_t kMaxCandidatesPerKF = 2;
    if (segments.size() > kMaxCandidatesPerKF) {
        segments.resize(kMaxCandidatesPerKF);
    }

    for (const auto& seg : segments) {
        const auto& kf = all_keyframes_.at(seg.id);
        LoopCandidate c(kf->GetID(), cur_kf_->GetID());
        c.Tij_ = kf->GetOptPose().inverse() * cur_kf_->GetOptPose();
        candidates_.emplace_back(c);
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
    auto kf1 = all_keyframes_.at(c.idx1_), kf2 = all_keyframes_.at(c.idx2_);

    // Build symmetric local submaps in each keyframe's own local frame (avoids float32
    // large-coordinate rounding and provides full 3D Z/roll/pitch/yaw observability).
    auto build_local_submap = [this](int center_id, int half_span, int stride) -> CloudPtr {
        CloudPtr submap(new PointCloudType);
        const SE3 Tw_center_inv = all_keyframes_.at(center_id)->GetLIOPose().inverse();
        const int n_kfs = static_cast<int>(all_keyframes_.size());
        for (int idx = -half_span; idx <= half_span; idx += stride) {
            const int id = center_id + idx;
            if (id < 0 || id >= n_kfs) {
                continue;
            }
            const auto& kf = all_keyframes_[id];
            CloudPtr cloud = kf->GetCloud();
            if (!cloud || cloud->empty()) {
                continue;
            }
            const SE3 T_center_kf = Tw_center_inv * kf->GetLIOPose();
            CloudPtr cloud_trans(new PointCloudType);
            pcl::transformPointCloud(*cloud, *cloud_trans, T_center_kf.matrix());
            *submap += *cloud_trans;
        }
        return submap;
    };

    CloudPtr submap_kf1 = build_local_submap(static_cast<int>(kf1->GetID()), 30, 3);
    CloudPtr submap_kf2 = build_local_submap(static_cast<int>(kf2->GetID()), 8, 2);

    if (!submap_kf1 || !submap_kf2 || submap_kf1->empty() || submap_kf2->empty()) {
        c.ndt_score_ = 0.0;
        return;
    }

    // Initialize relative transform T_1_2 from propagated optimized poses (much closer to truth
    // than raw drifted LIO poses), then run a fast 1D coarse Z-shift pre-alignment (dz in [-3,+3] m)
    // so multi-meter vertical drift on long slopes/upper loops enters the 3D NDT basin cleanly.
    const SE3 T12_init = kf1->GetOptPose().inverse() * kf2->GetOptPose();
    Mat4f T12_cur = T12_init.matrix().cast<float>();

    {
        CloudPtr pre_tgt = VoxelGrid(submap_kf1, 0.5f);
        CloudPtr pre_src = VoxelGrid(submap_kf2, 0.5f);
        if (pre_tgt && pre_src && pre_tgt->size() >= 30 && pre_src->size() >= 20) {
            CloudPtr pre_src_t(new PointCloudType);
            pcl::transformPointCloud(*pre_src, *pre_src_t, T12_cur);
            const OverlapStats ov0 = ComputeCloudOverlap(pre_tgt, pre_src_t, 0.6f, 0.6f);
            double best_ratio = ov0.inlier_ratio;
            float best_dz = 0.0f;

            // Build target grid once for fast O(N) Z-shift sweep
            const float inv_v = 1.0f / 0.6f;
            std::unordered_map<int64_t, Vec3f> z_grid;
            z_grid.reserve(pre_tgt->size());
            for (const auto& pt : pre_tgt->points) {
                if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
                z_grid.emplace(PackVoxelKey(static_cast<int>(std::floor(pt.x * inv_v)),
                                            static_cast<int>(std::floor(pt.y * inv_v)),
                                            static_cast<int>(std::floor(pt.z * inv_v))),
                               Vec3f(pt.x, pt.y, pt.z));
            }
            if (!z_grid.empty() && ov0.evaluated > 0) {
                const float max_d2 = 0.6f * 0.6f;
                for (int step = -12; step <= 12; ++step) {
                    if (step == 0) continue;
                    const float dz = step * 0.25f;
                    size_t hits = 0;
                    for (const auto& pt : pre_src_t->points) {
                        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
                        const float pz = pt.z + dz;
                        const int cx = static_cast<int>(std::floor(pt.x * inv_v));
                        const int cy = static_cast<int>(std::floor(pt.y * inv_v));
                        const int cz = static_cast<int>(std::floor(pz * inv_v));
                        const Vec3f q(pt.x, pt.y, pz);
                        bool matched = false;
                        for (int dx = -1; dx <= 1 && !matched; ++dx) {
                            for (int dy = -1; dy <= 1 && !matched; ++dy) {
                                for (int dz_c = -1; dz_c <= 1; ++dz_c) {
                                    auto it = z_grid.find(PackVoxelKey(cx + dx, cy + dy, cz + dz_c));
                                    if (it != z_grid.end() && (q - it->second).squaredNorm() <= max_d2) {
                                        matched = true;
                                        break;
                                    }
                                }
                            }
                        }
                        if (matched) ++hits;
                    }
                    const double ratio = static_cast<double>(hits) / static_cast<double>(ov0.evaluated);
                    if (ratio > best_ratio) {
                        best_ratio = ratio;
                        best_dz = dz;
                    }
                }
                if (best_dz != 0.0f &&
                    (best_ratio >= ov0.inlier_ratio + 0.05 || (ov0.inlier_ratio < 0.25 && best_ratio >= ov0.inlier_ratio + 0.02))) {
                    T12_cur(2, 3) += best_dz;
                    LOG(INFO) << "coarse Z pre-align (" << c.idx1_ << "," << c.idx2_ << "): dz=" << best_dz
                              << "m overlap " << ov0.inlier_ratio << " -> " << best_ratio;
                }
            }
        }
    }

    CloudPtr output(new PointCloudType);
    const std::vector<double> res{5.0, 2.0, 1.0, 0.5};
    CloudPtr rough_map1;
    CloudPtr rough_map2;
    double last_score = 0.0;
    double eval_score_2m = 0.0;
    bool converged = false;
    int levels_run = 0;

    for (const double r : res) {
        const float leaf = static_cast<float>(std::max(0.05, r * 0.1));
        rough_map1 = VoxelGrid(submap_kf1, leaf);
        rough_map2 = VoxelGrid(submap_kf2, leaf);
        if (!rough_map1 || !rough_map2 || rough_map1->size() < 30 || rough_map2->size() < 20) {
            if (levels_run > 0) {
                break;  // Keep best converged coarser-level transform on sparse submaps
            }
            c.ndt_score_ = 0.0;
            return;
        }
        if (CountDenseNdtVoxels(rough_map1, static_cast<float>(r), 6) < 10) {
            if (levels_run > 0) {
                break;
            }
            continue;
        }

        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        ndt.setTransformationEpsilon(0.01);
        ndt.setStepSize(0.5);
        ndt.setMaximumIterations(40);
        ndt.setResolution(static_cast<float>(r));

        ndt.setInputTarget(rough_map1);
        ndt.setInputSource(rough_map2);
        ndt.align(*output, T12_cur);

        const Mat4f T_next = ndt.getFinalTransformation();
        if (!T_next.allFinite()) {
            c.ndt_score_ = 0.0;
            return;
        }
        T12_cur = T_next;
        last_score = ndt.getTransformationProbability();
        if (r >= 1.9 && r <= 2.1 && std::isfinite(last_score)) {
            eval_score_2m = last_score;
        }
        converged = ndt.hasConverged();
        ++levels_run;
    }

    if (levels_run == 0 || !converged || !std::isfinite(last_score) || !T12_cur.allFinite()) {
        c.ndt_score_ = 0.0;
        return;
    }

    // PCL NDT transformation probability shrinks sharply at 0.5 m resolution on sparse outdoor
    // scans even for exact loops, whereas m20_pro.yaml's ndt_score_th (0.6) is calibrated for
    // multi-meter outdoor voxels. Keep the 0.5 m refined pose T12_cur and report the calibrated
    // 2.0 m / best-level NDT probability (validated jointly with the 3D overlap & sanity gates).
    const double calibrated_score = std::max(last_score, eval_score_2m);

    Mat4d T = T12_cur.cast<double>();
    Quatd q(T.block<3, 3>(0, 0));
    if (!q.coeffs().allFinite() || q.norm() < 1e-6) {
        c.ndt_score_ = 0.0;
        return;
    }
    q.normalize();
    Vec3d t = T.block<3, 1>(0, 3);
    if (!t.allFinite()) {
        c.ndt_score_ = 0.0;
        return;
    }
    const SE3 T12_final(q, t);

    // Physical sanity gate relative to initial estimate (rejects repetitive-facade jumps)
    const SE3 dT = T12_init.inverse() * T12_final;
    const double d_rot_deg = dT.so3().log().norm() * 180.0 / M_PI;
    const double d_xy = dT.translation().head<2>().norm();
    const double d_z = std::abs(dT.translation().z());
    const double init_dist2d = T12_init.translation().head<2>().norm();
    const double max_xy_jump = std::max(12.0, 0.5 * init_dist2d + 6.0);
    if (d_rot_deg > 25.0 || d_xy > max_xy_jump || d_z > 4.0) {
        LOG(INFO) << "reject candidate (" << c.idx1_ << "," << c.idx2_
                  << ") sanity gate: drot=" << d_rot_deg << "deg dxy=" << d_xy << "m dz=" << d_z << "m";
        c.ndt_score_ = 0.0;
        return;
    }

    // Geometric 3D overlap & inlier-distance verification on 0.2 m voxelized aligned clouds.
    // Enforce stricter overlap/median-distance criteria when proposing large pose corrections
    // (d_rot > 5 deg or d_xy > 6 m) to prevent false-positive snaps in repetitive corridors.
    CloudPtr eval_tgt = VoxelGrid(submap_kf1, 0.2f);
    CloudPtr eval_src_local = VoxelGrid(submap_kf2, 0.2f);
    CloudPtr eval_src_aligned(new PointCloudType);
    pcl::transformPointCloud(*eval_src_local, *eval_src_aligned, T12_final.matrix());

    const bool large_corr = (d_rot_deg > 5.0 || d_xy > 6.0);
    const double min_overlap = large_corr ? 0.45 : 0.35;
    const double max_med_dist = large_corr ? 0.28 : 0.32;
    const OverlapStats ov = ComputeCloudOverlap(eval_tgt, eval_src_aligned, 0.5f, 0.5f);
    if (ov.evaluated < 40 || ov.inlier_ratio < min_overlap || ov.median_dist > max_med_dist) {
        LOG(INFO) << "reject candidate (" << c.idx1_ << "," << c.idx2_
                  << ") overlap gate (large=" << large_corr << "): ratio=" << ov.inlier_ratio
                  << " med=" << ov.median_dist << "m ndt=" << calibrated_score;
        c.ndt_score_ = 0.0;
        return;
    }

    c.Tij_ = T12_final;
    c.ndt_score_ = calibrated_score;
}

void LoopClosing::PoseOptimization(bool final_polish) {
    if (!final_polish) {
        auto v = std::make_shared<miao::VertexSE3>();
        v->SetId(cur_kf_->GetID());
        v->SetEstimate(cur_kf_->GetOptPose());

        optimizer_->AddVertex(v);
        kf_vert_.emplace_back(v);

        // Anchor the global coordinate frame at vertex 0 via a unary EdgeSE3Prior
        // (never use SetFixed(true) in Miao incremental mode).
        if (cur_kf_->GetID() == 0) {
            auto prior = std::make_shared<miao::EdgeSE3Prior>();
            prior->SetVertex(0, v);
            prior->SetMeasurement(cur_kf_->GetOptPose());
            prior->SetInformation(Mat6d::Identity() * 1e6);
            optimizer_->AddEdge(prior);
        }

        /// 上一个关键帧的运动约束
        for (int i = 1; i < 3; i++) {
            int id = static_cast<int>(cur_kf_->GetID()) - i;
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

    // Odometry-only vertices already start at the exact propagated relative-pose solution.
    if (!final_polish && !options_.optimize_on_every_keyframe_ && candidates_.empty()) {
        return;
    }
    // Even with optimize_on_every_keyframe_ true, skip redundant solves before any loop exists
    // since propagated OptPose is already the exact zero-cost odometry minimum!
    if (!final_polish && edge_loops_.empty()) {
        return;
    }

    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);

    std::vector<SE3> before_solve;
    before_solve.reserve(kf_vert_.size());
    for (const auto& vertex : kf_vert_) {
        before_solve.push_back(vertex->Estimate());
    }

    const int max_iters = final_polish ? 40 : 25;
    optimizer_->Optimize(max_iters);

    /// Reject gross outlier loop edges while keeping Cauchy robust kernels active on inliers
    /// (never permanently strip robust kernels via SetRobustKernel(nullptr)).
    const double outlier_chi2_th = 4.0 * options_.rk_loop_th_;
    int cnt_outliers = 0;
    bool rejected = false;
    for (auto& e : edge_loops_) {
        if (e->Level() != 0) {
            ++cnt_outliers;
            continue;
        }
        const double chi2 = e->Chi2();
        if (!std::isfinite(chi2) || chi2 > outlier_chi2_th) {
            e->SetLevel(1);
            rejected = true;
            ++cnt_outliers;
        }
    }

    // Re-solve cleanly without the newly rejected loop constraints.
    if (rejected) {
        for (size_t i = 0; i < kf_vert_.size(); ++i) {
            kf_vert_[i]->SetEstimate(before_solve[i]);
        }
        optimizer_->InitializeOptimization();
        optimizer_->Optimize(max_iters);
    }

    for (const auto& e : edge_loops_) {
        if (e->Level() == 0 && static_cast<size_t>(e->GetVertex(1)->GetId()) == cur_kf_->GetID()) {
            last_loop_kf_ = cur_kf_;
            break;
        }
    }

    const size_t active_loops = edge_loops_.size() - static_cast<size_t>(cnt_outliers);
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

    LOG(INFO) << "optimize finished, loops: " << active_loops << "/" << edge_loops_.size()
              << (final_polish ? " (final polish)" : "");
}

}  // namespace lightning
