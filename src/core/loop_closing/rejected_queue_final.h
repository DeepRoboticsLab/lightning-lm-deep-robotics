#pragma once
// Final verification of trigger queues that were not accepted online.
// Candidate NDT/GICP transforms are scored against an anchor +/-40 keyframe
// submap using query->anchor coverage, anchor->query reverse coverage,
// +/-40m-region coverage, frame support and point-to-plane residuals; then
// refined by point-to-plane ICP and returned for final pose-graph optimization.

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <glog/logging.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/ndt.h>

#include "common/keyframe.h"
#include "core/loop_closing/revisit_surface_final.h"
#include "utils/pointcloud_utils.h"

namespace lightning::rejected_queue_final {

struct Settings {
    double leaf = 0.42;
    double max_match_dist = 2.0;
    double inlier_dist = 1.0;
    double plane_inlier = 0.25;
    double overlap_dist = 0.80;      // q->anchor & anchor->q coverage radius (m)
    double region_radius = 40.0;     // anchor +/-40m region for region coverage
    int submap_half_kf = 40;         // anchor +/-40 keyframes submap
    int submap_stride = 4;
    int min_matches = 25;
    double min_inlier_ratio = 0.34;
    double min_overlap_q = 0.35;
    double min_overlap_t = 0.05;
    int min_frame_support = 2;
    double max_median = 0.25;
    double max_p90 = 0.80;
};

struct Job {
    int queue_id = -1;
    int frame_idx = -1;
    int hyp_id = -1;
    int a = -1, q = -1;
    bool coarse = false;          // spatial-anchor hypothesis: use coarse-to-fine ICP
    bool local_ndt = false;       // spatial-anchor hypothesis: local-anchor NDT coarse alignment
    SE3 ndt_T;
    bool has_gicp_T = false;
    SE3 gicp_T;
};

struct TargetSubmap {
    CloudPtr cloud;
    pcl::KdTreeFLANN<PointType> tree;
    std::vector<Vec3d, Eigen::aligned_allocator<Vec3d>> centers;
    std::vector<Vec3d, Eigen::aligned_allocator<Vec3d>> normals;
    std::vector<bool> valid;
    std::vector<int> frame_ids;
    int frames_used = 0;
};

struct Metrics {
    int matches = 0;
    int inliers = 0;
    int overlap_q_n = 0;
    int region_q_n = 0;
    int region_match_n = 0;
    int frame_support = 0;
    double overlap_q = 0.0;
    double inlier_ratio = 0.0;
    double median = 1e9;
    double p90 = 1e9;
    double region_overlap = 0.0;
};

struct Result {
    int queue_id = -1;
    int frame_idx = -1;
    int hyp_id = -1;
    int a = -1, q = -1;
    bool valid = false;
    bool has_gicp_T = false;
    SE3 T_refined;
    double init_inlier = 0.0;
    double inlier_ratio = 0.0;
    double overlap_q = 0.0;
    double overlap_t = 0.0;
    double region_overlap = 0.0;
    double median = 1e9;
    double p90 = 1e9;
    int matches = 0;
    int frame_support = 0;
    int n_query = 0;
    int n_target = 0;
    std::string source;
};

inline std::unique_ptr<TargetSubmap> BuildAnchorSubmap(
    const std::vector<Keyframe::Ptr>& frames, int a, const Settings& cfg,
    const revisit_surface_final::Settings& scfg, std::map<int, std::unique_ptr<revisit_surface_final::SurfaceSet>>& cache) {
    auto out = std::make_unique<TargetSubmap>();
    if (a < 0 || a >= static_cast<int>(frames.size())) return out;
    const int n = static_cast<int>(frames.size());
    const SE3 Ta_inv = frames[a]->GetOptPose().inverse();
    auto get_surface = [&](int id) -> const revisit_surface_final::SurfaceSet* {
        if (id < 0 || id >= n) return nullptr;
        auto it = cache.find(id);
        if (it == cache.end())
            it = cache.emplace(id, revisit_surface_final::BuildSurfaces(frames[id], cfg.leaf, scfg)).first;
        return it->second.get();
    };
    CloudPtr merged(new PointCloudType);
    std::vector<Vec3d, Eigen::aligned_allocator<Vec3d>> centers, normals;
    std::vector<bool> valid;
    std::vector<int> fids;
    std::set<int> used;
    for (int d = -cfg.submap_half_kf; d <= cfg.submap_half_kf; d += cfg.submap_stride) {
        const int k = a + d;
        if (k < 0 || k >= n) continue;
        const auto* s = get_surface(k);
        if (!s || !s->cloud || s->cloud->empty()) continue;
        const SE3 T_ak = Ta_inv * frames[k]->GetOptPose();
        const Mat3d R = T_ak.rotationMatrix();
        for (size_t i = 0; i < s->cloud->size(); ++i) {
            const Vec3d p = T_ak * (*s->cloud)[i].getVector3fMap().cast<double>();
            PointType pp{};
            pp.x = static_cast<float>(p.x());
            pp.y = static_cast<float>(p.y());
            pp.z = static_cast<float>(p.z());
            pp.intensity = (*s->cloud)[i].intensity;
            merged->push_back(pp);
            const bool v = (i < s->valid.size() && s->valid[i]);
            valid.push_back(v);
            if (v) {
                centers.push_back(T_ak * s->centers[i]);
                normals.push_back((R * s->normals[i]).normalized());
            } else {
                centers.push_back(Vec3d::Zero());
                normals.push_back(Vec3d::UnitZ());
            }
            fids.push_back(k);
        }
        used.insert(k);
    }
    if (merged->empty()) return out;
    out->cloud = merged;
    out->centers = std::move(centers);
    out->normals = std::move(normals);
    out->valid = std::move(valid);
    out->frame_ids = std::move(fids);
    out->frames_used = static_cast<int>(used.size());
    out->tree.setInputCloud(out->cloud);
    return out;
}

inline Metrics Evaluate(const revisit_surface_final::SurfaceSet& src,
                        const TargetSubmap& tgt, const SE3& T,
                        const Settings& cfg) {
    Metrics m;
    if (!src.cloud || src.cloud->empty() || !tgt.cloud || tgt.cloud->empty()) return m;
    std::vector<int> ni(1);
    std::vector<float> nd2(1);
    std::vector<double> rr;
    std::set<int> frames;
    for (size_t i = 0; i < src.cloud->size(); ++i) {
        const Vec3d p = (*src.cloud)[i].getVector3fMap().cast<double>();
        const Vec3d q = T * p;
        PointType probe{};
        probe.x = static_cast<float>(q.x());
        probe.y = static_cast<float>(q.y());
        probe.z = static_cast<float>(q.z());
        const bool in_region = (std::abs(q.x()) <= cfg.region_radius && std::abs(q.y()) <= cfg.region_radius);
        if (in_region) ++m.region_q_n;
        if (tgt.tree.nearestKSearch(probe, 1, ni, nd2) < 1) continue;
        const double dist = std::sqrt(std::max(0.0f, nd2[0]));
        const int ti = ni[0];
        const bool ok_normal = (ti >= 0 && ti < static_cast<int>(tgt.valid.size()) && tgt.valid[ti]);
        if (in_region && ok_normal && dist <= cfg.overlap_dist) ++m.region_match_n;
        if (dist <= cfg.overlap_dist) {
            ++m.overlap_q_n;
            if (ok_normal && ti < static_cast<int>(tgt.frame_ids.size())) frames.insert(tgt.frame_ids[ti]);
        }
        if (dist > cfg.max_match_dist || !ok_normal) continue;
        const double r = std::abs(tgt.normals[ti].dot(q - tgt.centers[ti]));
        rr.push_back(r);
        if (dist <= cfg.inlier_dist && r <= cfg.plane_inlier) ++m.inliers;
    }
    m.matches = static_cast<int>(rr.size());
    m.overlap_q = static_cast<double>(m.overlap_q_n) / std::max(1, static_cast<int>(src.cloud->size()));
    m.inlier_ratio = static_cast<double>(m.inliers) / std::max(1, static_cast<int>(src.cloud->size()));
    m.region_overlap = static_cast<double>(m.region_match_n) / std::max(1, m.region_q_n);
    m.frame_support = static_cast<int>(frames.size());
    if (!rr.empty()) {
        std::sort(rr.begin(), rr.end());
        m.median = rr[rr.size() / 2];
        m.p90 = rr[std::min(rr.size() - 1, static_cast<size_t>(0.90 * (rr.size() - 1)))];
    }
    return m;
}

inline double ReverseOverlap(const revisit_surface_final::SurfaceSet& src,
                             const TargetSubmap& tgt, const SE3& T,
                             const Settings& cfg, int* within = nullptr) {
    if (!src.cloud || src.cloud->empty() || !tgt.cloud || tgt.cloud->empty()) return 0.0;
    CloudPtr tq(new PointCloudType);
    tq->reserve(src.cloud->size());
    for (const auto& p : src.cloud->points) {
        PointType pp = p;
        const Vec3d q = T * p.getVector3fMap().cast<double>();
        pp.x = static_cast<float>(q.x());
        pp.y = static_cast<float>(q.y());
        pp.z = static_cast<float>(q.z());
        tq->push_back(pp);
    }
    pcl::KdTreeFLANN<PointType> qt;
    qt.setInputCloud(tq);
    std::vector<int> ni(1);
    std::vector<float> nd2(1);
    int hit = 0;
    for (size_t i = 0; i < tgt.cloud->size(); ++i) {
        const auto& p = (*tgt.cloud)[i];
        if (std::abs(p.x) > cfg.region_radius || std::abs(p.y) > cfg.region_radius) continue;
        if (qt.nearestKSearch(p, 1, ni, nd2) < 1) continue;
        if (nd2[0] <= static_cast<float>(cfg.overlap_dist * cfg.overlap_dist)) ++hit;
    }
    int region_total = 0;
    for (const auto& p : tgt.cloud->points)
        if (std::abs(p.x) <= cfg.region_radius && std::abs(p.y) <= cfg.region_radius) ++region_total;
    if (within) *within = region_total;
    return region_total > 0 ? static_cast<double>(hit) / region_total : 0.0;
}

// Multi-resolution NDT between query surface and the anchor +/-40 submap in
// anchor body frame. Used only for spatial-anchor hypotheses initialized from
// the current trajectory relative pose (drift can be 5-15m); a local NDT has a
// much wider basin than point-to-plane ICP.
inline SE3 SpatialNDT(const revisit_surface_final::SurfaceSet& src,
                      const TargetSubmap& tgt, SE3 T, const Settings& cfg) {
    if (!src.cloud || src.cloud->empty() || !tgt.cloud || tgt.cloud->empty()) return T;
    CloudPtr source(new PointCloudType);
    source->reserve(src.cloud->size());
    for (const auto& p : src.cloud->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        source->push_back(p);
    }
    if (source->empty()) return T;
    pcl::NormalDistributionsTransform<PointType, PointType> ndt;
    ndt.setTransformationEpsilon(0.05);
    ndt.setStepSize(0.7);
    ndt.setMaximumIterations(40);
    ndt.setInputSource(source);
    ndt.setInputTarget(tgt.cloud);
    for (const double res : {30.0, 10.0, 5.0, 2.0}) {
        ndt.setResolution(res);
        CloudPtr out(new PointCloudType);
        ndt.align(*out, T.matrix().cast<float>());
        if (!std::isfinite(ndt.getFinalTransformation().sum())) break;
        const Eigen::Matrix4d M = ndt.getFinalTransformation().cast<double>();
        const Quatd q(M.block<3, 3>(0, 0));
        T = SE3(q, Vec3d(M.block<3, 1>(0, 3)));
    }
    return T;
}

// Gauss-Newton point-to-plane ICP against the anchor +/-40 submap.
// initial_dmax > 2 enables a coarse-to-fine schedule for spatial-anchor
// hypotheses initialized from current trajectory poses (drift may be 5-15m).
inline SE3 Refine(const revisit_surface_final::SurfaceSet& src,
                  const TargetSubmap& tgt, SE3 T, const Settings& cfg,
                  double initial_dmax = 2.0) {
    if (!src.cloud || src.cloud->empty() || !tgt.cloud || tgt.cloud->empty()) return T;
    std::vector<int> ni(1);
    std::vector<float> nd2(1);
    const bool coarse = initial_dmax > 2.0;
    const double stride_d = std::max(1.0, static_cast<double>(src.cloud->size()) / 900.0);
    const int n_iters = coarse ? 32 : 15;
    for (int iter = 0; iter < n_iters; ++iter) {
        double dmax;
        if (coarse) {
            if (iter < 6) dmax = initial_dmax;
            else if (iter < 14) dmax = std::max(4.0, initial_dmax * 0.40);
            else if (iter < 22) dmax = 2.0;
            else dmax = 1.0;
        } else {
            dmax = (iter < 4 ? 2.0 : (iter < 9 ? 1.2 : 0.8));
        }
        Mat6d H = Mat6d::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        int used = 0;
        for (size_t k = 0; k < src.cloud->size(); k += static_cast<size_t>(stride_d)) {
            const Vec3d p = (*src.cloud)[k].getVector3fMap().cast<double>();
            const Vec3d q = T * p;
            PointType probe{};
            probe.x = static_cast<float>(q.x());
            probe.y = static_cast<float>(q.y());
            probe.z = static_cast<float>(q.z());
            if (tgt.tree.nearestKSearch(probe, 1, ni, nd2) < 1) continue;
            if (nd2[0] > static_cast<float>(dmax * dmax)) continue;
            const int ti = ni[0];
            if (ti < 0 || ti >= static_cast<int>(tgt.valid.size()) || !tgt.valid[ti]) continue;
            const Vec3d& n = tgt.normals[ti];
            const Vec3d& c = tgt.centers[ti];
            const double r = n.dot(q - c);
            const double w = (std::abs(r) < 0.15 ? 1.0 : 0.15 / std::abs(r));
            Eigen::Matrix<double, 1, 6> J;
            J.head<3>() = q.cross(n).transpose();
            J.tail<3>() = n.transpose();
            H += w * J.transpose() * J;
            b += w * J.transpose() * r;
            ++used;
        }
        if (used < 12) break;
        H += 1e-6 * Mat6d::Identity();
        const Eigen::Matrix<double, 6, 1> dx = -H.ldlt().solve(b);
        if (!dx.allFinite()) break;
        T = SE3(SO3::exp(dx.head<3>()), dx.tail<3>()) * T;
        if (dx.norm() < 1e-5) break;
    }
    return T;
}

inline std::vector<Result> ValidateAndRefine(const std::vector<Keyframe::Ptr>& frames,
                                              const std::vector<Job>& jobs,
                                              const Settings& cfg = Settings()) {
    std::vector<Result> results;
    std::map<int, std::unique_ptr<revisit_surface_final::SurfaceSet>> surf_cache;
    std::map<int, std::unique_ptr<TargetSubmap>> submap_cache;
    revisit_surface_final::Settings scfg;
    scfg.ground_only = false;
    scfg.voxel_leaf = cfg.leaf;
    auto get_surface = [&](int id) -> const revisit_surface_final::SurfaceSet* {
        if (id < 0 || id >= static_cast<int>(frames.size())) return nullptr;
        auto it = surf_cache.find(id);
        if (it == surf_cache.end())
            it = surf_cache.emplace(id, revisit_surface_final::BuildSurfaces(frames[id], cfg.leaf, scfg)).first;
        return it->second.get();
    };
    auto get_submap = [&](int a) -> const TargetSubmap* {
        auto it = submap_cache.find(a);
        if (it == submap_cache.end())
            it = submap_cache.emplace(a, BuildAnchorSubmap(frames, a, cfg, scfg, surf_cache)).first;
        return it->second.get();
    };
    for (const auto& job : jobs) {
        if (job.a < 0 || job.q < 0 || job.a >= static_cast<int>(frames.size()) ||
            job.q >= static_cast<int>(frames.size())) continue;
        const auto* tgt = get_submap(job.a);
        const auto* src = get_surface(job.q);
        if (!tgt || !tgt->cloud || tgt->cloud->empty() || !src || !src->cloud || src->cloud->empty()) {
            LOG(INFO) << "FINAL_QUEUE_MATCH queue=" << job.queue_id << " q=" << job.q << " a=" << job.a
                      << " valid=0 reason=no_surface";
            continue;
        }
        struct Hyp { const char* name; SE3 T; Metrics m; };
        std::vector<Hyp> hyps;
        auto add_hyp = [&](const char* name, const SE3& T) {
            hyps.push_back({name, T, Evaluate(*src, *tgt, T, cfg)});
        };
        if (job.local_ndt) {
            // Spatial anchor search initialized from current relative pose:
            // local-anchor NDT first (below), then point-to-plane refinement.
            add_hyp("SPATIAL_localNDT", job.ndt_T);
        } else if (job.coarse) {
            // Spatial anchor search: initial T is the current trajectory
            // relative pose; only the direct direction is a meaningful seed and
            // a coarse-to-fine ICP is run below.
            add_hyp("SPATIAL_coarse", job.ndt_T);
        } else {
            add_hyp("NDT", job.ndt_T);
            add_hyp("NDT_inv", job.ndt_T.inverse());
            if (job.has_gicp_T) {
                add_hyp("GICP", job.gicp_T);
                add_hyp("GICP_inv", job.gicp_T.inverse());
            }
        }
        int best = 0;
        double best_score = -1.0;
        for (size_t i = 0; i < hyps.size(); ++i) {
            const double score = hyps[i].m.inlier_ratio + 0.35 * hyps[i].m.overlap_q + 0.10 * hyps[i].m.region_overlap;
            if (score > best_score) { best_score = score; best = static_cast<int>(i); }
        }
        SE3 init_T = hyps[best].T;
        if (job.local_ndt) init_T = SpatialNDT(*src, *tgt, init_T, cfg);
        const SE3 refined = Refine(*src, *tgt, init_T, cfg, job.coarse ? 20.0 : 2.0);
        const Metrics fm = Evaluate(*src, *tgt, refined, cfg);
        const double overlap_t = ReverseOverlap(*src, *tgt, refined, cfg);
        Result r;
        r.queue_id = job.queue_id; r.frame_idx = job.frame_idx; r.hyp_id = job.hyp_id;
        r.a = job.a; r.q = job.q;
        r.has_gicp_T = job.has_gicp_T; r.T_refined = refined;
        r.init_inlier = hyps[best].m.inlier_ratio;
        r.inlier_ratio = fm.inlier_ratio; r.overlap_q = fm.overlap_q;
        r.overlap_t = overlap_t; r.region_overlap = fm.region_overlap;
        r.median = fm.median; r.p90 = fm.p90; r.matches = fm.matches;
        r.frame_support = fm.frame_support; r.n_query = static_cast<int>(src->cloud->size());
        r.n_target = static_cast<int>(tgt->cloud->size()); r.source = hyps[best].name;
        r.valid = (fm.matches >= cfg.min_matches && fm.inlier_ratio >= cfg.min_inlier_ratio &&
                   fm.median <= cfg.max_median && fm.p90 <= cfg.max_p90 &&
                   fm.overlap_q >= cfg.min_overlap_q && overlap_t >= cfg.min_overlap_t &&
                   fm.frame_support >= cfg.min_frame_support);
        LOG(INFO) << "FINAL_QUEUE_MATCH queue=" << job.queue_id << " frame=" << job.frame_idx
                  << " q=" << job.q << " a=" << job.a << " src=" << r.source
                  << " submap_frames=" << tgt->frames_used << " qpts=" << r.n_query
                  << " apts=" << r.n_target << " init_inl=" << r.init_inlier
                  << " matches=" << fm.matches << " inl=" << fm.inlier_ratio
                  << " overlap_q=" << fm.overlap_q << " overlap_t=" << overlap_t
                  << " region40=" << fm.region_overlap << " frame_support=" << fm.frame_support
                  << " median=" << fm.median << " p90=" << fm.p90
                  << " valid=" << (r.valid ? 1 : 0);
        // Return every evaluated candidate (including locally invalid ones) so
        // the queue-level confidence stage can use overlap / support evidence
        // separately from the strict single-frame point-to-plane gate.
        results.push_back(r);
    }
    return results;
}

}  // namespace lightning::rejected_queue_final
