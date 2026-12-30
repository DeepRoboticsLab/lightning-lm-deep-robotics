// Revisit surface refinement: a local point-to-plane refinement around already
// verified revisits.  This is a clean-room implementation for this project; the
// high-level ideas (surface constraints after loop verification, weak vertical
// gauge, multi-pass support) are discussed in the project's design notes and
// public bounty-3 writeups, but the structures, thresholds and flow below are
// specific to this codebase.
#pragma once

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <vector>

#include <Eigen/Eigenvalues>
#include <pcl/kdtree/kdtree_flann.h>

#include "common/keyframe.h"
#include "core/graph/base_binary_edge.h"
#include "core/graph/base_unary_edge.h"
#include "core/graph/optimizer.h"
#include "core/opti_algo/algo_select.h"
#include "core/robust_kernel/cauchy.h"
#include "core/types/edge_se3.h"
#include "core/types/vertex_se3.h"
#include "utils/pointcloud_utils.h"

namespace lightning::revisit_surface_final {

struct Settings {
    double pair_information = 480.0;
    double voxel_leaf = 0.42;
    int max_factors_per_pair = 200;
    int max_anchors_per_query = 3;
    int min_matches_per_pair = 25;
    int min_total_factors = 100;
    double odom_z_sigma = 0.40;
    double odom_rp_sigma_deg = 0.85;
    double prior_xy_sigma = 0.35;
    double prior_z_information = 0.05;
    double prior_rp_sigma_deg = 1.20;
    double prior_yaw_sigma_deg = 0.25;
    // Ground-plane BA: use only road/floor patches and keep the normal full
    // 6-DoF odometry/loop information (no weakened z/roll/pitch, no weak-z prior).
    bool ground_only = false;
    bool full_6dof = false;
    double ground_z_min = -2.8;
    double ground_z_max = -0.65;
    double ground_min_abs_nz = 0.85;
    // L03-RSF additions: all-surface and explicit seed corridor controls.
    double max_pair_dist = 26.0;
    double max_pair_dz = 2.5;
    double max_median = 0.35;
    double max_p90 = 1.20;
    int corridor_offset = 6;
    double max_round_dt = 0.85;
    double max_round_dr_deg = 2.5;
};

struct Summary {
    bool changed = false;
    int rounds = 0;
    size_t pairs = 0;
    size_t factors = 0;
};

// Plane patch extracted from one keyframe (body frame).
struct SurfaceSet {
    CloudPtr cloud;
    pcl::KdTreeFLANN<PointType> tree;
    std::vector<Vec3d, Eigen::aligned_allocator<Vec3d>> centers;
    std::vector<Vec3d, Eigen::aligned_allocator<Vec3d>> normals;
    std::vector<bool> valid;
};

// Point-to-plane residual in the historical anchor's body frame.
class SurfaceFactor : public miao::BaseBinaryEdge<1, double, miao::VertexSE3, miao::VertexSE3> {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Vec3d point = Vec3d::Zero();
    Vec3d center = Vec3d::Zero();
    Vec3d normal = Vec3d::UnitZ();

    void ComputeError() override {
        const auto& anchor = static_cast<miao::VertexSE3*>(vertices_[0])->Estimate();
        const auto& query = static_cast<miao::VertexSE3*>(vertices_[1])->Estimate();
        error_[0] = normal.dot(anchor.inverse() * (query * point) - center);
    }

    void LinearizeOplus() override {
        const auto& anchor = static_cast<miao::VertexSE3*>(vertices_[0])->Estimate();
        const auto& query = static_cast<miao::VertexSE3*>(vertices_[1])->Estimate();
        const Mat3d RaT = anchor.rotationMatrix().transpose();
        const Vec3d q = anchor.inverse() * (query * point);
        jacobian_oplus_xi_.head<3>() = -normal.transpose() * RaT;
        jacobian_oplus_xi_.tail<3>() = normal.transpose() * SO3::hat(q);
        jacobian_oplus_xj_.head<3>() = normal.transpose() * RaT;
        jacobian_oplus_xj_.tail<3>() = -normal.transpose() * RaT * query.rotationMatrix() * SO3::hat(point);
    }

    double EvalResidual() {
        ComputeError();
        return error_[0];
    }
};

// Weak world-frame tether: XY/yaw stay near the verified graph; Z and R/P are
// deliberately weak so the terrain planes can remove revisit layering.
class GaugePriorFactor : public miao::BaseUnaryEdge<6, SE3, miao::VertexSE3> {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    void ComputeError() override {
        const SE3& T = static_cast<const miao::VertexSE3*>(vertices_[0])->Estimate();
        error_.head<3>() = T.translation() - measurement_.translation();
        error_.tail<3>() = (T.so3() * measurement_.so3().inverse()).log();
    }
    void LinearizeOplus() override {
        jacobian_oplus_xi_.setZero();
        jacobian_oplus_xi_.block<3, 3>(0, 0).setIdentity();
        jacobian_oplus_xi_.block<3, 3>(3, 3) = measurement_.rotationMatrix();
    }
};

inline std::unique_ptr<SurfaceSet> BuildSurfaces(const Keyframe::Ptr& frame, double leaf, const Settings& cfg) {
    auto set = std::make_unique<SurfaceSet>();
    if (!frame || !frame->GetCloud() || frame->GetCloud()->empty()) return set;
    const auto state = frame->GetState();
    const SE3 T_il(state.offset_R_lidar_, state.offset_t_lidar_);
    CloudPtr body(new PointCloudType);
    body->reserve(frame->GetCloud()->size());
    for (const auto& p : *frame->GetCloud()) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const Vec3d q = T_il * p.getVector3fMap().cast<double>();
        const double r = q.norm();
        if (r < 2.0 || r > 42.0) continue;
        PointType out{};
        out.x = static_cast<float>(q.x());
        out.y = static_cast<float>(q.y());
        out.z = static_cast<float>(q.z());
        out.intensity = p.intensity;
        body->push_back(out);
    }
    set->cloud = VoxelGrid(body, static_cast<float>(leaf));
    if (set->cloud->empty()) return set;
    set->tree.setInputCloud(set->cloud);
    const size_t n = set->cloud->size();
    set->centers.resize(n);
    set->normals.resize(n);
    set->valid.assign(n, false);
    std::vector<int> idx(8);
    std::vector<float> d2(8);
    for (size_t i = 0; i < n; ++i) {
        if (set->tree.nearestKSearch((*set->cloud)[i], 8, idx, d2) < 6 || d2[5] > 1.45f * 1.45f) continue;
        Vec3d c = Vec3d::Zero();
        int cnt = 0;
        for (size_t k = 0; k < idx.size() && d2[k] <= 1.45f * 1.45f; ++k) {
            c += (*set->cloud)[idx[k]].getVector3fMap().cast<double>();
            ++cnt;
        }
        if (cnt < 6) continue;
        c /= cnt;
        Mat3d cov = Mat3d::Zero();
        for (int k = 0; k < cnt; ++k) {
            const Vec3d d = (*set->cloud)[idx[k]].getVector3fMap().cast<double>() - c;
            cov += d * d.transpose();
        }
        cov /= cnt;
        Eigen::SelfAdjointEigenSolver<Mat3d> es(cov);
        const Vec3d ev = es.eigenvalues();
        if (ev[1] < 0.02 || ev[0] > 0.025 * ev.sum() || ev[0] > 0.025 * 0.025) continue;
        const Vec3d n = es.eigenvectors().col(0);
        if (cfg.ground_only && (std::abs(n.z()) < cfg.ground_min_abs_nz ||
                                c.z() < cfg.ground_z_min || c.z() > cfg.ground_z_max)) {
            continue;
        }
        set->valid[i] = true;
        set->normals[i] = n;
        set->centers[i] = c;
    }
    return set;
}

inline Summary RefineScenes(const std::vector<Keyframe::Ptr>& frames,
                             const std::vector<std::shared_ptr<miao::EdgeSE3>>& loops,
                             const std::vector<std::pair<int, int>>& seed_pairs,
                             const Mat6d& motion_information, const Mat6d& loop_information,
                             const Settings& cfg = Settings()) {
    Summary out;
    if (frames.size() < 25 || loops.empty() || seed_pairs.empty()) return out;

    // 1) Explicit seed pairs: accepted + rejected GICP candidates + tail all-anchor seeds.
    //    Grow a small corridor around each seed; seed pair itself is always included
    //    even if current graph distance is large (pre-alignment hypothesis).
    std::set<std::pair<int, int>> pairs;
    std::vector<int> offs;
    for (int d = -cfg.corridor_offset; d <= cfg.corridor_offset; d += 3) offs.push_back(d);
    const int nfr = static_cast<int>(frames.size());
    for (const auto& sd : seed_pairs) {
        const int a = sd.first, b = sd.second;
        if (a < 0 || b < 0 || a >= nfr || b >= nfr || b - a < 20) continue;
        pairs.emplace(a, b);
        for (int da : offs) {
            for (int db : offs) {
                const int i = a + da, j = b + db;
                if (i < 0 || j < 0 || i >= nfr || j >= nfr || j - i < 20) continue;
                const Vec3d dp = frames[i]->GetOptPose().translation() - frames[j]->GetOptPose().translation();
                if (dp.norm() > cfg.max_pair_dist || std::abs(dp.z()) > cfg.max_pair_dz) continue;
                pairs.emplace(i, j);
                if (pairs.size() > 1500) break;
            }
            if (pairs.size() > 1500) break;
        }
        if (pairs.size() > 1500) break;
    }
    if (pairs.empty()) return out;

    std::map<int, std::vector<std::pair<double, int>>> by_query;
    for (auto [i, j] : pairs) {
        const double d2 = (frames[i]->GetOptPose().translation() - frames[j]->GetOptPose().translation()).squaredNorm();
        by_query[j].emplace_back(d2, i);
    }
    std::vector<std::pair<int, int>> ordered;
    for (auto& [j, items] : by_query) {
        std::sort(items.begin(), items.end());
        for (const auto& [d2, i] : items) ordered.emplace_back(i, j);
    }

    std::map<int, std::unique_ptr<SurfaceSet>> cache;
    for (const auto& [i, j] : ordered) {
        for (int k : {i, j}) {
            if (!cache.count(k)) cache[k] = BuildSurfaces(frames[k], cfg.voxel_leaf, cfg);
        }
    }

    std::vector<SE3> initial(frames.size());
    for (size_t i = 0; i < frames.size(); ++i) initial[i] = frames[i]->GetOptPose();

    Mat6d odom_info = motion_information;
    Mat6d loop_info = loop_information;
    Mat6d prior_info = Mat6d::Zero();
    if (!cfg.full_6dof) {
        const double z_info = 1.0 / (cfg.odom_z_sigma * cfg.odom_z_sigma);
        const double rp_cap = 4.0 / std::pow(cfg.odom_rp_sigma_deg * M_PI / 180.0, 2);
        odom_info(2, 2) = std::min(odom_info(2, 2), z_info);
        odom_info(3, 3) = std::min(odom_info(3, 3), rp_cap);
        odom_info(4, 4) = std::min(odom_info(4, 4), rp_cap);
        loop_info(2, 2) *= 0.05;
        loop_info(3, 3) *= 0.05;
        loop_info(4, 4) *= 0.05;
        prior_info(0, 0) = 1.0 / (cfg.prior_xy_sigma * cfg.prior_xy_sigma);
        prior_info(1, 1) = prior_info(0, 0);
        prior_info(2, 2) = cfg.prior_z_information;
        const double rp_prior = 1.0 / std::pow(cfg.prior_rp_sigma_deg * M_PI / 180.0, 2);
        const double yaw_prior = 1.0 / std::pow(cfg.prior_yaw_sigma_deg * M_PI / 180.0, 2);
        prior_info(3, 3) = rp_prior;
        prior_info(4, 4) = rp_prior;
        prior_info(5, 5) = yaw_prior;
    }

    static const double round_dist[3] = {3.50, 1.50, 0.60};
    for (int round = 0; round < 3; ++round) {
        miao::OptimizerConfig oc(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                 miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
        oc.incremental_mode_ = false;
        oc.parallel_ = false;
        auto opt = miao::SetupOptimizer<6, 3>(oc);
        std::vector<std::shared_ptr<miao::VertexSE3>> verts;
        verts.reserve(frames.size());
        for (size_t i = 0; i < frames.size(); ++i) {
            auto v = std::make_shared<miao::VertexSE3>();
            v->SetId(static_cast<int>(i));
            v->SetEstimate(frames[i]->GetOptPose());
            if (i == 0) v->SetFixed(true);
            opt->AddVertex(v);
            verts.push_back(v);
            if (i > 0 && !cfg.full_6dof) {
                auto pe = std::make_shared<GaugePriorFactor>();
                pe->SetVertex(0, v);
                pe->SetMeasurement(initial[i]);
                pe->SetInformation(prior_info);
                opt->AddEdge(pe);
            }
        }
        for (size_t j = 1; j < frames.size(); ++j) {
            auto e = std::make_shared<miao::EdgeSE3>();
            e->SetVertex(0, verts[j - 1]);
            e->SetVertex(1, verts[j]);
            e->SetMeasurement(frames[j - 1]->GetLIOPose().inverse() * frames[j]->GetLIOPose());
            e->SetInformation(odom_info);
            opt->AddEdge(e);
        }
        for (const auto& le : loops) {
            if (!le || le->Level() != 0) continue;
            auto e = std::make_shared<miao::EdgeSE3>();
            e->SetVertex(0, verts.at(le->GetVertex(0)->GetId()));
            e->SetVertex(1, verts.at(le->GetVertex(1)->GetId()));
            e->SetMeasurement(le->GetMeasurement());
            e->SetInformation(loop_info);
            e->SetRobustKernel(le->GetRobustKernel());
            opt->AddEdge(e);
        }

        const double md2 = round_dist[round] * round_dist[round];
        std::vector<std::shared_ptr<SurfaceFactor>> factors;
        std::map<int, int> anchors;
        size_t pair_cnt = 0;
        double before_cost = 0.0;
        std::vector<int> ni(1);
        std::vector<float> nd2(1);
        for (auto [i, j] : ordered) {
            if (anchors[j] >= cfg.max_anchors_per_query) continue;
            const auto& tgt = *cache.at(i);
            const auto& src = *cache.at(j);
            if (!tgt.cloud || !src.cloud || tgt.cloud->empty() || src.cloud->empty()) continue;
            const SE3 T_ij = verts[i]->Estimate().inverse() * verts[j]->Estimate();
            std::vector<std::shared_ptr<SurfaceFactor>> pedges;
            const size_t stride = std::max<size_t>(1, src.cloud->size() / static_cast<size_t>(cfg.max_factors_per_pair));
            for (size_t k = 0; k < src.cloud->size(); k += stride) {
                const Vec3d p = src.cloud->points[k].getVector3fMap().cast<double>();
                const Vec3d q = T_ij * p;
                PointType probe{};
                probe.x = static_cast<float>(q.x());
                probe.y = static_cast<float>(q.y());
                probe.z = static_cast<float>(q.z());
                if (tgt.tree.nearestKSearch(probe, 1, ni, nd2) < 1 || nd2[0] > md2) continue;
                const int ti = ni[0];
                if (!tgt.valid[ti]) continue;
                const Vec3d& n = tgt.normals[ti];
                const Vec3d& c = tgt.centers[ti];
                if (std::abs(n.dot(q - c)) > 0.45) continue;
                auto e = std::make_shared<SurfaceFactor>();
                e->SetVertex(0, verts[i]);
                e->SetVertex(1, verts[j]);
                e->point = p;
                e->normal = n;
                e->center = c;
                pedges.push_back(e);
            }
            if (pedges.size() < static_cast<size_t>(cfg.min_matches_per_pair)) continue;
            // Validate pair by point-to-plane residual distribution at current pose.
            std::vector<double> rr;
            rr.reserve(pedges.size());
            for (auto& e : pedges) rr.push_back(std::abs(e->EvalResidual()));
            std::sort(rr.begin(), rr.end());
            const double med = rr[rr.size() / 2];
            const double p90 = rr[std::min(rr.size() - 1, static_cast<size_t>(0.9 * (rr.size() - 1)))];
            if (med > cfg.max_median || p90 > cfg.max_p90) continue;
            ++anchors[j];
            ++pair_cnt;
            const double info = cfg.pair_information / static_cast<double>(pedges.size());
            for (auto& e : pedges) {
                e->SetInformation(Mat1d::Identity() * info);
                auto rk = std::make_shared<miao::RobustKernelCauchy>();
                rk->SetDelta(0.08 * std::sqrt(info));
                e->SetRobustKernel(rk);
                const double r = e->EvalResidual();
                before_cost += r * r * info;
                opt->AddEdge(e);
                factors.push_back(e);
            }
        }
        if (factors.size() < static_cast<size_t>(cfg.min_total_factors)) break;

        opt->InitializeOptimization();
        opt->SetVerbose(false);
        opt->Optimize(12);
        double after_cost = 0.0, max_dt = 0.0, max_dr_deg = 0.0;
        bool finite = true;
        for (const auto& e : factors) {
            const double r = e->EvalResidual();
            after_cost += r * r * e->Information()(0, 0);
        }
        for (size_t i = 0; i < frames.size(); ++i) {
            const SE3 d = initial[i].inverse() * verts[i]->Estimate();
            finite = finite && d.matrix().allFinite();
            max_dt = std::max(max_dt, d.translation().norm());
            max_dr_deg = std::max(max_dr_deg, d.so3().log().norm() * 180.0 / M_PI);
        }
        LOG(INFO) << ("l03_surface_final round=") << round << " pairs=" << pair_cnt << " factors=" << factors.size()
                  << " cost=" << before_cost << "->" << after_cost << " max_dt=" << max_dt
                  << " max_dr_deg=" << max_dr_deg;
        if (!finite || !std::isfinite(after_cost) || before_cost <= 0.0 || after_cost > before_cost ||
            max_dt > cfg.max_round_dt || max_dr_deg > cfg.max_round_dr_deg) {
            break;
        }
        for (size_t i = 0; i < frames.size(); ++i) frames[i]->SetOptPose(verts[i]->Estimate());
        out.changed = true;
        out.rounds = round + 1;
        out.pairs = pair_cnt;
        out.factors = factors.size();
    }
    return out;
}

}  // namespace lightning::revisit_surface
