#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <pcl/kdtree/kdtree_flann.h>

#include "common/eigen_types.h"
#include "common/keyframe.h"
#include "common/point_def.h"
#include "core/graph/base_binary_edge.h"
#include "core/graph/base_unary_edge.h"
#include "core/graph/optimizer.h"
#include "core/opti_algo/algo_select.h"
#include "core/robust_kernel/cauchy.h"
#include "core/types/edge_se3.h"
#include "core/types/vertex_se3.h"
#include "utils/pointcloud_utils.h"

namespace lightning::revisit_refine {

struct IcpPolishResult {
    bool ok = false;
    SE3 T_12;
    int inliers = 0;
    double rms = std::numeric_limits<double>::infinity();
    double horiz_eig_min = 0.0;
    double horiz_eig_ratio = 0.0;
};

struct PlanarCloud {
    CloudPtr cloud;
    pcl::KdTreeFLANN<PointType> tree;
    std::vector<Vec3d, Eigen::aligned_allocator<Vec3d>> centers;
    std::vector<Vec3d, Eigen::aligned_allocator<Vec3d>> normals;
    std::vector<bool> valid;
};

inline std::unique_ptr<PlanarCloud> ExtractPlanarCloud(const CloudPtr& raw_in, float voxel_leaf,
                                                       double neighbor_radius = 1.35) {
    auto out = std::make_unique<PlanarCloud>();
    if (!raw_in || raw_in->empty()) {
        return out;
    }
    out->cloud = VoxelGrid(raw_in, voxel_leaf);
    if (!out->cloud || out->cloud->size() < 16) {
        return out;
    }
    out->tree.setInputCloud(out->cloud);
    const size_t n = out->cloud->size();
    out->valid.assign(n, false);
    out->centers.resize(n, Vec3d::Zero());
    out->normals.resize(n, Vec3d::UnitZ());

    const float r2 = static_cast<float>(neighbor_radius * neighbor_radius);
    std::vector<int> idx(8);
    std::vector<float> d2(8);
    for (size_t i = 0; i < n; ++i) {
        const int found = out->tree.nearestKSearch(out->cloud->points[i], 8, idx, d2);
        if (found < 6 || d2[5] > r2) {
            continue;
        }
        Vec3d c = Vec3d::Zero();
        int cnt = 0;
        for (int k = 0; k < found && d2[k] <= r2; ++k) {
            c += out->cloud->points[idx[k]].getVector3fMap().cast<double>();
            ++cnt;
        }
        if (cnt < 5) {
            continue;
        }
        c /= static_cast<double>(cnt);
        Mat3d cov = Mat3d::Zero();
        for (int k = 0; k < cnt; ++k) {
            const Vec3d diff = out->cloud->points[idx[k]].getVector3fMap().cast<double>() - c;
            cov += diff * diff.transpose();
        }
        cov /= static_cast<double>(cnt);
        Eigen::SelfAdjointEigenSolver<Mat3d> es(cov);
        const Vec3d ev = es.eigenvalues();
        const double ev_sum = ev[0] + ev[1] + ev[2];
        if (ev[1] < 0.015 || ev_sum <= 1e-9 || ev[0] > 0.025 * ev_sum || ev[0] > 0.025 * 0.025) {
            continue;
        }
        out->valid[i] = true;
        out->centers[i] = c;
        out->normals[i] = es.eigenvectors().col(0).normalized();
    }
    return out;
}

inline IcpPolishResult PolishPointToPlaneICP(const CloudPtr& tgt_in, const CloudPtr& src_in,
                                             const SE3& T_12_init, const SE3& T_w1) {
    IcpPolishResult res;
    res.T_12 = T_12_init;
    if (!tgt_in || !src_in || tgt_in->size() < 60 || src_in->size() < 40) {
        return res;
    }

    auto tgt = ExtractPlanarCloud(tgt_in, 0.25f, 1.25);
    CloudPtr src_ds = VoxelGrid(src_in, 0.30f);
    if (!tgt->cloud || tgt->cloud->size() < 40 || !src_ds || src_ds->size() < 40) {
        return res;
    }

    SE3 T_cur = T_12_init;
    constexpr double kHuberDelta = 0.15;
    std::vector<int> nn_idx(1);
    std::vector<float> nn_d2(1);

    auto eval_rms = [&](const SE3& T, double max_d, int* out_inliers) -> double {
        double sq_sum = 0.0;
        int cnt = 0;
        const float max_d2 = static_cast<float>(max_d * max_d);
        for (const auto& sp : src_ds->points) {
            const Vec3d p = sp.getVector3fMap().cast<double>();
            const Vec3d q = T * p;
            PointType qp{};
            qp.x = static_cast<float>(q.x());
            qp.y = static_cast<float>(q.y());
            qp.z = static_cast<float>(q.z());
            if (tgt->tree.nearestKSearch(qp, 1, nn_idx, nn_d2) < 1 || nn_d2[0] > max_d2) {
                continue;
            }
            const int ti = nn_idx[0];
            if (!tgt->valid[ti]) {
                continue;
            }
            const double r = tgt->normals[ti].dot(q - tgt->centers[ti]);
            if (std::abs(r) > max_d) {
                continue;
            }
            sq_sum += r * r;
            ++cnt;
        }
        if (out_inliers) *out_inliers = cnt;
        return cnt > 0 ? std::sqrt(sq_sum / static_cast<double>(cnt)) : std::numeric_limits<double>::infinity();
    };

    int init_inliers = 0;
    const double init_rms = eval_rms(T_cur, 0.50, &init_inliers);

    // Regularize toward T_12_init so well-observed surface axes (ground Z, walls) polish to
    // sub-centimeter accuracy while weakly observed corridor directions never slide away from NDT.
    constexpr double kPriorTransInfo = 25.0;
    constexpr double kPriorRotInfo = 250.0;

    for (int iter = 0; iter < 12; ++iter) {
        const double max_d = (iter < 5) ? 0.55 : 0.35;
        const float max_d2 = static_cast<float>(max_d * max_d);
        Mat6d H = Mat6d::Zero();
        Vec6d g = Vec6d::Zero();
        int cnt = 0;

        for (const auto& sp : src_ds->points) {
            const Vec3d p = sp.getVector3fMap().cast<double>();
            const Vec3d q = T_cur * p;
            PointType qp{};
            qp.x = static_cast<float>(q.x());
            qp.y = static_cast<float>(q.y());
            qp.z = static_cast<float>(q.z());
            if (tgt->tree.nearestKSearch(qp, 1, nn_idx, nn_d2) < 1 || nn_d2[0] > max_d2) {
                continue;
            }
            const int ti = nn_idx[0];
            if (!tgt->valid[ti]) {
                continue;
            }
            const Vec3d& n = tgt->normals[ti];
            const double r = n.dot(q - tgt->centers[ti]);
            const double ar = std::abs(r);
            if (ar > max_d) {
                continue;
            }
            const double w = (ar <= kHuberDelta) ? 1.0 : (kHuberDelta / ar);
            Vec6d J;
            J.head<3>() = n;
            J.tail<3>() = q.cross(n);
            H.noalias() += w * (J * J.transpose());
            g.noalias() -= w * r * J;
            ++cnt;
        }
        if (cnt < 50) {
            break;
        }

        // Prior penalty on left-increment deviation from T_12_init.
        const SE3 d_prior = T_cur * T_12_init.inverse();
        H.block<3, 3>(0, 0).diagonal().array() += kPriorTransInfo;
        H.block<3, 3>(3, 3).diagonal().array() += kPriorRotInfo;
        g.head<3>() -= kPriorTransInfo * d_prior.translation();
        g.tail<3>() -= kPriorRotInfo * d_prior.so3().log();

        const Vec6d dx = H.ldlt().solve(g);
        if (!dx.allFinite()) {
            break;
        }
        const Vec3d dt = dx.head<3>();
        const Vec3d dw = dx.tail<3>();
        if (dt.norm() > 0.35 || dw.norm() > 0.1) {
            break;
        }
        T_cur = SE3(SO3::exp(dw), dt) * T_cur;
        if (dt.norm() < 1e-4 && dw.norm() < 1e-4) {
            break;
        }
    }

    // Evaluate final residual and gravity-orthogonal 2D horizontal observability.
    const Vec3d up_local = (T_w1.so3().inverse() * Vec3d::UnitZ()).normalized();
    Mat3d H_horiz = Mat3d::Zero();
    double sq_sum = 0.0;
    int final_inliers = 0;
    constexpr float kEvalD2 = 0.35f * 0.35f;
    for (const auto& sp : src_ds->points) {
        const Vec3d p = sp.getVector3fMap().cast<double>();
        const Vec3d q = T_cur * p;
        PointType qp{};
        qp.x = static_cast<float>(q.x());
        qp.y = static_cast<float>(q.y());
        qp.z = static_cast<float>(q.z());
        if (tgt->tree.nearestKSearch(qp, 1, nn_idx, nn_d2) < 1 || nn_d2[0] > kEvalD2) {
            continue;
        }
        const int ti = nn_idx[0];
        if (!tgt->valid[ti]) {
            continue;
        }
        const Vec3d& n = tgt->normals[ti];
        const double r = n.dot(q - tgt->centers[ti]);
        const double ar = std::abs(r);
        if (ar > 0.35) {
            continue;
        }
        const double w = (ar <= kHuberDelta) ? 1.0 : (kHuberDelta / ar);
        const Vec3d nh = n - n.dot(up_local) * up_local;
        H_horiz.noalias() += w * (nh * nh.transpose());
        sq_sum += r * r;
        ++final_inliers;
    }

    if (final_inliers < 50) {
        return res;
    }

    const SE3 delta = T_12_init.inverse() * T_cur;
    const double d_trans = delta.translation().norm();
    const double d_rot_deg = delta.so3().log().norm() * 180.0 / M_PI;
    const double final_rms = std::sqrt(sq_sum / static_cast<double>(final_inliers));

    Eigen::SelfAdjointEigenSolver<Mat3d> es_h(H_horiz, Eigen::EigenvaluesOnly);
    const Vec3d ev_h = es_h.eigenvalues();
    res.horiz_eig_min = std::max(0.0, ev_h[1]);
    res.horiz_eig_ratio = ev_h[2] > 1e-9 ? (res.horiz_eig_min / ev_h[2]) : 0.0;
    res.inliers = final_inliers;
    res.rms = final_rms;

    if (d_trans < 0.35 && d_rot_deg < 1.5 &&
        (final_rms <= init_rms + 0.01 || final_rms <= 0.10)) {
        res.ok = true;
        res.T_12 = T_cur;
    }
    return res;
}

class PointPlaneEdge : public miao::BaseBinaryEdge<1, double, miao::VertexSE3, miao::VertexSE3> {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Vec3d point = Vec3d::Zero();
    Vec3d center = Vec3d::Zero();
    Vec3d normal = Vec3d::UnitZ();

    void ComputeError() override {
        const SE3& Ta = static_cast<const miao::VertexSE3*>(vertices_[0])->Estimate();
        const SE3& Tb = static_cast<const miao::VertexSE3*>(vertices_[1])->Estimate();
        error_[0] = normal.dot(Ta.inverse() * (Tb * point) - center);
    }

    void LinearizeOplus() override {
        const SE3& Ta = static_cast<const miao::VertexSE3*>(vertices_[0])->Estimate();
        const SE3& Tb = static_cast<const miao::VertexSE3*>(vertices_[1])->Estimate();
        const Mat3d RaT = Ta.rotationMatrix().transpose();
        const Vec3d q = Ta.inverse() * (Tb * point);
        jacobian_oplus_xi_.head<3>() = -normal.transpose() * RaT;
        jacobian_oplus_xi_.tail<3>() = normal.transpose() * SO3::hat(q);
        jacobian_oplus_xj_.head<3>() = normal.transpose() * RaT;
        jacobian_oplus_xj_.tail<3>() = -normal.transpose() * RaT * Tb.rotationMatrix() * SO3::hat(point);
    }

    double EvalResidual() {
        ComputeError();
        return error_[0];
    }
};

// Weak world-frame MAP tether to the converged global pose graph (keeps horizontal XY/yaw
// geometry and unconstrained tails stable while allowing free vertical/camber surface alignment).
class WorldPosePriorEdge : public miao::BaseUnaryEdge<6, SE3, miao::VertexSE3> {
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

struct BundleResult {
    bool changed = false;
    int rounds = 0;
    size_t pairs = 0;
    size_t factors = 0;
};

inline std::unique_ptr<PlanarCloud> PrepareKeyframePlanar(const Keyframe::Ptr& kf, float voxel_leaf) {
    if (!kf || !kf->GetCloud() || kf->GetCloud()->empty()) {
        return std::make_unique<PlanarCloud>();
    }
    const auto st = kf->GetState();
    const SE3 T_il(st.offset_R_lidar_, st.offset_t_lidar_);
    CloudPtr body(new PointCloudType);
    body->reserve(kf->GetCloud()->size());
    for (const auto& pt : kf->GetCloud()->points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
            continue;
        }
        const Vec3d q = T_il * pt.getVector3fMap().cast<double>();
        const double r = q.norm();
        if (r < 2.0 || r > 42.0) {
            continue;
        }
        PointType out{};
        out.x = static_cast<float>(q.x());
        out.y = static_cast<float>(q.y());
        out.z = static_cast<float>(q.z());
        out.intensity = pt.intensity;
        body->push_back(out);
    }
    return ExtractPlanarCloud(body, voxel_leaf, 1.45);
}

inline BundleResult RefineRevisitSurfaces(
    const std::vector<Keyframe::Ptr>& frames,
    const std::vector<std::shared_ptr<miao::EdgeSE3>>& active_loops,
    const Mat6d& info_motion,
    const Mat6d& info_loops) {
    BundleResult res;
    if (frames.size() < 25 || active_loops.empty()) {
        return res;
    }

    // Seed revisit pairs strictly from verified accepted loop edges and expand contiguously
    // along already-aligned revisit corridors (coordinate-free).
    std::set<std::pair<int, int>> eligible;
    for (const auto& le : active_loops) {
        if (le->Level() != 0) continue;
        const int a = static_cast<int>(le->GetVertex(0)->GetId());
        const int b = static_cast<int>(le->GetVertex(1)->GetId());
        for (int da = -10; da <= 10; da += 2) {
            for (int db = -10; db <= 10; db += 2) {
                const int i = a + da;
                const int j = b + db;
                if (i < 0 || j < 0 || i >= static_cast<int>(frames.size()) ||
                    j >= static_cast<int>(frames.size()) || j - i < 20) {
                    continue;
                }
                const Vec3d dp = frames[i]->GetOptPose().translation() - frames[j]->GetOptPose().translation();
                if (dp.norm() <= 16.0 && std::abs(dp.z()) <= 1.2) {
                    eligible.emplace(i, j);
                }
            }
        }
    }
    if (eligible.empty()) {
        return res;
    }

    // Contiguous BFS expansion along connected revisit corridors.
    {
        const size_t max_pairs = std::max(eligible.size(), frames.size() * static_cast<size_t>(48));
        std::vector<Vec3d, Eigen::aligned_allocator<Vec3d>> pos;
        pos.reserve(frames.size());
        for (const auto& f : frames) pos.push_back(f->GetOptPose().translation());

        std::vector<std::pair<int, int>> queue(eligible.begin(), eligible.end());
        for (size_t q = 0; q < queue.size(); ++q) {
            const auto [a, b] = queue[q];
            for (int da = -1; da <= 1; ++da) {
                for (int db = -1; db <= 1; ++db) {
                    if (da == 0 && db == 0) continue;
                    const int i = a + da;
                    const int j = b + db;
                    if (i < 0 || j < 0 || i >= static_cast<int>(frames.size()) ||
                        j >= static_cast<int>(frames.size()) || j - i < 20) {
                        continue;
                    }
                    const Vec3d dp = pos[i] - pos[j];
                    if (dp.norm() > 16.0 || std::abs(dp.z()) > 1.2) continue;
                    if (eligible.emplace(i, j).second) {
                        if (eligible.size() >= max_pairs) break;
                        queue.emplace_back(i, j);
                    }
                }
                if (eligible.size() >= max_pairs) break;
            }
            if (eligible.size() >= max_pairs) break;
        }
    }

    // Rank historical anchors per query keyframe by proximity; spend budget of <= 3 anchors/query.
    std::map<int, std::vector<std::pair<double, int>>> by_query;
    for (const auto& [i, j] : eligible) {
        const double d2 =
            (frames[i]->GetOptPose().translation() - frames[j]->GetOptPose().translation()).squaredNorm();
        by_query[j].emplace_back(d2, i);
    }
    std::vector<std::pair<int, int>> ordered_pairs;
    for (auto& [j, items] : by_query) {
        std::sort(items.begin(), items.end());
        for (const auto& [d2, i] : items) {
            ordered_pairs.emplace_back(i, j);
        }
    }

    // Prepare planar representations only for involved revisit keyframes.
    std::map<int, std::unique_ptr<PlanarCloud>> planar_cache;
    for (const auto& [i, j] : ordered_pairs) {
        for (int k : {i, j}) {
            if (!planar_cache.count(k)) {
                planar_cache[k] = PrepareKeyframePlanar(frames[k], 0.40f);
            }
        }
    }

    std::vector<SE3> initial_poses;
    initial_poses.reserve(frames.size());
    for (const auto& f : frames) initial_poses.push_back(f->GetOptPose());

    // Keep horizontal XY & yaw odometry stiff to preserve building wall geometry, while
    // granting physical vertical Z & roll/pitch compliance so direct point-to-plane surface
    // constraints eliminate residual multi-pass layering.
    Mat6d odom_info = info_motion;
    constexpr double kRefineOdomZSigma = 0.40;                     // m -> info_z = 6.25
    constexpr double kRefineOdomRpSigma = 0.85 * M_PI / 180.0;     // rad -> info_rp ~= 18,170
    odom_info(2, 2) = std::min(odom_info(2, 2), 1.0 / (kRefineOdomZSigma * kRefineOdomZSigma));
    const double rp_cap = 4.0 / (kRefineOdomRpSigma * kRefineOdomRpSigma);
    odom_info(3, 3) = std::min(odom_info(3, 3), rp_cap);
    odom_info(4, 4) = std::min(odom_info(4, 4), rp_cap);

    // Relax coarse submap-NDT loop Z and R/P weights so direct LiDAR planar geometry sets exact Z.
    Mat6d loop_info = info_loops;
    loop_info(2, 2) *= 0.05;
    loop_info(3, 3) *= 0.05;
    loop_info(4, 4) *= 0.05;

    // Gentle world-frame gauge prior on XY/yaw/RP to prevent lever-arm swing on open tails
    // while leaving vertical Z virtually unconstrained for planar surface alignment.
    Mat6d prior_info = Mat6d::Zero();
    prior_info(0, 0) = 1.0 / (0.35 * 0.35);
    prior_info(1, 1) = 1.0 / (0.35 * 0.35);
    prior_info(2, 2) = 0.05;
    const double prior_rp = 1.0 / ((1.20 * M_PI / 180.0) * (1.20 * M_PI / 180.0));
    const double prior_yaw = 1.0 / ((0.25 * M_PI / 180.0) * (0.25 * M_PI / 180.0));
    prior_info(3, 3) = prior_rp;
    prior_info(4, 4) = prior_rp;
    prior_info(5, 5) = prior_yaw;

    constexpr double kPairInfoBudget = 520.0;
    constexpr int kMaxFactorsPerPair = 220;
    const double kRoundMaxDist[3] = {0.85, 0.45, 0.25};

    for (int round = 0; round < 3; ++round) {
        miao::OptimizerConfig cfg(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                  miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
        cfg.incremental_mode_ = false;
        cfg.parallel_ = false;
        auto opt = miao::SetupOptimizer<6, 3>(cfg);

        std::vector<std::shared_ptr<miao::VertexSE3>> verts;
        verts.reserve(frames.size());
        for (size_t i = 0; i < frames.size(); ++i) {
            auto v = std::make_shared<miao::VertexSE3>();
            v->SetId(static_cast<int>(i));
            v->SetEstimate(frames[i]->GetOptPose());
            if (i == 0) v->SetFixed(true);
            opt->AddVertex(v);
            verts.push_back(v);
            if (i > 0) {
                auto pe = std::make_shared<WorldPosePriorEdge>();
                pe->SetVertex(0, v);
                pe->SetMeasurement(initial_poses[i]);
                pe->SetInformation(prior_info);
                opt->AddEdge(pe);
            }
        }

        // Sequential odometry edges.
        for (size_t j = 1; j < frames.size(); ++j) {
            auto e = std::make_shared<miao::EdgeSE3>();
            e->SetVertex(0, verts[j - 1]);
            e->SetVertex(1, verts[j]);
            e->SetMeasurement(frames[j - 1]->GetLIOPose().inverse() * frames[j]->GetLIOPose());
            e->SetInformation(odom_info);
            opt->AddEdge(e);
        }

        // Active accepted loop edges (XY/yaw anchored, Z/RP deferred to direct planar geometry).
        for (const auto& le : active_loops) {
            if (le->Level() != 0) continue;
            auto e = std::make_shared<miao::EdgeSE3>();
            e->SetVertex(0, verts.at(le->GetVertex(0)->GetId()));
            e->SetVertex(1, verts.at(le->GetVertex(1)->GetId()));
            e->SetMeasurement(le->GetMeasurement());
            e->SetInformation(loop_info);
            e->SetRobustKernel(le->GetRobustKernel());
            opt->AddEdge(e);
        }

        const double max_dist = kRoundMaxDist[round];
        const float max_d2 = static_cast<float>(max_dist * max_dist);
        std::vector<std::shared_ptr<PointPlaneEdge>> factors;
        std::map<int, int> anchor_cnt;
        size_t pair_cnt = 0;
        double before_cost = 0.0;
        std::vector<int> nn_idx(1);
        std::vector<float> nn_d2(1);

        for (const auto& [i, j] : ordered_pairs) {
            if (anchor_cnt[j] >= 3) continue;
            const auto& tgt = *planar_cache.at(i);
            const auto& src = *planar_cache.at(j);
            if (!tgt.cloud || !src.cloud || tgt.cloud->empty() || src.cloud->empty()) continue;

            const SE3 T_ij = verts[i]->Estimate().inverse() * verts[j]->Estimate();
            std::vector<std::shared_ptr<PointPlaneEdge>> pair_edges;
            const size_t stride = std::max<size_t>(1, src.cloud->size() / kMaxFactorsPerPair);
            for (size_t k = 0; k < src.cloud->size(); k += stride) {
                const Vec3d p = src.cloud->points[k].getVector3fMap().cast<double>();
                const Vec3d q = T_ij * p;
                PointType qp{};
                qp.x = static_cast<float>(q.x());
                qp.y = static_cast<float>(q.y());
                qp.z = static_cast<float>(q.z());
                if (tgt.tree.nearestKSearch(qp, 1, nn_idx, nn_d2) < 1 || nn_d2[0] > max_d2) continue;
                const int ti = nn_idx[0];
                if (!tgt.valid[ti]) continue;
                const Vec3d& n = tgt.normals[ti];
                const Vec3d& c = tgt.centers[ti];
                if (std::abs(n.dot(q - c)) > 0.45) continue;
                auto e = std::make_shared<PointPlaneEdge>();
                e->SetVertex(0, verts[i]);
                e->SetVertex(1, verts[j]);
                e->point = p;
                e->normal = n;
                e->center = c;
                pair_edges.push_back(e);
            }
            if (pair_edges.size() < 25) continue;
            ++anchor_cnt[j];
            ++pair_cnt;
            const double info = kPairInfoBudget / static_cast<double>(pair_edges.size());
            const double cauchy_delta = 0.08 * std::sqrt(info);
            for (auto& e : pair_edges) {
                e->SetInformation(Mat1d::Identity() * info);
                auto rk = std::make_shared<miao::RobustKernelCauchy>();
                rk->SetDelta(cauchy_delta);
                e->SetRobustKernel(rk);
                const double r = e->EvalResidual();
                Vec3d rho;
                rk->Robustify(r * r * info, rho);
                before_cost += rho[0];
                opt->AddEdge(e);
                factors.push_back(e);
            }
        }

        if (factors.size() < 100) {
            break;
        }

        opt->InitializeOptimization(0);
        opt->SetVerbose(false);
        const int iters = opt->Optimize(15);

        double after_cost = 0.0;
        double max_dt = 0.0;
        double max_dr_deg = 0.0;
        bool finite = (iters >= 0);
        for (const auto& e : factors) {
            const double r = e->EvalResidual();
            Vec3d rho;
            e->GetRobustKernel()->Robustify(r * r * e->Information()(0, 0), rho);
            after_cost += rho[0];
        }
        for (size_t i = 0; i < frames.size(); ++i) {
            const SE3 d = initial_poses[i].inverse() * verts[i]->Estimate();
            if (!d.translation().allFinite() || !d.so3().unit_quaternion().coeffs().allFinite()) {
                finite = false;
                break;
            }
            max_dt = std::max(max_dt, d.translation().norm());
            max_dr_deg = std::max(max_dr_deg, d.so3().log().norm() * 180.0 / M_PI);
        }

        LOG(INFO) << "revisit_plane_refine round=" << round << " pairs=" << pair_cnt
                  << " factors=" << factors.size() << " cost=" << before_cost << "->" << after_cost
                  << " max_dt=" << max_dt << "m max_dr=" << max_dr_deg << "deg";

        if (!finite || !std::isfinite(after_cost) || after_cost > before_cost ||
            max_dt > 0.85 || max_dr_deg > 2.5) {
            break;
        }

        for (size_t i = 0; i < frames.size(); ++i) {
            frames[i]->SetOptPose(verts[i]->Estimate());
        }
        res.changed = true;
        res.rounds = round + 1;
        res.pairs = pair_cnt;
        res.factors = factors.size();
    }

    return res;
}

}  // namespace lightning::revisit_refine
