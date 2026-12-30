#pragma once
// Minimal L0 PC refine helper: query single keyframe cloud vs anchor +/- pad submap.
#include "common/eigen_types.h"
#include "common/keyframe.h"
#include "utils/pointcloud_utils.h"

#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace lightning {
namespace l0_pc {

struct Result {
    bool converged = false;
    SE3 T_refined;
    double inlier_ratio = 0.0;
    double median = 1e9;
    double p90 = 1e9;
    int inliers = 0;
    int source_points = 0;
    double trans_delta = 0.0;
    double rot_delta_deg = 0.0;
};

inline Result RefineQueryToAnchor(const std::vector<Keyframe::Ptr>& kfs,
                                  int query_id, int anchor_id,
                                  const SE3& T_aq_init,
                                  int anchor_pad = 5,
                                  double voxel = 0.25,
                                  int gicp_max_iters = 25,
                                  double gicp_max_corr = 0.8,
                                  double inlier_dist = 0.45,
                                  int min_points = 50) {
    Result out;
    const int n = static_cast<int>(kfs.size());
    if (query_id < 0 || query_id >= n || anchor_id < 0 || anchor_id >= n) return out;
    CloudPtr query_cloud = kfs[query_id]->GetCloud();
    if (!query_cloud || query_cloud->empty()) return out;
    CloudPtr source = VoxelGrid(query_cloud, static_cast<float>(voxel));
    if (!source || source->size() < static_cast<size_t>(std::max(1, min_points))) return out;

    const int a0 = std::max(0, anchor_id - anchor_pad);
    const int a1 = std::min(n - 1, anchor_id + anchor_pad);
    CloudPtr target(new PointCloudType);
    const SE3 Ta_inv = kfs[anchor_id]->GetOptPose().inverse();
    int used = 0;
    for (int k = a0; k <= a1; ++k) {
        CloudPtr c = kfs[k]->GetCloud();
        if (!c || c->empty()) continue;
        const SE3 Tak = Ta_inv * kfs[k]->GetOptPose();
        CloudPtr ct(new PointCloudType);
        pcl::transformPointCloud(*c, *ct, Tak.matrix());
        *target += *ct;
        ++used;
    }
    if (target->empty()) return out;
    CloudPtr target_down = VoxelGrid(target, static_cast<float>(voxel));
    if (!target_down || target_down->size() < static_cast<size_t>(std::max(1, min_points))) return out;

    const SE3 init_q_to_a = T_aq_init.inverse();
    pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
    gicp.setInputTarget(target_down);
    gicp.setInputSource(source);
    gicp.setMaximumIterations(std::max(5, gicp_max_iters));
    gicp.setMaxCorrespondenceDistance(gicp_max_corr);
    gicp.setTransformationEpsilon(1e-4);
    gicp.setCorrespondenceRandomness(10);
    CloudPtr aligned(new PointCloudType);
    gicp.align(*aligned, init_q_to_a.matrix().cast<float>());
    if (!gicp.hasConverged() || !aligned || aligned->empty()) {
        LOG(INFO) << "L0_PC_REFINE a=" << anchor_id << " q=" << query_id
                  << " anchor_frames=[" << a0 << "," << a1 << "] used=" << used
                  << " target_points=" << target_down->size() << " source_points=" << source->size()
                  << " converged=0";
        return out;
    }
    const Eigen::Matrix4f tf = gicp.getFinalTransformation();
    if (!tf.allFinite()) return out;
    const Eigen::Matrix4d tfd = tf.cast<double>();
    const SE3 T_meas(Eigen::Quaterniond(tfd.block<3, 3>(0, 0)).normalized(),
                     tfd.block<3, 1>(0, 3));
    const SE3 delta = init_q_to_a.inverse() * T_meas;
    out.trans_delta = delta.translation().norm();
    out.rot_delta_deg = delta.so3().log().norm() * 180.0 / M_PI;

    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(target_down);
    std::vector<float> dists;
    dists.reserve(aligned->size());
    std::vector<int> nn(1);
    std::vector<float> d2(1);
    int inliers = 0;
    const double inlier_d2 = inlier_dist * inlier_dist;
    for (const auto& p : aligned->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        if (tree.nearestKSearch(p, 1, nn, d2) > 0) {
            dists.push_back(std::sqrt(std::max(0.0f, d2[0])));
            if (d2[0] <= inlier_d2) ++inliers;
        }
    }
    if (dists.empty()) return out;
    std::nth_element(dists.begin(), dists.begin() + dists.size() / 2, dists.end());
    out.median = dists[dists.size() / 2];
    std::vector<float> sorted_dists = dists;
    const size_t p90_idx = std::min(sorted_dists.size() - 1,
                                    static_cast<size_t>(0.90 * (sorted_dists.size() - 1)));
    std::nth_element(sorted_dists.begin(), sorted_dists.begin() + p90_idx, sorted_dists.end());
    out.p90 = sorted_dists[p90_idx];
    out.inliers = inliers;
    out.inlier_ratio = static_cast<double>(inliers) / static_cast<double>(source->size());
    out.source_points = static_cast<int>(source->size());
    out.T_refined = T_meas.inverse();
    out.converged = true;
    LOG(INFO) << "L0_PC_REFINE a=" << anchor_id << " q=" << query_id
              << " anchor_frames=[" << a0 << "," << a1 << "] used=" << used
              << " target_points=" << target_down->size() << " source_points=" << source->size()
              << " converged=1 inlier_ratio=" << out.inlier_ratio
              << " median=" << out.median << " p90=" << out.p90
              << " inliers=" << out.inliers
              << " dt=" << out.trans_delta << " dr_deg=" << out.rot_delta_deg;
    return out;
}

}  // namespace l0_pc
}  // namespace lightning
