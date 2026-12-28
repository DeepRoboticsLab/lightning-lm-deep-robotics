#pragma once
#include <cstddef>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include "core/loop_closing/target_grid.h"
#include "common/keyframe.h"
#include "core/loop_closing/plane_fit.h"
#include "utils/pointcloud_utils.h"

namespace lightning::structure {
// Local surface evidence supporting a previously accepted revisit. All point
// normals come from measured neighborhoods and are free to follow slopes.
struct Overlap {
    SE3 measurement;
    Mat6d metric = Mat6d::Zero();

    // Check held-out samples against the two unused scans adjacent to the
    // training anchor. A bad proposal cannot discard unsupported samples
    // from the denominator. Cap costs for occluded returns.
    static bool Check(const CloudPtr& validation, const CloudPtr& samples, const SE3& old_pose,
                      const SE3& new_pose) {
        if (!validation || validation->size() < 80 || samples->size() < 70) return false;
        pcl::KdTreeFLANN<PointType> tree;
        tree.setInputCloud(validation);
        std::vector<int> ids(1);
        std::vector<float> distances(1);
        const auto cost = [&](const Vec3d& p) {
            PointType q;
            q.getVector3fMap() = p.cast<float>();
            if (tree.nearestKSearch(q, 1, ids, distances) != 1) return .16;
            return std::min(.16, double(distances[0]));
        };
        double before = 0., after = 0.;
        size_t matches = 0;
        const size_t n = std::min<size_t>(700, samples->size());
        for (size_t k = 0; k < n; ++k) {
            const Vec3d v = samples->at(k * samples->size() / n).getVector3fMap().cast<double>();
            const double error = cost(new_pose * v);
            before += cost(old_pose * v);
            after += error;
            matches += error < .25 * .25;
        }
        return matches >= std::max<size_t>(40, n / 4) && after <= before;
    }

    bool Fit(const std::vector<Keyframe::Ptr>& frames, size_t i, size_t j, size_t age,
             const SE3& initial, double threshold) {
        CloudPtr train(new PointCloudType), test(new PointCloudType);
        const SE3 center = frames.at(i)->GetLIOPose().inverse();
        for (int offset : {-2, -1, 0, 1, 2}) {
            if (int(i) + offset < 0 || int(i) + offset + int(age) > int(j)) continue;
            auto k = frames.at(int(i) + offset);
            const auto cloud = k->GetCloud();
            if (!cloud || cloud->empty()) continue;
            PointCloudType local;
            pcl::transformPointCloud(*cloud, local, (center * k->GetLIOPose()).matrix());
            *(offset % 2 ? test : train) += local;
        }
        auto source = frames.at(j)->GetCloud();
        if (!source || source->size() < 300 || train->size() < 120 || test->size() < 120) return false;
        CloudPtr observed(new PointCloudType), held(new PointCloudType);
        for (size_t k = 0; k < source->size(); ++k) {
            const auto& p = source->at(k);
            const float d = p.getVector3fMap().squaredNorm();
            if (d > 1.f && d < 32.f * 32.f) (k % 3 ? observed : held)->push_back(p);
        }
        if (observed->size() < 100 || held->size() < 70) return false;
        const auto ref = VoxelGrid(train, .15f);
        const auto query = VoxelGrid(observed, .24f);
        if (!ref || !query || ref->size() < 120 || query->size() < 120) return false;
        LoopNdt<PointType> ndt;
        ndt.setTransformationEpsilon(.03);
        ndt.setStepSize(.25);
        ndt.setMaximumIterations(9);
        ndt.setResolution(1.0);
        if (!ndt.SetSearchableTarget(ref)) return false;
        ndt.setInputSource(query);
        PointCloudType aligned;
        ndt.align(aligned, initial.matrix().cast<float>());
        Mat4f proposal = ndt.getFinalTransformation();
        const double score = ndt.getTransformationProbability();
        if (!std::isfinite(score) || !(score > threshold) || !ndt.hasConverged() || !proposal.allFinite())
            return false;
        if (!RefinePlanes(ref, query, proposal, &metric) || !metric.allFinite()) return false;
        const Quatd rotation(proposal.topLeftCorner<3, 3>().cast<double>());
        measurement = SE3(rotation.normalized(), proposal.topRightCorner<3, 1>().cast<double>());
        const SE3 delta = initial.inverse() * measurement;
        if (delta.translation().norm() > .45 || delta.so3().log().norm() > .05) return false;
        return Check(VoxelGrid(test, .16f), VoxelGrid(held, .22f), initial, measurement);
    }
};
}  // namespace lightning::structure
