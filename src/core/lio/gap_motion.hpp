#pragma once

#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <vector>

#include "common/point_def.h"

namespace lightning::lio {

// Interpolate the *correction* to a provisional trajectory, not the
// measured motion. Progress is the fraction of uncovered IMU time before
// this return. A known prefix stays fixed and a known suffix moves rigidly.
// Points are expressed in the provisional end IMU frame, including the
// LiDAR lever arm and any motion already measured by the IMU.
class GapMotion {
   public:
    GapMotion(const SE3 &prior, const SE3 &end)
        : prior_(prior), end_(end), w_((prior.so3().inverse() * end.so3()).log()),
          inverse_(RightJacobian(w_).inverse()) {}

    Vec3d World(const Vec3d &p, double progress) const {
        return prior_.so3() * (SO3::exp(progress * w_) * p) +
               prior_.translation() + progress * (end_.translation() - prior_.translation());
    }

    SE3 Correct(const SE3 &knot, double progress) const {
        return SE3(prior_.so3() * SO3::exp(progress * w_) * prior_.so3().inverse() * knot.so3(),
                   World(prior_.inverse() * knot.translation(), progress));
    }

    // d(n^T point_world) for a world translation and right-local rotation
    // of the end pose. The extrinsic rotation is also right-perturbed.
    Eigen::Matrix<double, 1, 12> Row(const Vec3d &p, const SE3 &sensor, const Vec3d &normal, double a,
                                     bool extrinsic) const {
        const Vec3d n = (prior_.so3() * SO3::exp(a * w_)).inverse() * normal;
        const Mat3d spin = a * RightJacobian(a * w_) * inverse_;
        Eigen::Matrix<double, 1, 12> row;
        row.head<3>() = a * normal.transpose();
        row.segment<3>(3) = (sensor * p).cross(n).transpose() * spin;
        if (extrinsic) {
            row.segment<3>(6) = p.cross(sensor.so3().inverse() * n).transpose();
            row.tail<3>() = n.transpose();
        } else {
            row.tail<6>().setZero();
        }
        return row;
    }

   private:
    static Mat3d RightJacobian(const Vec3d &v) {
        const Mat3d A = SO3::hat(v);
        const double t2 = v.squaredNorm();
        if (t2 < 1e-8) return Mat3d::Identity() - .5 * A + (1. / 6.) * A * A;
        const double t = std::sqrt(t2);
        return Mat3d::Identity() - ((1. - std::cos(t)) / t2) * A + ((t - std::sin(t)) / (t * t2)) * A * A;
    }
    SE3 prior_, end_;
    Vec3d w_;
    Mat3d inverse_;
};

// A voxel centroid has no exact acquisition time. Select the nearest real
// point to the cell center and preserve the input ordering for time lookup.
inline CloudPtr TimedVoxels(const CloudPtr &scan, double leaf) {
    CloudPtr out(new PointCloudType);
    if (!scan || !std::isfinite(leaf) || leaf <= 0.) return out;
    std::map<std::array<int64_t, 3>, std::pair<double, size_t>> best;
    for (size_t i = 0; i < scan->size(); ++i) {
        const Vec3d u = scan->points[i].getVector3fMap().cast<double>() / leaf;
        if (!u.allFinite() || u.cwiseAbs().maxCoeff() > 9.e18) continue;
        const Vec3d cell = u.array().floor();
        const std::array<int64_t, 3> key{int64_t(cell.x()), int64_t(cell.y()), int64_t(cell.z())};
        const double cost = (u - cell - Vec3d::Constant(.5)).squaredNorm();
        auto [it, inserted] = best.try_emplace(key, cost, i);
        if (!inserted && cost < it->second.first) it->second = {cost, i};
    }
    std::vector<size_t> ids;
    ids.reserve(best.size());
    for (const auto &item : best) ids.push_back(item.second.second);
    std::sort(ids.begin(), ids.end());
    out->header = scan->header;
    out->reserve(ids.size());
    for (size_t id : ids) out->push_back(scan->points[id]);
    return out;
}

}  // namespace lightning::lio
