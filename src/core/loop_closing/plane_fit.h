#pragma once
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <pcl/kdtree/kdtree_flann.h>
#include "common/point_def.h"
#include "common/eigen_types.h"

namespace lightning {
// Refine an NDT proposal against rigid scan geometry close to its own timestamp.
// Use all visible plane orientations. The optimizer never receives a height,
// horizontal surface label, or target position.
inline bool RefinePlanes(const CloudPtr& target, const CloudPtr& source, Mat4f& transform,
                         Mat6d* metric = nullptr) {
    if (metric) metric->setZero();
    if (!target || !source || target->size() < 100 || source->size() < 100) return false;
    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(target);
    const SO3 start(Quatd(transform.topLeftCorner<3,3>().cast<double>()).normalized());
    const Vec3d origin = transform.topRightCorner<3,1>().cast<double>();
    SO3 rotation = start;
    Vec3d position = origin;
    std::vector<float> distances(8);
    std::vector<int> ids(8);
    const size_t n = std::min<size_t>(source->size(), 2400);
    Mat6d normal_matrix = Mat6d::Zero();
    for (int it = 0; it < 7; ++it) {
        Mat6d H = Mat6d::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        const double sigma = std::max(0.04, 0.15 - 0.025 * it);
        double support = 0.;
        for (size_t i = 0; i < n; ++i) {
            const Vec3d x = rotation * source->at(i * source->size() / n).getVector3fMap().cast<double>();
            if (x.squaredNorm() < 1 || x.squaredNorm() > 40 * 40) continue;
            const Vec3d y = x + position;
            PointType point;
            point.getVector3fMap() = y.cast<float>();
            if (tree.nearestKSearch(point, 8, ids, distances) != 8 || distances[0] > .36f ||
                distances[7] > .81f) continue;
            Vec3f mean = Vec3f::Zero();
            for (int id : ids) mean += target->at(id).getVector3fMap();
            mean /= ids.size();
            Mat3f cov = Mat3f::Zero();
            for (int id : ids) {
                const Vec3f delta = target->at(id).getVector3fMap() - mean;
                cov.noalias() += delta * delta.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Mat3f> eig;
            eig.computeDirect(cov / ids.size());
            if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < .002f ||
                eig.eigenvalues()[0] > .1f * eig.eigenvalues()[1]) continue;
            const Vec3d normal = eig.eigenvectors().col(0).cast<double>();
            const double error = normal.dot(mean.cast<double>() - y);
            const double w = 1. / (1. + std::pow(error / sigma, 2));
            Eigen::Matrix<double, 6, 1> J;
            J << normal, x.cross(normal);
            H.noalias() += w * J * J.transpose();
            b.noalias() += w * J * error;
            support += w;
        }
        if (support < std::max(65., .12 * n)) return false;
        // A horizontal surface alone cannot resolve in-plane motion.
        // Retain the multi-resolution seed along weakly observed axes.
        // Normalize by robust support. The seed prior is not an observation.
        normal_matrix = H / support;
        const double prior = .003 * support;
        H.diagonal().head<3>().array() += prior;
        H.diagonal().tail<3>().array() += 64 * prior;
        b.head<3>() += prior * (origin - position);
        b.tail<3>() += (64 * prior) * (start * rotation.inverse()).log();
        const Eigen::Matrix<double, 6, 1> dx = H.ldlt().solve(b);
        if (!dx.allFinite()) return false;
        position += dx.head<3>();
        rotation = SO3::exp(dx.tail<3>()) * rotation;
        if ((position - origin).norm() > .4 || (rotation * start.inverse()).log().norm() > .045) return false;
        if (dx.head<3>().norm() + 8 * dx.tail<3>().norm() < .001) break;
    }
    if (metric) {
        // Miao's EdgeSE3 error is measurement^{-1} * prediction.
        // Rotate into the anchor frame and convert the quaternion vector
        // residual to a small rotation in radians before applying J.
        Mat6d basis = Mat6d::Zero();
        basis.topLeftCorner<3, 3>() = rotation.matrix();
        basis.bottomRightCorner<3, 3>() = 2.0 * rotation.matrix();
        *metric = basis.transpose() * normal_matrix * basis;
    }
    transform = SE3(rotation, position).matrix().cast<float>();
    return true;
}

inline Mat6d RegistrationInformation(const Mat6d& base, const Mat6d& metric) {
    if (!metric.allFinite() || metric.isZero()) return base;
    // Whiten the local error with the configured translation and rotation
    // scales. Along an eigenvector, the information gain is 8*l/(l+s^2)
    // where l is mean squared point displacement for a one-sigma change.
    // Bound the improvement in standard deviation to 3x even with many
    // correlated returns. A direction absent from the fit keeps its prior.
    constexpr double scale2 = .10 * .10;
    const Vec6d inv_std = base.diagonal().cwiseSqrt();
    const Vec6d sd = inv_std.cwiseInverse();
    Mat6d h = sd.asDiagonal() * metric * sd.asDiagonal();
    h.diagonal().array() += scale2;
    const Eigen::LDLT<Mat6d> factor(h);
    if (factor.info() != Eigen::Success || !factor.isPositive()) return base;
    const Mat6d gain = Mat6d::Identity() - scale2 * factor.solve(Mat6d::Identity());
    const Mat6d info = base + inv_std.asDiagonal() * (8.0 * gain) * inv_std.asDiagonal();
    if (!info.allFinite()) return base;
    return .5 * (info + info.transpose());
}
} // namespace lightning
