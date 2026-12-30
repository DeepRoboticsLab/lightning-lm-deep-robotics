#pragma once

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include "common/point_def.h"

namespace lightning::lio {

// A handful of returns on the same beam trace can fit an arbitrary normal
// with an excellent residual. Use the two in-plane spreads to distinguish a
// surface from a curve, and fit about the centroid even at the world origin.
inline bool FitSurface(const PointVector &points, float tolerance, Eigen::Vector4f &plane) {
    if (points.size() < 4 || !(tolerance > 0)) return false;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto &p : points) mean += p.getVector3fMap().cast<double>();
    mean /= double(points.size());
    Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
    for (const auto &p : points) {
        const Eigen::Vector3d d = p.getVector3fMap().cast<double>() - mean;
        C.noalias() += d * d.transpose();
    }
    C /= double(points.size());
    if (!C.allFinite()) return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spectrum;
    spectrum.computeDirect(C);
    if (spectrum.info() != Eigen::Success) return false;
    const auto &v = spectrum.eigenvalues();
    // Require at least 4 cm RMS lateral support and a resolved normal.
    if (v[1] < std::max(.0016, .02 * v[2]) || v[0] > .10 * v[1]) return false;
    const Eigen::Vector3d normal = spectrum.eigenvectors().col(0);
    const double offset = -normal.dot(mean);
    for (const auto &p : points) {
        if (std::abs(normal.dot(p.getVector3fMap().cast<double>()) + offset) > tolerance) return false;
    }
    plane.head<3>() = normal.cast<float>();
    plane.w() = static_cast<float>(offset);
    return plane.allFinite();
}

}  // namespace lightning::lio
