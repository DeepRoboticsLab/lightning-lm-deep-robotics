#pragma once

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <vector>

namespace lightning::lio::parallax {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Points = std::vector<Vec>;

// Estimate a local surface directly in the scan. Its normal need not be
// vertical. The predicted normal selects the side, not the plane offset.
template <class Cloud>
inline Points Beyond(const Cloud &cloud, const Vec &up) {
    Points close;
    for (const auto &point : cloud) {
        const Vec p = point.getVector3fMap().template cast<double>();
        if (p.squaredNorm() < 3.5 * 3.5 && p.dot(up) < 0.) close.push_back(p);
    }
    Vec origin = Vec::Zero();
    Vec axis = up;
    for (const double tolerance : {.20, .07, .03}) {
        if (close.size() < 12) return {};
        origin.setZero();
        for (const auto &p : close) origin += p;
        origin /= double(close.size());
        Mat gram = Mat::Zero();
        for (const auto &p : close) gram.noalias() += (p - origin) * (p - origin).transpose();
        Eigen::SelfAdjointEigenSolver<Mat> eig;
        eig.computeDirect(gram);
        if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < .005 * close.size()) return {};
        axis = eig.eigenvectors().col(0);
        if (up.dot(axis) < 0) axis = -axis;
        close.erase(std::remove_if(close.begin(), close.end(), [&](const Vec &p) {
            return std::abs(axis.dot(p - origin)) > tolerance;
        }), close.end());
    }
    if (close.size() < 12 || axis.dot(up) < .85) return {};
    Points points;
    for (const auto &point : cloud) {
        const Vec p = point.getVector3fMap().template cast<double>();
        const double square = p.squaredNorm();
        if (square > 3.5 * 3.5 && square < 60. * 60. && axis.dot(p - origin) > .50) points.push_back(p);
    }
    constexpr std::size_t budget = 256;
    if (points.size() > budget) {
        for (std::size_t i = 0; i < budget; ++i) points[i] = points[i * points.size() / budget];
        points.resize(budget);
    }
    return points;
}

struct Stats {
    Vec sum = Vec::Zero();
    double weight = 0.;
    unsigned supported = 0;
};

// Equal total mass for either scan. In the old sensor frame, a stationary
// world return a should satisfy a == R_old_from_new * b + translation.
inline Stats Direction(const Points &fixed, const Points &query, const Vec &translation, double width) {
    Stats out;
    const double inv = 1. / (width * width);
    for (const auto &p : query) {
        const Vec shifted = p + translation;
        double best = 16. * width * width;
        const Vec *neighbor = nullptr;
        for (const auto &a : fixed) {
            const double square = (a - shifted).squaredNorm();
            if (square < best) {
                best = square;
                neighbor = &a;
            }
        }
        if (!neighbor) continue;
        const double w = std::exp(-best * inv);
        out.sum += w * (*neighbor - p);
        out.weight += w;
        if (best < .16) ++out.supported;
    }
    out.sum /= double(query.size());
    out.weight /= double(query.size());
    return out;
}

inline bool Fit(const Points &a, const Points &b, Vec &t, double &coverage) {
    if (std::min(a.size(), b.size()) < 8) return false;
    t.setZero();
    for (const double width : {.85, .40}) {
        int count = width > .6 ? 10 : 6;
        while (count-- > 0) {
            const Stats first = Direction(a, b, t, width);
            const Stats other = Direction(b, a, -t, width);
            if (std::min(first.weight, other.weight) < 1.e-4) return false;
            const Vec next = (first.sum - other.sum) / (first.weight + other.weight);
            const double change = (t - next).norm();
            t = next;
            if (change < 1.e-4) break;
        }
    }
    const Stats first = Direction(a, b, t, .40);
    const Stats other = Direction(b, a, -t, .40);
    coverage = std::min(first.weight, other.weight);
    if (std::min(first.supported, other.supported) < 6 || coverage < .12) return false;
    const Vec difference = first.sum / first.weight + other.sum / other.weight;
    if (!t.allFinite() || difference.norm() > .18) return false;
    if (t.norm() > .15) {
        const double reverse = Direction(a, b, -t, .40).weight + Direction(b, a, t, .40).weight;
        if (first.weight + other.weight < 1.12 * reverse) return false;
    }
    return true;
}

// Restrict this auxiliary observation to the two weak tangent directions.
// The plane-normal translation and the rotational equations stay native.
template <class Cloud>
inline bool Prepare(const Cloud &last, const Cloud &scan, const Mat &old_R, const Vec &old_t,
                    const Mat &current_R, const Vec &gravity, double stamp,
                    const Eigen::MatrixXd &H, Eigen::VectorXd &term) {
    term.resize(0);
    if (H.rows() < 12 || !gravity.allFinite() || gravity.squaredNorm() < 1.) return false;
    Mat info;
    for (int k = 0; k < 3; ++k)
        for (int j = 0; j <= k; ++j) info(j, k) = info(k, j) = H.col(k).dot(H.col(j));
    Eigen::SelfAdjointEigenSolver<Mat> eig;
    eig.computeDirect(info);
    const double limit = .025 * info.trace();
    if (eig.info() != Eigen::Success || limit < 1.e-6 || eig.eigenvalues()[1] >= limit) return false;
    Vec axis = eig.eigenvectors().col(2);
    if (axis.dot(gravity) > 0.) axis = -axis;
    const Points a = Beyond(last, old_R.transpose() * axis);
    if (a.size() < 8) return false;
    Points b = Beyond(scan, current_R.transpose() * axis);
    const Mat rotate = old_R.transpose() * current_R;
    for (auto &p : b) p = rotate * p;
    double coverage = 0.;
    Vec shift;
    if (!Fit(a, b, shift, coverage)) return false;
    // Iterations of the same filter update must use one observation, formed
    // from the predicted rotation before any range corrections were applied.
    term.resize(13);
    term.segment<3>(4)=old_t;
    term(0) = stamp;
    term.segment<3>(1) = old_t + old_R * shift;
    for (int k = 0; k < 2; ++k) {
        const double weak = 1. - std::clamp(eig.eigenvalues()[k] / limit, 0., 1.);
        term.segment<3>(7 + 3 * k) = std::sqrt(.5 * coverage * weak) * eig.eigenvectors().col(k);
    }
    return true;
}

inline void Add(const Eigen::VectorXd &term, double stamp, const Vec &position,
                Eigen::MatrixXd &H, Eigen::VectorXd &residual) {
    if (term.size() != 13 || term(0) != stamp) return;
    // Preserve the full six-degree-of-freedom surface and inertial update.
    // This pair of extra translation rows has no independent yaw or pitch.
    // Test the current linearization point against the relative translation
    // in the same coordinates, without a designated direction of travel.
    const Vec base = term.segment<3>(4);
    const Vec sensed = term.segment<3>(1) - base;
    const Vec step = position - base;
    constexpr double half_width = .20;
    const bool opposed = sensed.dot(step)<0. &&
                         (sensed-step).squaredNorm()>half_width*half_width;
    const bool ignore = opposed;
    if (ignore) return;
    const auto size = H.rows();
    H.conservativeResize(size + 2, Eigen::NoChange);
    residual.conservativeResize(size + 2);
    H.bottomRows(2).setZero();
    for (int k = 0; k < 2; ++k) {
        const Vec direction = term.segment<3>(7 + 3 * k);
        H.block<1, 3>(size + k, 0) = direction.transpose();
        residual(size + k) = direction.dot(term.segment<3>(1) - position);
    }
}
}  // namespace lightning::lio::parallax
