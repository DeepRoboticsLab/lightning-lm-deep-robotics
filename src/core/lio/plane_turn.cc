#include "core/lio/plane_turn.h"

#include <Eigen/Eigenvalues>
#include <array>
#include <random>
#include <set>
#include <vector>

namespace lightning::lio {
namespace {
struct Ray {
    Vec3d p;
    double phase;
};
struct Patch {
    Vec3d normal;
    Vec3d center;
    double distance;
    double phase;
};

// Require a common, spatially spread, thin surface in three distinct time
// intervals. Count one raw observation per small cell in each interval.
std::optional<Patch> Fit(const std::vector<Ray> &points) {
    const size_t size = points.size();
    constexpr size_t minimum = 32;
    constexpr double band = .025;
    if (size < minimum) return {};
    std::minstd_rand random;
    size_t best = 0;
    Patch p{};
    for (int trial = 0; trial < 64; ++trial) {
        const Vec3d &a = points[random() % size].p;
        const Vec3d &b = points[random() % size].p;
        const Vec3d &c = points[random() % size].p;
        Vec3d normal = (b - a).cross(c - a);
        if (normal.squaredNorm() < .15 * .15) continue;
        normal.normalize();
        const double d = normal.dot(a);
        if (std::abs(d) < .25) continue;
        size_t count = 0;
        for (const auto &ray : points) count += std::abs(normal.dot(ray.p) - d) < band;
        if (count <= best) continue;
        best = count;
        p.normal = normal;
        p.distance = d;
    }
    if (best < minimum || best * 2 <= size) return {};
    for (int step = 0; step < 3; ++step) {
        Vec3d sum = Vec3d::Zero();
        Mat3d second = Mat3d::Zero();
        double phase = 0.;
        size_t count = 0;
        for (const auto &ray : points) {
            if (std::abs(p.normal.dot(ray.p) - p.distance) >= band) continue;
            sum += ray.p;
            second.noalias() += ray.p * ray.p.transpose();
            phase += ray.phase;
            ++count;
        }
        if (count < minimum || count * 2 <= size) return {};
        p.center = sum / count;
        p.phase = phase / count;
        const Mat3d covariance = second / count - p.center * p.center.transpose();
        Eigen::SelfAdjointEigenSolver<Mat3d> eig(covariance);
        if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < .18 * .18 ||
            eig.eigenvalues()[0] > .012 * .012) return {};
        p.normal = eig.eigenvectors().col(0);
        if (p.normal.dot(p.center) < 0.) p.normal *= -1.;
        p.distance = p.normal.dot(p.center);
    }
    return p;
}
}  // namespace

std::optional<PlaneTurn> PlaneTurn::Estimate(const PointCloudType &cloud, const PointCloudType &sample,
                                             const SE3 &sensor, const SE3 &prior, double end_ms, double span_ms) {
    if (!(span_ms > 70. && span_ms <= 125.) || !std::isfinite(end_ms)) return {};
    std::array<std::vector<Ray>, 3> windows;
    std::array<std::set<std::array<int, 3>>, 3> used;
    // TimedVoxels selects real firings in time order. Exclude every sampled
    // timestamp, including ties and the points reserved for validation.
    size_t cursor = 0;
    for (const auto &point : cloud) {
        while (cursor < sample.size() && sample[cursor].timestamp < point.timestamp) ++cursor;
        if (cursor < sample.size() && sample[cursor].timestamp == point.timestamp) continue;
        const double t = 1. + (point.timestamp - end_ms) / span_ms;
        if (!(t >= 0. && t <= 1.)) continue;
        const int w = t <= .12 ? 0 : t >= .88 ? 2 : std::abs(t - .5) <= .06 ? 1 : -1;
        if (w < 0 || windows[w].size() >= 512) continue;
        const Vec3d x = sensor * point.getVector3fMap().cast<double>().eval();
        if (!(x.squaredNorm() < max_range * max_range && x.squaredNorm() > .3 * .3)) continue;
        const Vec3d cell = (x / .064).array().floor();
        if (!used[w].insert({int(cell.x()), int(cell.y()), int(cell.z())}).second) continue;
        windows[w].push_back({x, t});
    }
    const auto a = Fit(windows[0]), b = Fit(windows[1]), c = Fit(windows[2]);
    if (!a || !b || !c) return {};
    for (const auto *other : {&*b, &*c}) {
        if (std::abs(a->distance - other->distance) > .09 || (a->center - other->center).norm() > 1.5 ||
            a->normal.dot(other->normal) < .96) return {};
    }

    // In this frame each residual rotation takes the observed normal back
    // to the first one. Fit a quadratic in elapsed time and anchor it at
    // zero. Translation and the unseen spin still require map matching.
    const auto slope = [&](const Patch &p) -> Vec3d {
        const Vec3d axis = p.normal.cross(a->normal);
        const double sine = axis.norm();
        if (sine < 1.e-9) return Vec3d::Zero();
        return axis * (std::atan2(sine, p.normal.dot(a->normal)) / (sine * (p.phase - a->phase)));
    };
    const Vec3d final = slope(*c);
    const Vec3d bend = (final - slope(*b)) / (c->phase - b->phase);
    const Vec3d turn = final - (c->phase + a->phase - 1.) * bend;
    if (turn.norm() < .035 || turn.norm() > .30 ||
        std::max((turn - bend).norm(), (turn + bend).norm()) > .006 * span_ms) return {};
    return PlaneTurn{turn, bend, prior};
}

}  // namespace lightning::lio
