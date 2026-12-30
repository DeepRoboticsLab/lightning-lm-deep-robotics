#include "core/loop_closing/revisit_planes.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <limits>
#include <glog/logging.h>
#include <numeric>

namespace lightning::revisit {
namespace {
using Points = std::vector<Vec3d>;
using Cell = std::array<int, 3>;
constexpr double kRadius = .55;
constexpr int kNeighbors = 10;

Cell cell(const Vec3d& point, double side) {
    return {int(std::floor(point.x() / side)), int(std::floor(point.y() / side)),
            int(std::floor(point.z() / side))};
}

// Radius-limited nearest neighbors. Keep double precision in the query
// frame. Ties use the lexicographic voxel order, not the traversal order.
template<int N>
struct Nearest {
    std::array<std::pair<double, int>, N> best;
    Nearest() { best.fill({kRadius * kRadius, -1}); }
    void add(double d2, int id) {
        const auto v = std::make_pair(d2, id);
        if (v >= best.back()) return;
        int i = N - 1;
        while (i && v < best[i - 1]) {
            best[i] = best[i - 1];
            --i;
        }
        best[i] = v;
    }
};

struct Neighborhood {
    const Points& pts;
    std::vector<int> index;
    std::vector<double> boundary;
    explicit Neighborhood(const Points& p) : pts(p), index(p.size()), boundary(p.size()) {
        std::iota(index.begin(), index.end(), 0);
        split(0, int(p.size()), 0);
    }
    void split(int lo, int hi, int axis) {
        if (hi - lo <= 12) return;
        const int mid = (hi + lo) / 2;
        auto less = [&](int a, int b) { return pts[a][axis] < pts[b][axis]; };
        std::nth_element(index.begin() + lo, index.begin() + mid, index.begin() + hi, less);
        // Recursive sorting of the upper half can move its first element.
        boundary[mid] = pts[index[mid]][axis];
        split(lo, mid, (axis + 1) % 3);
        split(mid, hi, (axis + 1) % 3);
    }
    template<int N>
    void visit(const Vec3d& q, Nearest<N>& out, int lo, int hi, int axis) const {
        if (hi - lo <= 12) {
            for (int i = lo; i < hi; ++i) out.add((q - pts[index[i]]).squaredNorm(), index[i]);
            return;
        }
        const int mid = (lo + hi) / 2;
        const double delta = q[axis] - boundary[mid];
        const int next = (axis + 1) % 3;
        visit(q, out, delta < 0 ? lo : mid, delta < 0 ? mid : hi, next);
        if (delta * delta <= out.best.back().first)
            visit(q, out, delta < 0 ? mid : lo, delta < 0 ? hi : mid, next);
    }
    template<int N>
    Nearest<N> query(const Vec3d& q) const {
        Nearest<N> out;
        visit(q, out, 0, int(pts.size()), 0);
        return out;
    }
};

struct Surface {
    Points points, normals;
};

Surface describe(const std::vector<Keyframe::Ptr>& frames, const std::vector<SE3>& pose, int i, int j) {
    std::map<Cell, Vec3d> voxels;
    const int span = i == j ? 0 : 2;
    for (int k = i - span; k <= i + span; k += 2) {
        const auto& frame = frames[k];
        const auto cloud = frame->GetCloud();
        if (!cloud || cloud->size() > 200000) return {};
        const auto state = frame->GetState();
        const SE3 lidar(state.offset_R_lidar_, state.offset_t_lidar_);
        const SE3 transform = k == j ? lidar : pose[j].inverse() * pose[k] * lidar;
        if (!transform.matrix().allFinite() || transform.translation().norm() > 100.) return {};
        for (const auto& pt : *cloud) {
            const Vec3d p(pt.x, pt.y, pt.z);
            const double r2 = p.squaredNorm();
            if (!(r2 > 2.25 && r2 < 28. * 28.)) continue;
            const Vec3d q = transform * p;
            voxels.emplace(cell(q, .16), q);
            if (voxels.size() > 60000) return {};
        }
    }
    Points input;
    input.reserve(voxels.size());
    for (const auto& item : voxels) input.push_back(item.second);
    const Neighborhood neighbors(input);
    Surface result;
    for (const Vec3d& q : input) {
        const auto hit = neighbors.query<kNeighbors>(q);
        if (hit.best.back().second < 0) continue;
        Vec3d center = Vec3d::Zero();
        for (auto v : hit.best) center += input[v.second];
        center /= kNeighbors;
        Mat3d cov = Mat3d::Zero();
        for (auto v : hit.best) {
            const Vec3d r = input[v.second] - center;
            cov.noalias() += r * r.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Mat3d> es(cov / kNeighbors);
        if (es.info() != Eigen::Success) continue;
        const auto& ev = es.eigenvalues();
        if (ev[0] < .035 * .035 && ev[1] > .065 * .065 && ev[0] * 8. < ev[1]) {
            result.points.push_back(q);
            result.normals.push_back(es.eigenvectors().col(0));
        }
    }
    return result;
}

struct Row {
    Vec6d j;
    double residual, d2;
};
using Rows = std::vector<Row>;

bool collect(const Surface& target, const Surface& source, Rows& train, Rows& test) {
    if (target.points.size() < 40 || source.points.size() < 40) return false;
    const Neighborhood lookup(target.points);
    std::map<Cell, Row> best;
    for (size_t k = 0; k < source.points.size(); ++k) {
        const Vec3d& q = source.points[k];
        const auto hit = lookup.query<1>(q).best[0];
        if (hit.second < 0) continue;
        const Vec3d& n = target.normals[hit.second];
        if (std::abs(n.dot(source.normals[k])) <= std::cos(M_PI / 12.)) continue;
        const auto key = cell(q, .50);
        auto it = best.find(key);
        if (it != best.end() && it->second.d2 <= hit.first) continue;
        Row row;
        row.j << n, q.cross(n);
        row.residual = n.dot(q - target.points[hit.second]);
        row.d2 = hit.first;
        best.insert_or_assign(key, row);
    }
    if (best.size() < 60) return false;
    for (const auto& item : best) {
        const auto& key = item.first;
        auto& partition = (key[0] + key[1] + key[2]) % 2 == 0 ? train : test;
        partition.push_back(item.second);
    }
    return train.size() >= 24 && test.size() >= 24;
}

// Only train on one parity of the half-meter voxels. Keep the observable
// eigenvectors instead of regularizing a flat wall into a full pose fix.
bool fit(const Rows& train, const Rows& test, const Vec6d& noise, Link& out) {
    Vec6d scale;
    scale << .25, .25, .25, .035, .035, .035;
    Vec6d x = Vec6d::Zero();
    Eigen::SelfAdjointEigenSolver<Mat6d> eig;
    int first = 6;
    for (double sigma : {.20, .12, .075, .05}) {
        for (int iter = 0; iter < 3; ++iter) {
            Mat6d h = Mat6d::Zero();
            Vec6d b = Vec6d::Zero();
            for (const auto& row : train) {
                Vec6d a = row.j.cwiseProduct(scale);
                const double r = (row.residual + a.dot(x)) / sigma;
                const double wt = 1. / (1. + r * r);
                h.noalias() += wt * a * a.transpose();
                b += wt * row.residual * a;
            }
            eig.compute(h);
            if (eig.info() != Eigen::Success || !(eig.eigenvalues()[5] > 0.)) return false;
            x.setZero();
            first = 6;
            for (int k = 5; k >= 0 && eig.eigenvalues()[k] > .025 * eig.eigenvalues()[5]; --k) {
                const auto v = eig.eigenvectors().col(k);
                x -= v * (v.dot(b) / eig.eigenvalues()[k]);
                first = k;
            }
        }
    }
    const Vec6d delta = scale.cwiseProduct(x);
    if (!delta.allFinite() || delta.head<3>().norm() >= .45 || delta.tail<3>().norm() >= .06) return false;
    auto score = [](double r) { return 1. / (1. + r * r / (.075 * .075)); };
    double gain = 0., power = 0., total = 0.;
    std::vector<double> distance;
    for (const auto& row : test) {
        const double after = row.residual + row.j.dot(delta);
        const double improvement = score(after) - score(row.residual);
        gain += improvement;
        power += improvement * improvement;
        total += score(after);
        distance.push_back(std::abs(after));
    }
    if (gain <= 2. * std::sqrt(power) || total <= .55 * test.size()) return false;
    std::sort(distance.begin(), distance.end());
    const size_t n = distance.size();
    if (.5 * (distance[(n - 1) / 2] + distance[n / 2]) >= .055) return false;

    const SO3 rotation = SO3::exp(delta.tail<3>());
    out.observed = out.observed * SE3(rotation, delta.head<3>());
    // RelativePoseEdge uses the frame of the measured transform. Express
    // the fitted information there and cap its trace in loop noise units.
    Mat6d root = Mat6d::Zero();
    for (int k = first; k < 6; ++k) {
        Vec6d v = eig.eigenvectors().col(k).cwiseQuotient(scale);
        Vec6d w;
        w.head<3>() = rotation.inverse() * Vec3d(v.head<3>());
        w.tail<3>() = rotation.inverse() * Vec3d(v.tail<3>());
        root.row(k) = std::sqrt(eig.eigenvalues()[k]) * w.transpose();
    }
    const double trace = (root * noise.asDiagonal()).squaredNorm();
    if (!(trace > 0.) || !std::isfinite(trace)) return false;
    out.information = (root.transpose() * root) / trace;
    return out.information.allFinite() && out.observed.matrix().allFinite();
}
}  // namespace

std::vector<Link> Measure(const std::vector<Keyframe::Ptr>& frames, const std::vector<SE3>& pose,
                          int a, int b, int c, int d, const Mat6d& loop_information) {
    const int lo = std::min(a, c), hi = std::max(a, c);
    if (lo < 0 || hi - lo < 8 || b >= d || hi >= b - 16 || d >= int(pose.size()) ||
        frames.size() != pose.size() || !loop_information.allFinite() ||
        (loop_information.diagonal().array() <= 0.).any()) return {};
    const Vec6d noise = loop_information.diagonal().cwiseSqrt().cwiseInverse();
    std::vector<Link> result;
    int last = -1, attempts = 0;
    const int step = std::max(4, (d - b + 15) / 16);
    for (int j = b + 3; j < d - 6 && attempts < 16; j += step) {
        int best = lo;
        double closest = std::numeric_limits<double>::infinity();
        for (int k = lo; k <= hi; ++k) {
            const double d2 = (pose[k].translation() - pose[j].translation()).squaredNorm();
            if (d2 < closest) { best = k; closest = d2; }
        }
        if (best < lo + 2 || best > hi - 2 || closest > 49. ||
            (last >= 0 && (best - last) * (c > a ? 1 : -1) < 2)) continue;
        ++attempts;
        last = best;
        Rows train, test;
        const auto target = describe(frames, pose, best, j);
        const auto source = describe(frames, pose, j, j);
        if (!collect(target, source, train, test)) continue;
        Link obs{best, j, pose[best].inverse() * pose[j], Mat6d::Zero()};
        if (fit(train, test, noise, obs)) result.push_back(obs);
    }
    LOG(INFO) << "SURFACE_REVIEW endpoints=" << b << "," << d << " tried=" << attempts
              << " supported=" << result.size();
    return result;
}
}  // namespace lightning::revisit
