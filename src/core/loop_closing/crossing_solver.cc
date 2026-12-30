// Dori — full SE(3) least squares. All submap observations have a fixed
// reference. The only off-diagonal blocks therefore join consecutive poses.
#include <Eigen/Cholesky>
#include "crossing_internal.h"

namespace lightning::crossing::detail {
namespace {
using V6 = Eigen::Matrix<double, 6, 1>;
using M6 = Eigen::Matrix<double, 6, 6>;
using M3 = Eigen::Matrix3d;
struct Edge {
    int frame;
    Pose target;
    V6 weight;
    bool odometry;
};

M3 hat(const Vec& v) {
    M3 m;
    m << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.;
    return m;
}
M3 inverseJac(const Vec& v) {
    const double t = v.norm();
    const double c = t > 1.e-4 ? (1. - .5 * t / std::tan(.5 * t)) / (t * t) : 1. / 12.;
    const M3 cross = hat(v);
    return M3::Identity() - .5 * cross + c * cross * cross;
}

struct Block {
    M6 h = M6::Zero(), upper = M6::Zero();
    V6 rhs = V6::Zero();
    void add(const M6& a, const V6& r) {
        h.noalias() += a.transpose() * a;
        rhs.noalias() -= a.transpose() * r;
    }
};
using System = std::vector<Block>;
// Forward elimination stores D_i^-1 U_i and D_i^-1 b_i for back substitution.
double eliminate(System& system) {
    for (size_t i = 0; i < system.size(); ++i) {
        auto& d = system[i];
        const Eigen::LDLT<M6> solver(d.h);
        if (solver.info() != Eigen::Success || !solver.isPositive() || solver.vectorD().minCoeff() <= 0.)
            throw std::runtime_error("Unobservable graph");
        d.rhs = solver.solve(d.rhs).eval();
        if (i + 1 < system.size()) {
            auto& next = system[i + 1];
            const M6 scaled = solver.solve(d.upper);
            next.h.noalias() -= d.upper.transpose() * scaled;
            next.rhs.noalias() -= d.upper.transpose() * d.rhs;
            d.upper = scaled;
        }
    }
    double norm2 = 0.;
    for (int k = static_cast<int>(system.size()) - 1; k >= 0; --k) {
        auto& d = system[k];
        if (static_cast<size_t>(k + 1) < system.size()) d.rhs.noalias() -= d.upper * system[k + 1].rhs;
        norm2 += d.rhs.squaredNorm();
    }
    if (!std::isfinite(norm2)) throw std::runtime_error("Invalid graph increment");
    return norm2;
}
std::vector<Edge> constraints(const Track& poses, const Edges& anchors, int cut) {
    std::vector<Edge> edges;
    for (int j = cut + 1; j < static_cast<int>(poses.size()); ++j) {
        const auto& a = poses[j - 1];
        const auto& b = poses[j];
        const Pose relative{a.inverse(b.p), (a.q.conjugate() * b.q).normalized()};
        const double length = .5 * relative.p.norm() + logR(relative.q).norm();
        V6 sigma;
        sigma.head<3>().setConstant(.052);
        sigma.tail<3>().setConstant(.20 * rad);
        edges.push_back({j, relative, sigma.cwiseInverse() / std::sqrt(std::clamp(length, .4, 6.)), true});
    }
    for (const auto& anchor : anchors) {
        const auto [i, j] = anchor.ids;
        if (i >= cut || j <= cut || j >= static_cast<int>(poses.size()))
            throw std::invalid_argument("Bad graph boundary");
        const Pose target{poses[j].p + anchor.correction.p, (anchor.correction.q * poses[j].q).normalized()};
        const Vec& spread = anchor.scatter;
        V6 sigma;
        sigma.head<2>().setConstant(std::hypot(.04, spread.x()));
        sigma[2] = std::hypot(.04, spread.y());
        sigma.tail<3>().setConstant(std::hypot(.16 * rad, spread.z()));
        edges.push_back({j, target, sigma.cwiseInverse(), false});
    }
    return edges;
}

double linearize(const Track& track, const std::vector<Edge>& edges, const Terms& terms, int cut, System* sys,
                 Result* metrics) {
    double cost = 0.;
    for (const auto& e : edges) {
        const int id = e.frame;
        const auto& cur = track[id];
        const auto& prev = track[id - 1];
        const auto& t = e.target;
        const Vec step = e.odometry ? prev.q * t.p : t.p;
        const Vec target = e.odometry ? Vec(prev.p + step) : t.p;
        const Rot expected = e.odometry ? prev.q * t.q : t.q;
        const Vec turn = logR(cur.q * expected.conjugate());
        V6 r;
        r.head<3>() = cur.p - target;
        r.tail<3>() = turn;
        r.array() *= e.weight.array();
        cost += r.squaredNorm();
        if (metrics) {
            if (e.odometry) metrics->worst_odom = std::max(metrics->worst_odom, r.norm());
            else
                metrics->loop_sigma.push_back(r.norm());
        }
        if (!sys) continue;
        M6 b = M6::Identity();
        b.bottomRightCorner<3, 3>() = inverseJac(turn);
        b = (e.weight.asDiagonal() * b).eval();
        const int k = id - cut - 1;
        (*sys)[k].add(b, r);
        if (e.odometry && k > 0) {
            M6 a = -M6::Identity();
            a.topRightCorner<3, 3>() = hat(step);
            a.bottomRightCorner<3, 3>() = -inverseJac(-turn);
            a = (e.weight.asDiagonal() * a).eval();
            auto& previous = (*sys)[k - 1];
            previous.add(a, r);
            previous.upper.noalias() += a.transpose() * b;
        }
    }
    for (const auto& t : terms) {
        const Pose& pose = track[t.frame];
        const Vec arm = pose.q * t.source;
        const double r = (t.normal.dot(pose.p + arm) - t.target) * t.weight;
        cost += r * r;
        if (sys) {
            auto& d = (*sys)[t.frame - cut - 1];
            V6 a;
            a.head<3>() = t.weight * t.normal;
            a.tail<3>() = t.weight * arm.cross(t.normal);
            d.h.noalias() += a * a.transpose();
            d.rhs.noalias() -= a * r;
        }
    }
    if (!std::isfinite(cost)) throw std::runtime_error("Invalid graph objective");
    return cost;
}
}  // namespace

Track Solve(const Track& original, const Track& seed, const Edges& edges, int cut, const Terms& terms, Result& report,
            const std::vector<unsigned char>& movable) {
    if (!movable.empty() && movable.size() != seed.size()) throw std::invalid_argument("Graph boundary size");
    if (cut < 0 || cut + 1 >= static_cast<int>(original.size()) || original.size() != seed.size())
        throw std::invalid_argument("Invalid graph");
    for (const auto& term : terms)
        if (term.frame <= cut || term.frame >= static_cast<int>(seed.size()))
            throw std::invalid_argument("Fixed pose term");
    const auto factors = constraints(original, edges, cut);
    Track state = seed, trial = seed;
    for (int iter = 0; iter < 22; ++iter) {
        System blocks(state.size() - cut - 1);
        const double cost = linearize(state, factors, terms, cut, &blocks, nullptr);
        // Dirichlet boundary in the increment system. Keep residuals and
        // both neighboring factors in the objective even on a fixed block.
        if (!movable.empty()) {
            for (size_t k = 0; k < blocks.size(); ++k) {
                if (movable[k + cut + 1]) continue;
                auto& d = blocks[k];
                d.h.setIdentity();
                d.rhs.setZero();
                d.upper.setZero();
                if (k > 0) blocks[k - 1].upper.setZero();
            }
        }
        if (eliminate(blocks) < 1.e-16) break;
        bool stop = true;
        double scale = 1.;
        for (int backtrack = 0; backtrack < 13; ++backtrack, scale *= .5) {
            for (size_t k = 0; k < blocks.size(); ++k) {
                const auto j = cut + 1 + k;
                if (!movable.empty() && !movable[j]) continue;
                const auto& dx = blocks[k].rhs;
                trial[j].p = state[j].p + scale * dx.head<3>();
                trial[j].q = (expR(scale * dx.tail<3>()) * state[j].q).normalized();
            }
            const double value = linearize(trial, factors, terms, cut, nullptr, nullptr);
            if (value >= cost) continue;
            state.swap(trial);
            stop = cost - value < 1.e-10 * std::max(1., value);
            break;
        }
        if (stop) break;
    }
    report.worst_odom = 0.;
    report.loop_sigma.clear();
    linearize(state, factors, {}, cut, nullptr, &report);
    return state;
}
}  // namespace lightning::crossing::detail
