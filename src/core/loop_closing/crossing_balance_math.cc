// Dori. Sparse joint pose increments for two connected traversals.
#include <Eigen/SparseCholesky>
#include <map>
#include "crossing_balance.h"

namespace lightning::crossing::detail::balanced {
namespace {
using M3 = Eigen::Matrix3d;
M3 hat(const Vec& v) {
    M3 z;
    z << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.;
    return z;
}
M3 leftJac(const Vec& w) {
    const double t = w.norm(), t2 = t * t;
    const double a = t < 1.e-4 ? .5 - t2 / 24. : (1. - std::cos(t)) / t2;
    const double b = t < 1.e-4 ? 1. / 6. - t2 / 120. : (t - std::sin(t)) / (t2 * t);
    M3 h = hat(w);
    return M3::Identity() + a * h + b * h * h;
}
M3 inverseJac(const Vec& w) {
    const double t = w.norm();
    const double c = t > 1.e-4 ? (1. - .5 * t / std::tan(.5 * t)) / (t * t) : 1. / 12.;
    M3 h = hat(w);
    return M3::Identity() - .5 * h + c * h * h;
}
}  // namespace

double Point::residual(const Track& x, Six* a, Six* b) const {
    const Vec n = x[i].q * normal;
    const Vec arm = x[j].q * source, line = x[j].p - x[i].p + arm;
    if (a) {
        a->head<3>() = -n;
        a->tail<3>() = n.cross(line);
        *a *= weight;
    }
    if (b) {
        b->head<3>() = n;
        b->tail<3>() = arm.cross(n);
        *b *= weight;
    }
    return weight * (n.dot(line) - target);
}
Edge::Edge(const Track& base, int node) : i(node - 1), j(node) {
    delta = {base[i].inverse(base[j].p), (base[i].q.conjugate() * base[j].q).normalized()};
    scale = std::clamp(.5 * delta.p.norm() + logR(delta.q).norm(), .4, 6.);
}
Six Edge::residual(const Track& x, Mat* a, Mat* b) const {
    const Vec d = x[i].q * delta.p;
    const Vec turn = logR(x[j].q * (x[i].q * delta.q).conjugate());
    Six r;
    r.head<3>() = x[j].p - x[i].p - d;
    r.tail<3>() = turn;
    const double pos = 1. / (.052 * std::sqrt(scale)), rot = 1. / (.20 * rad * std::sqrt(scale));
    r.head<3>() *= pos;
    r.tail<3>() *= rot;
    if (a) {
        a->setZero();
        a->topLeftCorner<3, 3>() = -pos * M3::Identity();
        a->topRightCorner<3, 3>() = pos * hat(d);
        a->bottomRightCorner<3, 3>() = -rot * inverseJac(-turn);
    }
    if (b) {
        b->setZero();
        b->topLeftCorner<3, 3>() = pos * M3::Identity();
        b->bottomRightCorner<3, 3>() = rot * inverseJac(turn);
    }
    return r;
}
Variable::Variable(int id, const Vec& up, const Vec& target, double precision, const Vec& normal)
    : frame(id), vertical(up), goal(target), weight(precision), axis(normal) {
    tangent.setZero();
    if (!constrained()) return;
    if (std::abs(axis.norm() - 1.) > 1.e-8) throw std::invalid_argument("non-unit observed direction");
    Eigen::Index k = 0;
    axis.cwiseAbs().minCoeff(&k);
    tangent.col(0) = axis.cross(Vec::Unit(k)).normalized();
    tangent.col(1) = axis.cross(tangent.col(0));
}
Mat Variable::jacobian(const Pose& ref, const Pose& x) const {
    if (!constrained()) return Mat::Identity();
    const Vec w = logR(x.q * ref.q.conjugate());
    Mat p = Mat::Zero();
    p.block<3, 1>(0, 0) = axis;
    p.block<3, 2>(3, 1) = leftJac(w) * tangent;
    return p;
}
Pose Variable::update(const Pose& ref, const Pose& x, const Six& d) const {
    if (!constrained()) return {x.p + d.head<3>(), (expR(d.tail<3>()) * x.q).normalized()};
    const Vec w = logR(x.q * ref.q.conjugate()) + tangent * d.segment<2>(1);
    if (w.norm() >= 180. * rad) throw std::runtime_error("ambiguous correction");
    return {x.p + axis * d[0], (expR(w) * ref.q).normalized()};
}
double energy(const Points& v, const Track& x) {
    double cost = 0.;
    for (const auto& t : v) {
        const double r = t.residual(x);
        cost += r * r;
    }
    return cost;
}
namespace {
// Accumulate one triangle in pose blocks. Assemble a scalar sparse matrix
// once per iteration. Keep the constrained chart at its true dimension.
struct Equations {
    std::vector<int> offset, width, slot;
    std::vector<Mat> chart;
    std::map<Pair, Mat> blocks;
    Eigen::VectorXd rhs;
    Mat& block(int i, int j) { return blocks.try_emplace(Pair{i, j}, Mat::Zero()).first->second; }
    Equations(const std::vector<Variable>& v, const Track& control, const Track& state) : slot(state.size(), -1) {
        int n = 0;
        for (const auto& z : v) {
            if (slot.at(z.frame) >= 0) throw std::invalid_argument("duplicate increment");
            slot[z.frame] = static_cast<int>(offset.size());
            offset.push_back(n);
            width.push_back(z.constrained() ? 3 : 6);
            n += width.back();
            chart.push_back(z.jacobian(control[z.frame], state[z.frame]));
        }
        rhs = Eigen::VectorXd::Zero(n);
    }
    void add(int i, const Six& v, double r) {
        const int w = width[i];
        rhs.segment(offset[i], w) -= r * v.head(w);
        block(i, i).noalias() += v * v.transpose();
    }
    void row(int f, int g, const Six& a, const Six& b, double r) {
        const int i = slot[f], j = slot[g];
        Six s = Six::Zero(), t = Six::Zero();
        if (i >= 0) {
            s.noalias() = chart[i].transpose() * a;
            add(i, s, r);
        }
        if (j >= 0) {
            t.noalias() = chart[j].transpose() * b;
            add(j, t, r);
        }
        if (i >= 0 && j >= 0) {
            if (i > j) block(i, j).noalias() += s * t.transpose();
            else
                block(j, i).noalias() += t * s.transpose();
        }
        if (blocks.size() > 65536) throw std::range_error("sparse block limit");
    }
    std::vector<Six> increment(double& norm2) const {
        using Sparse = Eigen::SparseMatrix<double>;
        std::vector<Eigen::Triplet<double>> data;
        data.reserve(blocks.size() * 36);
        for (const auto& item : blocks) {
            const auto [i, j] = item.first;
            for (int r = 0; r < width[i]; ++r)
                for (int c = 0; c < width[j]; ++c) {
                    const int a = offset[i] + r, b = offset[j] + c;
                    if (a >= b) data.emplace_back(a, b, item.second(r, c));
                }
        }
        Sparse H(rhs.size(), rhs.size());
        H.setFromTriplets(data.begin(), data.end());
        Eigen::SimplicialLDLT<Sparse> factor;
        factor.compute(H);
        if (factor.info() != Eigen::Success || factor.vectorD().minCoeff() <= 1.e-12)
            throw std::runtime_error("rank deficient balance system");
        Eigen::VectorXd dx = factor.solve(rhs);
        if (factor.info() != Eigen::Success || !dx.allFinite())
            throw std::runtime_error("non-finite balance increment");
        norm2 = dx.squaredNorm();
        std::vector<Six> step(offset.size(), Six::Zero());
        for (size_t j = 0; j < offset.size(); ++j) step[j].head(width[j]) = dx.segment(offset[j], width[j]);
        return step;
    }
};

double objective(const Problem& m, const Track& state, const Points& cross, Equations* h) {
    double cost = 0.;
    for (const auto& e : m.motion) {
        Mat a, b;
        const Six r = e.residual(state, h ? &a : nullptr, h ? &b : nullptr);
        cost += r.squaredNorm();
        if (h)
            for (int k = 0; k < 6; ++k) h->row(e.i, e.j, a.row(k).transpose(), b.row(k).transpose(), r[k]);
    }
    for (const auto& z : m.vars) {
        const Vec up = state[z.frame].q * z.vertical;
        const Vec r = z.weight * (up - z.goal);
        cost += r.squaredNorm();
        if (h) {
            const int i = h->slot[z.frame];
            M3 rot = -z.weight * hat(up);
            for (int k = 0; k < 3; ++k) {
                Six a = Six::Zero();
                a.tail<3>() = rot.row(k).transpose();
                h->add(i, h->chart[i].transpose() * a, r[k]);
            }
        }
    }
    for (const auto* terms : {&m.adjacent, &cross}) {
        if (!h) {
            cost += energy(*terms, state);
            continue;
        }
        for (const auto& t : *terms) {
            Six a, b;
            const double r = t.residual(state, &a, &b);
            h->row(t.i, t.j, a, b, r);
            cost += r * r;
        }
    }
    if (!std::isfinite(cost)) throw std::runtime_error("invalid balance cost");
    return cost;
}
}  // namespace
void Problem::solve(const Track& control, const Points& cross, Track& x) const {
    if (control.size() != x.size() || vars.empty() || vars.size() > 512) throw std::invalid_argument("balance scope");
    Track trial = x;
    for (int it = 0; it < 22; ++it) {
        Equations matrix(vars, control, x);
        const double cost = objective(*this, x, cross, &matrix);
        double norm2;
        const auto step = matrix.increment(norm2);
        if (norm2 < 1.e-16) return;
        bool changed = false;
        for (int k = 0; k < 13; ++k) {
            const double fraction = std::ldexp(1., -k);
            for (size_t u = 0; u < vars.size(); ++u) {
                const auto& v = vars[u];
                const int i = v.frame;
                trial[i] = v.update(control[i], x[i], fraction * step[u]);
            }
            const double value = objective(*this, trial, cross, nullptr);
            if (value >= cost) continue;
            x.swap(trial);
            changed = true;
            if (cost - value < 1.e-10 * std::max(1., cost)) return;
            break;
        }
        if (!changed) return;
    }
}
}  // namespace lightning::crossing::detail::balanced
