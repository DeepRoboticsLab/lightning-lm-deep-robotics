// Dori. Share strain between verified crossings only in the subspace
// measured by actual point-to-plane disagreement. No map coordinates enter.
#include "crossing_balance.h"
#include <Eigen/Eigenvalues>
#include <map>
#include <set>
#include "crossing_search.h"

namespace lightning::crossing::detail {
namespace balanced {
constexpr size_t limit = 500000;
namespace {
struct Patch {
    Cloud c, n;
};
bool appendPair(const Track& base, int j, const Patch& ref, const Patch& obs, Points& out) {
    if (ref.c.size() < 18 || obs.c.size() < 18) return false;
    const Rot r = (base[j - 1].q.conjugate() * base[j].q).normalized();
    const Vec t = base[j - 1].inverse(base[j].p);
    Cloud transformed;
    transformed.reserve(obs.c.size());
    for (const auto& x : obs.c) transformed.emplace_back(r * x + t);
    Index first(ref.c), second(transformed);
    const size_t start = out.size();
    for (int k = 0; k < static_cast<int>(obs.c.size()); ++k) {
        const auto [d2, l] = first.one(transformed[k], .37);
        if (l < 0 || d2 >= .37 * .37 || second.one(ref.c[l], .37).second != k) continue;
        const Vec& n = ref.n[l];
        if (std::abs(n.dot(r * obs.n[k])) <= .955) continue;
        const double e = n.dot(transformed[k] - ref.c[l]);
        const double w = std::sqrt(5. / (1. + e * e / (.035 * .035))) / .045;
        if (out.size() >= limit) throw std::range_error("local sample bound");
        out.push_back({j - 1, j, n, obs.c[k], n.dot(ref.c[l]), w});
    }
    const size_t count = out.size() - start;
    if (count < 18) {
        out.resize(start);
        return false;
    }
    const double denom = std::sqrt(std::max<size_t>(80, count));
    for (size_t i = start; i < out.size(); ++i) out[i].weight /= denom;
    return true;
}
int adjacent(const Track& base, const Scans& scans, int lower, int upper, int parity, Points& out) {
    Patch now;
    int valid = 0;
    for (int k = lower; k <= upper; ++k) {
        Patch next;
        if (!MakePlanes(scans[k], next.c, next.n, parity)) next = Patch{};
        if (k > lower && appendPair(base, k, now, next, out)) ++valid;
        now = std::move(next);
    }
    return valid;
}
void addSamples(Points& to, const Points& from) {
    if (from.size() + to.size() > limit) throw std::range_error("sample budget");
    to.insert(to.end(), from.begin(), from.end());
}
}  // namespace
bool dominant(const Points& terms, const Track& control, Vec& axis) {
    Eigen::Matrix3d S = Eigen::Matrix3d::Zero();
    struct Pull {
        Vec g = Vec::Zero();
        double trace = 0.;
    };
    std::map<int, Pull> pulls;
    for (const auto& d : terms) {
        auto& v = pulls[d.i];
        v.g += d.normal * (d.weight * d.residual(control));
        v.trace += d.weight * d.weight;
    }
    for (const auto& [i, v] : pulls) {
        const Vec f = control[i].q * v.g;
        if (v.trace > 0.) S.noalias() += f * f.transpose() / v.trace;
    }
    if (!S.allFinite() || S.trace() <= 1.e-12) return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(S);
    if (eig.info() != Eigen::Success || 2. * eig.eigenvalues()[2] <= S.trace()) return false;
    axis = eig.eigenvectors().col(2);
    return true;
}
struct Interval {
    int a, b, c, d;
    double first, last;
    Vec direction = Vec::Zero();
};
std::vector<Interval> candidates(const Edges& chosen, const std::vector<Pair>& retained) {
    std::vector<Interval> result;
    for (size_t k = 1; k < chosen.size(); ++k) {
        const auto& left = chosen[k - 1];
        const auto& right = chosen[k];
        const auto [a, b] = left.ids;
        const auto [c, d] = right.ids;
        if (std::abs(a - c) <= 28 || d - b <= 28 || std::max(std::abs(a - c), d - b) > 512) continue;
        const int lo = std::min(a, c), hi = std::max(a, c);
        auto intersects = [&](Pair p) { return (lo < p.first && p.first < hi) || (b < p.second && p.second < d); };
        if (std::any_of(retained.begin(), retained.end(), intersects)) continue;
        if (std::any_of(chosen.begin(), chosen.end(), [&](const auto& p) { return intersects(p.ids); })) continue;
        result.push_back(
            {a, b, c, d, std::hypot(.16 * rad, left.scatter.z()), std::hypot(.16 * rad, right.scatter.z())});
    }
    return result;
}
void addArc(Problem& eq, const Track& seed, const Track& control, int a, int b, double s, double t, const Vec& axis,
            std::vector<unsigned char>& free) {
    const int lo = std::min(a, b), hi = std::max(a, b);
    std::vector<double> length(hi - lo + 1, 0.);
    for (int k = lo + 1; k <= hi; ++k) {
        eq.motion.emplace_back(seed, k);
        length[k - lo] = length[k - lo - 1] + eq.motion.back().scale;
    }
    const Rot p = (control[a].q * seed[a].q.conjugate()).normalized();
    const Rot q = (control[b].q * seed[b].q.conjugate()).normalized();
    for (int k = lo + 1; k < hi; ++k) {
        if (free.at(k)) throw std::invalid_argument("interleaved balance arcs");
        free[k] = 1;
        const double f = (length[k - lo] - length[a - lo]) / (length[b - lo] - length[a - lo]);
        const double precision = 1. / std::sqrt((1. - f) * s * s + f * t * t);
        const Vec up = seed[k].q.conjugate() * Vec::UnitZ();
        eq.vars.emplace_back(k, up, p.slerp(f, q) * Vec::UnitZ(), precision, axis);
    }
}
}  // namespace balanced

struct BalancedReview {
    const Track& seed;
    const Surfaces& surfaces;
    const std::vector<unsigned char>& free;
    // Re-establish all plane observations after each outer solve, including
    // those owned by frames of the first traversal.
    bool observations(const Track& track, balanced::Points& out, Result& report) const {
        const auto& s = surfaces;
        Cloud xyz, normals;
        xyz.reserve(s.reference_.size());
        normals.reserve(s.normals_.size());
        for (size_t k = 0; k < s.reference_.size(); ++k) {
            int i = s.owners_[k];
            xyz.emplace_back(track[i](seed[i].inverse(s.reference_[k])));
            normals.emplace_back(track[i].q * (seed[i].q.conjugate() * s.normals_[k]));
        }
        if (xyz.empty()) return false;
        Index tree(xyz);
        int count = 0;
        std::vector<double> medians;
        for (const auto& b : s.query_) {
            const int j = b.id;
            const auto& p = track[j];
            std::map<int, Index::Hit> matches;
            int hits = 0;
            for (int k = 0; k < static_cast<int>(b.centers.size()); ++k) {
                const auto [d2, id] = tree.one(p(b.centers[k]), .37);
                if (id < 0 || d2 >= .37 * .37 || std::abs(normals[id].dot(p.q * b.normals[k])) <= .955) continue;
                ++hits;
                auto entry = matches.try_emplace(id, d2, k);
                if (!entry.second && d2 < entry.first->second.first) entry.first->second = {d2, k};
            }
            if (hits < 22 || matches.size() < 18) continue;
            std::set<int> owners;
            for (const auto& m : matches) owners.insert(s.owners_[m.first]);
            const double q = std::min(1., matches.size() / 80.) * std::min(1., owners.size() / 3.);
            std::vector<double> distances;
            for (const auto& m : matches) {
                const int h = m.first, i = s.owners_[h];
                const Vec& point = b.centers[m.second.second];
                const double e = normals[h].dot(p(point) - xyz[h]);
                distances.push_back(std::abs(e));
                ++count;
                if (!free[i] && !free[j]) continue;
                const double w = std::sqrt(5. * q / matches.size() / (1. + e * e / (.035 * .035))) / .045;
                const Vec n = seed[i].q.conjugate() * s.normals_[h];
                const double value = n.dot(seed[i].inverse(s.reference_[h]));
                if (out.size() >= balanced::limit) throw std::range_error("balance surface bound");
                out.push_back({i, j, n, point, value, w});
            }
            std::sort(distances.begin(), distances.end());
            const size_t n = distances.size();
            medians.push_back(.5 * (distances[(n - 1) / 2] + distances[n / 2]));
        }
        if (medians.size() < 3 || out.empty()) return false;
        std::sort(medians.begin(), medians.end());
        report.plane_frames = static_cast<int>(medians.size());
        report.plane_points = count;
        report.median_plane = .5 * (medians[(medians.size() - 1) / 2] + medians[medians.size() / 2]);
        std::vector<int> totals(track.size(), 0);
        for (const auto& m : s.links_) ++totals[m.frame];
        for (const auto& m : s.links_) {
            const int i = m.owner, j = m.frame;
            if (!free[i] && !free[j]) continue;
            const Vec origin = seed[i].inverse(m.target);
            const double d2 = (track[j](m.source) - track[i](origin)).squaredNorm();
            const double w = std::sqrt(2. / std::max(12, totals[j]) / (1. + d2 / .16)) / .2;
            if (out.size() + 3 > balanced::limit) throw std::range_error("balance witness bound");
            for (int k = 0; k < 3; ++k) out.push_back({i, j, Vec::Unit(k), m.source, origin[k], w});
        }
        return true;
    }
};
namespace {
bool preserved(const Track& track, const Track& prior, const Track& control, const Scans& scans,
               const std::vector<unsigned char>& free, Result& report) {
    report.max_translation = report.max_rotation = report.worst_odom = 0.;
    for (int i = 0; i < static_cast<int>(track.size()); ++i) {
        const auto& p = track[i];
        if (!p.p.allFinite() || !p.q.coeffs().allFinite() || std::abs(p.q.norm() - 1.) > 1.e-6) return false;
        if (!free[i] && (control[i].p != p.p || control[i].q.coeffs() != p.q.coeffs())) return false;
        report.max_translation = std::max(report.max_translation, (p.p - prior[i].p).norm());
        report.max_rotation = std::max(report.max_rotation, logR(p.q * prior[i].q.conjugate()).norm());
        if (i) report.worst_odom = std::max(report.worst_odom, balanced::Edge(prior, i).residual(track).norm());
    }
    if (report.max_translation > 20. || report.max_rotation > 14. * rad || report.worst_odom > 5.) return false;
    // Both ends of every fitted and retained edge are unchanged.
    for (const auto& links : {&report.chosen, &report.retained})
        for (auto [i, j] : *links)
            if (free[i] || free[j]) return false;
    for (double v : report.loop_sigma)
        if (!std::isfinite(v) || v > 5.) return false;
    for (auto& e : report.attempts) {
        const double before = minimum(e.before), previous = minimum(e.after);
        e.after = Measure(e.ids, track, scans);
        const double after = minimum(e.after);
        if (previous >= .15 && (after < .15 || after + .05 < previous)) return false;
        e.preserved = !e.protected_pair || (after >= std::min(.15, before) && after + .05 >= before);
        if (!e.preserved) return false;
        if (std::find(report.chosen.begin(), report.chosen.end(), e.ids) != report.chosen.end() &&
            (after < .15 || gain(e.after, e.before) < .10))
            return false;
    }
    return true;
}
}  // namespace
void Balance(Result& report, const Track& prior, const Scans& scans, const Edges& chosen, const Surfaces& geometry) {
    using namespace balanced;
    if (!report.applied() || report.gap.accepted || chosen.size() < 2) return;
    const auto intervals = candidates(chosen, report.retained);
    if (intervals.empty()) return;
    const Track& control = report.poses;
    auto& proof = report.balance;
    proof.considered = true;
    proof.step = "relative-support";
    std::vector<unsigned char> free(prior.size(), 0);
    Problem graph;
    std::vector<Interval> accepted;
    for (auto cell : intervals) {
        if (graph.vars.size() + std::abs(cell.c - cell.a) + cell.d - cell.b > 512) {
            proof.step = "bound";
            return;
        }
        Points back;
        if (adjacent(prior, scans, cell.b, cell.d, 0, back) < 3) continue;
        const double before = energy(back, prior), after = energy(back, control);
        if (!std::isfinite(before) || !std::isfinite(after) || !(after > before) ||
            !dominant(back, control, cell.direction))
            continue;
        Points first;
        if (adjacent(prior, scans, std::min(cell.a, cell.c), std::max(cell.a, cell.c), 0, first) < 3) continue;
        addSamples(graph.adjacent, first);
        addSamples(graph.adjacent, back);
        addArc(graph, prior, control, cell.a, cell.c, cell.first, cell.last, cell.direction, free);
        addArc(graph, prior, control, cell.b, cell.d, cell.first, cell.last, Vec::Zero(), free);
        accepted.push_back(cell);
    }
    if (accepted.empty()) return;
    proof.sections = static_cast<int>(accepted.size());
    proof.variables = static_cast<int>(graph.vars.size());
    proof.step = "solve";
    Result candidate = report;
    Track trial = control;
    BalancedReview system{prior, geometry, free};
    for (int pass = 0; pass < 4; ++pass) {
        Points residual;
        if (!system.observations(trial, residual, candidate)) return;
        graph.solve(control, residual, trial);
    }
    proof.step = "unchanged-frames";
    if (!preserved(trial, prior, control, scans, free, candidate)) return;
    proof.step = "independent-planes";
    // Odd rays do not enter the new patch factors. A query must improve
    // its local fit without increasing total strain across both visits.
    for (const auto& span : accepted) {
        Points left, right;
        if (adjacent(prior, scans, std::min(span.a, span.c), std::max(span.a, span.c), 1, left) < 3 ||
            adjacent(prior, scans, span.b, span.d, 1, right) < 3)
            return;
        const double x = energy(left, control), y = energy(right, control);
        const double u = energy(left, trial), v = energy(right, trial);
        proof.before += x + y;
        proof.after += u + v;
        proof.odd += left.size() + right.size();
        if (!(v < y && u + v < x + y)) return;
    }
    proof.step = "applied";
    proof.accepted = true;
    candidate.balance = proof;
    candidate.balance.movable = std::move(free);
    candidate.poses = std::move(trial);
    candidate.reason = "bidirectional crossing review with two-visit balance";
    report = std::move(candidate);
}
}  // namespace lightning::crossing::detail
