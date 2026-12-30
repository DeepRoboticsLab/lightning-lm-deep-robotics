// Dori. Local motion from one timestamped bank of LiDAR returns.
// Coordinates are measured in metres, timestamps in seconds.
// The estimator receives only XYZ and acquisition time. It has no map, IMU or reference path.
#include "ray_window.h"
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace lightning::lio::ray_window {
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using Q = Eigen::Quaterniond;
using Vecs = std::vector<V>;
using Clock = std::chrono::steady_clock;
inline double ms(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
inline void require(bool test) {
    if (!test) throw std::runtime_error("No supported motion");
}
struct Pose {
    Q q = Q::Identity();
    V t = V::Zero();
    Pose then(const Pose &p) const { return {(q * p.q).normalized(), t + q * p.t}; }
    Pose relative(const Pose &p) const { return {(q.conjugate() * p.q).normalized(), q.conjugate() * (p.t - t)}; }
};
inline Q exp3(const V &v) {
    const double a2 = v.squaredNorm();
    if (a2 < 1e-14) return Q(1.0 - a2 / 8., v.x() * .5, v.y() * .5, v.z() * .5).normalized();
    const double a = std::sqrt(a2), k = std::sin(.5 * a) / a;
    return Q(std::cos(.5 * a), v.x() * k, v.y() * k, v.z() * k);
}
inline V log3(const Q &q) {
    double a = q.vec().norm();
    if (a < 1e-10) return (q.w() >= 0 ? 2. : -2.) * q.vec();
    return (std::copysign(2., q.w()) * std::atan2(a, std::abs(q.w())) / a) * q.vec();
}
struct Scan {
    Vecs p;
    std::vector<double> t;
    double end, query;
};
// Keep the earliest real observation in each occupied cell, breaking ties by input order.
Scan collect(const double *xyzt, int n, const double *at) {
    require(xyzt && n >= 100 && n <= 500000);
    double t0 = xyzt[3], t1 = t0;
    std::unordered_map<std::int64_t, int> table;
    table.reserve(std::min(n, 8192));
    for (int i = 0; i < n; i++) {
        const double *p = xyzt + 4 * i;
        require(std::isfinite(p[3]) && std::abs(p[0]) < 20000 && std::abs(p[1]) < 20000 && std::abs(p[2]) < 20000);
        t0 = std::min(t0, p[3]);
        t1 = std::max(t1, p[3]);
        const auto quant = [](double x) { return std::int64_t(std::floor(x / .22)); };
        const auto key = (quant(p[0]) * 262144 + quant(p[1])) * 262144 + quant(p[2]);
        auto z = table.emplace(key, i);
        if (!z.second && p[3] < xyzt[4 * z.first->second + 3]) z.first->second = i;
    }
    require(t1 - t0 >= .075 && t1 - t0 <= .125 && table.size() >= 100);
    std::vector<int> ids;
    ids.reserve(table.size());
    for (const auto &k : table) ids.push_back(k.second);
    std::sort(ids.begin(), ids.end(), [&](int i, int j) {
        double a = xyzt[4 * i + 3], b = xyzt[4 * j + 3];
        return a == b ? i < j : a < b;
    });
    // A split by channel can leave the terminal firing to the other head.
    // Keep all firing times and interpolation knots. Only the evaluation
    // instant comes from the full packet, bounded by its acquisition span.
    const double query = at ? *at : t1;
    require(std::isfinite(query) && query >= t1 && (query - t1) <= .001 * (t1 - t0));
    Scan s;
    s.end = t1;
    s.query = query;
    s.p.reserve(ids.size());
    s.t.reserve(ids.size());
    for (int i : ids) {
        s.p.emplace_back(xyzt[4 * i], xyzt[4 * i + 1], xyzt[4 * i + 2]);
        s.t.push_back(xyzt[4 * i + 3]);
    }
    return s;
}
// Balanced 3-D index with contiguous leaf storage. Original point numbers
// break exact ties, independently of the partition implementation.
class Index {
    struct Entry {
        double point[3];
        unsigned id;
        double distance(const double *key) const {
            double x = point[0] - key[0], y = point[1] - key[1], z = point[2] - key[2];
            return x * x + y * y + z * z;
        }
    };
    struct Node {
        unsigned begin = 0, end = 0;
        unsigned axis = 0, right = 0;
        double left_edge = 0., right_edge = 0.;
    };
    std::vector<Entry> points_;
    std::vector<Node> nodes_;
    unsigned build(unsigned lo, unsigned hi) {
        const auto next = static_cast<unsigned>(nodes_.size());
        nodes_.push_back({lo, hi});
        if (hi - lo <= 14) return next;
        double bottom[3], top[3];
        for (unsigned d = 0; d < 3; ++d) bottom[d] = top[d] = points_[lo].point[d];
        for (unsigned j = lo + 1; j < hi; ++j) {
            const auto &p = points_[j].point;
            for (unsigned d = 0; d < 3; ++d) {
                bottom[d] = std::min(bottom[d], p[d]);
                top[d] = std::max(top[d], p[d]);
            }
        }
        unsigned d = 0;
        for (unsigned i = 1; i < 3; ++i)
            if (top[i] - bottom[i] > top[d] - bottom[d]) d = i;
        unsigned mid = (lo + hi) / 2;
        auto start = points_.begin();
        std::nth_element(start + lo, start + mid, start + hi, [d](const Entry &a, const Entry &b) {
            return a.point[d] < b.point[d] || (a.point[d] == b.point[d] && a.id < b.id);
        });
        double last = points_[lo].point[d];
        for (unsigned j = lo + 1; j < mid; ++j) last = std::max(last, points_[j].point[d]);
        nodes_[next].axis = d;
        nodes_[next].left_edge = last;
        nodes_[next].right_edge = points_[mid].point[d];
        build(lo, mid);
        const unsigned r = build(mid, hi);
        nodes_[next].right = r;
        return next;
    }
    template <int K>
    struct Result {
        unsigned *id;
        double *d;
        double limit;
        int count = 0;
        inline void observe(double v, unsigned j) {
            if constexpr (K == 1) {
                if (v < limit || (v == limit && (count == 0 || j < id[0]))) {
                    d[0] = limit = v;
                    id[0] = j;
                    count = 1;
                }
            } else if (v <= limit) {
                int k = count;
                if (k == K) {
                    if (v == d[K - 1] && j >= id[K - 1]) return;
                    k = K - 1;
                } else
                    ++count;
                while (k && (v < d[k - 1] || (v == d[k - 1] && j < id[k - 1]))) {
                    id[k] = id[k - 1];
                    d[k] = d[k - 1];
                    --k;
                }
                id[k] = j;
                d[k] = v;
                if (count == K) limit = d[K - 1];
            }
        }
    };
    template <int K>
    void search(unsigned index, const double *q, Result<K> &best, double *side, double lower) const {
        const auto &u = nodes_[index];
        if (!u.right) {
            for (unsigned i = u.begin; i < u.end; ++i) best.observe(points_[i].distance(q), points_[i].id);
            return;
        }
        const auto d = u.axis;
        const double l = q[d] - u.left_edge, r = u.right_edge - q[d];
        const bool left = l <= r;
        const unsigned a = left ? index + 1 : u.right, b = left ? u.right : index + 1;
        search(a, q, best, side, lower);
        const double step = left ? r : l, old = side[d], cost = step * step;
        const double next = lower - old + cost;
        if (next <= best.limit + 1.e-13) {
            side[d] = cost;
            search(b, q, best, side, next);
            side[d] = old;
        }
    }

   public:
    explicit Index(const Vecs &p) {
        points_.reserve(p.size());
        nodes_.reserve(p.size() / 3 + 1);
        for (unsigned i = 0; i < p.size(); ++i) points_.push_back({{p[i][0], p[i][1], p[i][2]}, i});
        if (!p.empty()) build(0, unsigned(p.size()));
    }
    template <int K>
    int nearest(const double *q, unsigned *id, double *ds, double limit) const {
        if (nodes_.empty()) return 0;
        Result<K> best{id, ds, limit};
        double side[3] = {};
        search(0, q, best, side, 0.);
        return best.count;
    }
};
struct Plane {
    V center, normal;
    bool valid = false;
};
struct Model {
    Index tree;
    std::vector<Plane> planes;
    struct Cell {
        unsigned id[10];
        double d[10];
        int count = 0;
    };
    // Exact local search. If a known site is at distance s, an unseen
    // site farther than 2s from it cannot win. Fall back to the tree if
    // the measured neighbourhood does not supply a strict certificate.
    std::vector<Cell> cells;
    const Vecs &reference;
    bool closest(const V &q, unsigned &i, double &ds, double limit) const {
        if (i < reference.size()) {
            const auto &slot = cells[i];
            auto distance = [&](unsigned j) {
                const V d = q - reference[j];
                return d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
            };
            const double d = distance(i);
            if (slot.count > 1 && slot.d[slot.count - 1] > 4. * d + 1.e-12) {
                const double boundary = 4. * d + 1.e-12;
                ds = d;
                for (int k = 0; k < slot.count && slot.d[k] <= boundary; ++k) {
                    const unsigned j = slot.id[k];
                    if (j == i) continue;
                    const double y = distance(j);
                    if (y < ds || (y == ds && j < i)) {
                        i = j;
                        ds = y;
                    }
                }
                return ds <= limit;
            }
        }
        return tree.nearest<1>(q.data(), &i, &ds, limit) == 1;
    }
    Model(const Model &) = delete;
    Model &operator=(const Model &) = delete;
    explicit Model(const Vecs &p) : tree(p), planes(p.size()), cells(p.size()), reference(p) {
        for (size_t i = 0; i < p.size(); ++i) {
            auto &cache = cells[i];
            auto &ids = cache.id;
            auto &ds = cache.d;
            cache.count = tree.nearest<10>(p[i].data(), ids, ds, 1.96);
            if (cache.count != 10 || ds[9] >= 1.96) continue;
            Plane &plane = planes[i];
            V c = V::Zero();
            for (unsigned id : ids) c += p[id];
            c *= .1;
            M cov = M::Zero();
            for (unsigned id : ids) {
                V v = p[id] - c;
                cov.noalias() += v * v.transpose();
            }
            Eigen::SelfAdjointEigenSolver<M> eig;
            eig.computeDirect(cov);
            const V w = eig.eigenvalues();
            if (eig.info() != Eigen::Success || !(w[0] < .12 * w[1] && w[1] > .015 * w[2])) continue;
            plane.center = c;
            plane.normal = eig.eigenvectors().col(0);
            plane.valid = true;
        }
    }
    bool query(const V &p, double radius, double maxerr, unsigned &i, double &r) const {
        double ds;
        if (!closest(p, i, ds, radius * radius) || ds >= radius * radius || !planes[i].valid) return false;
        r = (p - planes[i].center).dot(planes[i].normal);
        return std::abs(r) < maxerr;
    }
};
struct Normal {
    // Only three or four successive 6-vectors contribute to one residual.
    static constexpr int Max = 36;
    double h[Max][Max]{}, b[Max]{};
    int dim;
    explicit Normal(int n) : dim(n) { require(n > 0 && n <= Max); }
    void add(int lo, int hi, const double *j, double r, double a) {
        using Block = Eigen::Array<double, 6, 1>;
        for (int base = lo; base < hi; base += 6) {
            for (int i = base; i < base + 6; ++i) {
                const double k = a * j[i];
                b[i] -= k * r;
                for (int l = lo; l <= base; l += 6) Eigen::Map<Block>(h[i] + l) += k * Eigen::Map<const Block>(j + l);
            }
        }
    }
    // Pivot checks reject rank loss. No artificial motion prior or damping.
    double solve() {
        double peak = 0., floor = std::numeric_limits<double>::max();
        for (int i = 0; i < dim; i++) peak = std::max(peak, h[i][i]);
        require(peak > 0. && std::isfinite(peak));
        for (int i = 0; i < dim; ++i) {
            for (int j = 0; j <= i; ++j) {
                double v = h[i][j];
                for (int k = 0; k < j; ++k) v -= h[i][k] * h[j][k];
                if (i == j) {
                    require(std::isfinite(v) && v > 1.e-11 * peak);
                    h[i][i] = std::sqrt(v);
                    floor = std::min(floor, v);
                } else
                    h[i][j] = v / h[j][j];
            }
            for (int j = 0; j < i; ++j) b[i] -= h[i][j] * b[j];
            b[i] /= h[i][i];
        }
        for (int i = dim - 1; i >= 0; --i) {
            for (int j = i + 1; j < dim; ++j) b[i] -= h[j][i] * b[j];
            b[i] /= h[i][i];
            require(std::isfinite(b[i]));
        }
        return floor / peak;
    }
};
inline void update(Pose &p, const double *d) {
    p.t += Eigen::Map<const V>(d);
    p.q = (exp3(Eigen::Map<const V>(d + 3)) * p.q).normalized();
}
Pose fit_pair(const Model &ref, const Scan &y, Pose state) {
    std::vector<unsigned> last(y.p.size(), ~0u);
    for (int step = 0; step < 18; ++step) {
        const double f = 1. - step / 17., radius = .5 + 1.5 * f, scale = .08 + .25 * f;
        Normal H(6);
        int n = 0;
        M rot = state.q.toRotationMatrix();
        size_t slot = 0;
        for (const V &p : y.p) {
            V v = rot * p;
            unsigned &ix = last[slot++];
            double r;
            if (!ref.query(v + state.t, radius, radius * .5, ix, r)) continue;
            const V &u = ref.planes[ix].normal;
            V w = v.cross(u);
            double j[] = {u[0], u[1], u[2], w[0], w[1], w[2]};
            H.add(0, 6, j, r, 1. / (1. + r * r / (scale * scale)));
            ++n;
        }
        require(n >= 50);
        H.solve();
        update(state, H.b);
    }
    return state;
}

inline double pairing_cost(const Model &model, const Vecs &points, const Pose &x) {
    // Compare on exactly the same points, with a finite penalty for every miss.
    double gain = 0.;
    const M rot = x.q.toRotationMatrix();
    for (const V &q : points) {
        const V y = rot * q + x.t;
        double distance;
        unsigned i;
        if (model.tree.nearest<1>(y.data(), &i, &distance, .25) != 1 || distance > .25) continue;
        const Plane &s = model.planes[i];
        if (!s.valid) continue;
        double e = s.normal.dot(y - s.center);
        gain += 1. / (1. + distance / .25 + e * e / (.08 * .08));
    }
    return gain / points.size();
}
Pose pair_start(const Scan &a, const Scan &b, const Pose *last, double prior_dt, double *metrics) {
    const Model fixed(a.p);
    const Pose origin = fit_pair(fixed, b, Pose{});
    if (!last || !(prior_dt > .075 && prior_dt < .125)) return origin;
    const double dt = b.end - a.end;
    const double ratio = dt / prior_dt;
    Pose trial{exp3(log3(last->q) * ratio), last->t * ratio};
    const Pose delta = origin.relative(trial);
    const double sx = .25 + .35 * dt, sr = .08 + .015 * dt;
    const double disagreement = delta.t.squaredNorm() / (sx * sx) + log3(delta.q).squaredNorm() / (sr * sr);
    metrics[0] = disagreement;
    if (!(disagreement > 1.)) return origin;
    metrics[1] = 1.;
    try {
        const Pose next = fit_pair(fixed, b, trial);
        if (next.t.norm() > 1.5 || log3(next.q).norm() > .55) return origin;
        const Model moving(b.p);
        const double prev1 = pairing_cost(fixed, b.p, origin), next1 = pairing_cost(fixed, b.p, next);
        const double prev2 = pairing_cost(moving, a.p, origin.relative(Pose{})),
                     next2 = pairing_cost(moving, a.p, next.relative(Pose{}));
        metrics[2] = prev1;
        metrics[3] = next1;
        metrics[4] = prev2;
        metrics[5] = next2;
        if (next1 > prev1 && next2 > prev2) {
            metrics[6] = 1.;
            return next;
        }
    } catch (const std::runtime_error &) {
        return origin;
    }
    return origin;
}

struct Weight {
    int i;
    double s;
};
struct Segment {
    Pose start;
    V turn, move;
    Pose at(double t) const { return {start.q * exp3(t * turn), start.t + t * move}; }
};
struct Frame {
    Vecs xyz, local, anchors;
    Pose seed;
    M transport;
    V shift;
    std::vector<Weight> factors;
    std::unique_ptr<Model> model;
    std::array<std::vector<unsigned>, 5> labels;
};
struct Report {
    Pose motion;
    int size = 0, samples = 0, support = 0;
    double collect_ms = 0., pair_ms = 0., interp_ms = 0., model_ms = 0., match_ms = 0., solve_ms = 0.;
    double first = 0., last = 0., pivot = 0., last_move = 0., last_turn = 0.;
};
inline void term(double *j, const Weight &w, const V &u, const V &v, double sign) {
    const V r = v.cross(u);
    for (int z = 0; z <= 1; z++) {
        const int k = 6 * (w.i + z - 1);
        if (k < 0) continue;
        const double a = sign * (z ? w.s : 1. - w.s);
        for (int i = 0; i < 3; i++) {
            j[k + i] += a * u[i];
            j[k + 3 + i] += a * r[i];
        }
    }
}
class Window {
    std::deque<Scan> scans;
    std::deque<Pose> pairs;

   public:
    void reset() {
        scans.clear();
        pairs.clear();
    }
    void push(const double *cloud, int n, const double *at, Report &rep) {
        auto start = Clock::now();
        auto f = collect(cloud, n, at);
        rep.collect_ms = ms(start);
        if (!scans.empty()) {
            double dt = f.end - scans.back().end;
            if (!(dt > .075 && dt < .125)) reset();
        }
        if (!scans.empty()) {
            start = Clock::now();
            std::array<double, 7> decision{};
            const Pose *prev = pairs.empty() ? nullptr : &pairs.back();
            const double dt = prev ? scans.back().end - scans[scans.size() - 2].end : 0.;
            const auto choice = pair_start(scans.back(), f, prev, dt, decision.data());
            pairs.push_back(choice);
            rep.pair_ms = ms(start);
        }
        scans.push_back(std::move(f));
        if (scans.size() > 7) {
            scans.pop_front();
            pairs.pop_front();
        }
        rep.size = int(scans.size());
        rep.samples = int(scans.back().p.size());
        rep.last = scans.back().query;
    }
    void estimate(Report &rep) const {
        int m = int(scans.size());
        require(m >= 3 && m <= 7);
        std::vector<double> mid(m), dt(m - 1);
        for (int i = 0; i < m; i++) {
            mid[i] = scans[i].end - scans.front().end;
            if (i) dt[i - 1] = mid[i] - mid[i - 1];
        }
        std::sort(dt.begin(), dt.end());
        double half = .25 * (dt[(m - 2) / 2] + dt[(m - 1) / 2]);
        for (double &t : mid) t -= half;
        auto bracket = [&](double stamp) -> Weight {
            const double t = stamp - scans.front().end;
            int i = std::clamp(int(std::upper_bound(mid.begin(), mid.end(), t) - mid.begin()) - 1, 0, m - 2);
            return {i, (t - mid[i]) / (mid[i + 1] - mid[i])};
        };
        std::vector<Frame> frames(m);
        std::vector<Pose> state(m);
        std::vector<Segment> path(m - 1);
        for (int i = 0; i < m; i++) {
            Frame &f = frames[i];
            auto n = scans[i].p.size();
            f.local.resize(n);
            f.xyz.resize(n);
            f.factors.reserve(n);
            for (double t : scans[i].t) f.factors.push_back(bracket(t));
            if (i) state[i] = state[i - 1].then(pairs[i - 1]);
        }
        auto refresh = [&]() {
            for (int i = 0; i < m - 1; i++)
                path[i] = {state[i], log3(state[i].q.conjugate() * state[i + 1].q), state[i + 1].t - state[i].t};
        };
        for (int iter = 0; iter < 7; ++iter) {
            auto timer = Clock::now();
            refresh();
            for (int i = 0; i < m; ++i) {
                Frame &f = frames[i];
                for (size_t k = 0; k < f.xyz.size(); k++) {
                    auto a = f.factors[k];
                    Pose p = path[a.i].at(a.s);
                    f.local[k] = p.q * scans[i].p[k];
                    f.xyz[k] = p.t + f.local[k];
                }
            }
            rep.interp_ms += ms(timer);
            timer = Clock::now();
            // At iterations 0 and 3, estimate actual deskewed neighbourhoods.
            // In between, transport their normals by the midpoint orientation.
            // Query the frozen tree in its own coordinates, then recompute each
            // point-to-plane residual using BOTH current point trajectories.
            for (int i = 0; i < m; ++i) {
                auto &f = frames[i];
                if (iter == 0 || iter == 3) {
                    f.model.reset();
                    f.anchors = f.xyz;
                    f.seed = state[i];
                    f.model = std::make_unique<Model>(f.anchors);
                    f.transport.setIdentity();
                    f.shift.setZero();
                } else {
                    f.transport = (state[i].q * f.seed.q.conjugate()).toRotationMatrix();
                    f.shift = f.seed.t - f.transport.transpose() * state[i].t;
                }
            }
            rep.model_ms += ms(timer);
            timer = Clock::now();
            Normal H((m - 1) * 6);
            int minimum = std::numeric_limits<int>::max();
            for (int i = 0; i < m; i++) {
                auto &f = frames[i];
                for (int t : {i - 1, i + 1, i - 2, i + 2}) {
                    if (iter < 3 && std::abs(t - i) > 1) continue;
                    if (t < 0 || t >= m) continue;
                    const Frame &g = frames[t];
                    int count = 0;
                    auto &previous = f.labels[t - i + 2];
                    if (previous.empty()) previous.resize(f.xyz.size(), ~0u);
                    for (size_t k = 0; k < f.xyz.size(); k++) {
                        unsigned &ix = previous[k];
                        double r;
                        const V query = g.transport.transpose() * f.xyz[k] + g.shift;
                        double ds = 0.;
                        if (!g.model->closest(query, ix, ds, std::numeric_limits<double>::max())) continue;
                        const auto &plane = g.model->planes[ix];
                        const V gap = f.xyz[k] - g.xyz[ix];
                        if (!plane.valid || gap.squaredNorm() >= .55 * .55) continue;
                        const V u = g.transport * plane.normal;
                        r = u.dot(gap) + plane.normal.dot(g.anchors[ix] - plane.center);
                        if (std::abs(r) >= .25) continue;
                        Weight a = f.factors[k], b = g.factors[ix];
                        int lo = 6 * std::max(0, std::min(a.i, b.i) - 1);
                        int hi = 6 * (std::max(a.i, b.i) + 1);
                        double j[Normal::Max];
                        std::fill(j + lo, j + hi, 0.);
                        term(j, a, u, f.local[k], 1.);
                        term(j, b, u, g.local[ix], -1.);
                        H.add(lo, hi, j, r, 1. / (1. + r * r / .0036));
                        ++count;
                    }
                    require(count >= 60);
                    minimum = std::min(count, minimum);
                }
            }
            rep.support = minimum;
            rep.match_ms += ms(timer);
            timer = Clock::now();
            rep.pivot = H.solve();
            rep.last_move = rep.last_turn = 0.;
            for (int i = 1; i < m; i++) {
                const auto *d = H.b + 6 * (i - 1);
                update(state[i], d);
                rep.last_move = std::max(rep.last_move, Eigen::Map<const V>(d).norm());
                rep.last_turn = std::max(rep.last_turn, Eigen::Map<const V>(d + 3).norm());
            }
            rep.solve_ms += ms(timer);
        }
        refresh();
        auto endpose = [&](int i) {
            Weight a = bracket(scans[i].query);
            return path[a.i].at(a.s);
        };
        rep.motion = endpose(m - 3).relative(endpose(m - 1));
        rep.first = scans[m - 3].query;
    }
};
Window *Create() noexcept {
    try {
        return new Window;
    } catch (const std::bad_alloc &) {
        return nullptr;
    }
}
void Destroy(Window *window) noexcept { delete window; }
void Clear(Window *window) noexcept {
    if (window) window->reset();
}
bool Push(Window *window, const double *xyzt, std::size_t count, double end, ScanMotion *result) noexcept {
    if (!window || !xyzt || !std::isfinite(end) || count > 500000) {
        Clear(window);
        return false;
    }
    try {
        Report report;
        window->push(xyzt, int(count), &end, report);
        if (!result) return true;
        require(report.size == 7);
        window->estimate(report);
        const auto w = log3(report.motion.q);
        const auto &p = report.motion.t;
        *result = {report.first, report.last, {w.x(), w.y(), w.z()}, {p.x(), p.y(), p.z()}, uint32_t(report.support),
                   report.pivot};
        require(result->Valid(end));
        return true;
    } catch (...) {
        window->reset();
        return false;
    }
}
}  // namespace lightning::lio::ray_window
