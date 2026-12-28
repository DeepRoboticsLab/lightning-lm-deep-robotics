#include "core/loop_closing/surface_track.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

namespace lightning::structure {
namespace {
constexpr double kWidth = .5;
constexpr int kLookBack = 24;
constexpr int kExtension = 20;
constexpr int kSpan = 36;
constexpr int kHalo = 8;
constexpr double kNoise = .012;
constexpr size_t kMaxQueries = 256;
constexpr size_t kMaxSearches = 6;
constexpr size_t kMaxNodes = 1536;

struct Voxel {
    Vec3d sum = Vec3d::Zero();
    Mat3d square = Mat3d::Zero();
    int count = 0;
};
struct Patch {
    Vec3d p, n;
    double variance;
    bool odd;
};
struct Footprint {
    Vec3d center = Vec3d::Zero();
    std::vector<Patch> planes;
    bool valid = false;

    // A scan can face away from the nearest sensor origin. Compare the
    // centers of usable surfaces, without assuming a forward direction.
    explicit Footprint(const CloudPtr& scan) {
        if (!scan || scan->size() < 70) return;
        std::unordered_map<int, Voxel> bins;
        bins.reserve(512);
        const size_t used = std::min<size_t>(32768, scan->size());
        for (size_t k = 0; k < used; ++k) {
            const Vec3d p = scan->at(k * scan->size() / used).getVector3fMap().cast<double>();
            const double d = p.squaredNorm();
            if (!(d > .85 * .85 && d < 22. * 22.)) continue;
            const Eigen::Vector3i key = (p / kWidth).array().floor().cast<int>();
            // Each coordinate lies in [-44,43]. Odd multipliers preserve
            // checkerboard parity; the pitch is larger than the full range.
            auto& v = bins[(key.x() * 97 + key.y()) * 97 + key.z()];
            ++v.count;
            v.sum += p;
            v.square.noalias() += p * p.transpose();
        }
        std::vector<int> ids;
        for (const auto& kv : bins) if (kv.second.count >= 5) ids.push_back(kv.first);
        std::sort(ids.begin(), ids.end());
        int count = 0;
        for (int id : ids) {
            const Voxel& v = bins.at(id);
            const Vec3d p = v.sum / v.count;
            Eigen::SelfAdjointEigenSolver<Mat3d> eig;
            eig.computeDirect(v.square / v.count - p * p.transpose());
            const auto& x = eig.eigenvalues();
            if (eig.info() != Eigen::Success || !x.allFinite() || x[1] < .035 * .035 ||
                x[2] < .07 * .07 || x[0] >= std::min(.025 * .025, .115 * x[1])) continue;
            planes.push_back({p, eig.eigenvectors().col(0), std::max(0., x[0]), (id % 2) != 0});
            if (p.squaredNorm() < 64.) {
                center += p;
                ++count;
            }
        }
        if (count < 10) {
            std::vector<Patch>().swap(planes);
            return;
        }
        center /= count;
        valid = true;
        if (planes.size() > 192) {
            // Keep a spatially distributed subset, independent of hash order.
            for (size_t i = 0; i < 192; ++i) planes[i] = planes[i * planes.size() / 192];
            planes.resize(192);
            planes.shrink_to_fit();
        }
    }
};

struct Contact {
    Vec6d J;
    double error, weight;
    bool fold;
};

struct Equation {
    Mat6d H = Mat6d::Zero();
    Vec6d b = Vec6d::Zero();
    double cost = 0.;
    size_t n = 0;
};

// Reject planar impostors at depth discontinuities and at the edge of a
// footprint. Every point contributes to at most one fold and one match.
std::vector<Contact> Correspondences(const Footprint& a, const Footprint& b, const SE3& pose) {
    constexpr double radius = kWidth * .82;
    std::vector<Contact> rows;
    const Mat3d R = pose.so3().matrix();
    std::array<int, 192> right{}, left{};
    std::array<double, 192> best;
    right.fill(-1);
    best.fill(radius * radius);
    for (size_t j = 0; j < b.planes.size(); ++j) {
        const Vec3d x = R * b.planes[j].p + pose.translation();
        double dmin = radius * radius;
        left[j] = -1;
        for (size_t i = 0; i < a.planes.size(); ++i) {
            const double d = (a.planes[i].p - x).squaredNorm();
            if (d < best[i]) {
                best[i] = d;
                right[i] = static_cast<int>(j);
            }
            if (d < dmin) {
                dmin = d;
                left[j] = static_cast<int>(i);
            }
        }
    }
    for (size_t j = 0; j < b.planes.size(); ++j) {
        const int i = left[j];
        if (i < 0 || right[i] != static_cast<int>(j)) continue;
        const auto& p = a.planes[i];
        const auto& q = b.planes[j];
        Vec3d normal = R * q.n;
        const double dot = p.n.dot(normal);
        if (std::abs(dot) < .978) continue;
        if (dot < 0.) normal = -normal;
        const Vec3d delta = R * q.p + pose.translation() - p.p;
        if (std::abs((p.n - normal).dot(delta)) > .05) continue;
        const Vec3d axis = (p.n + normal).normalized();
        const double residual = axis.dot(delta);
        if (std::abs(residual) > .24) continue;
        const Vec3d n = R.transpose() * axis;
        Vec6d jac;
        jac << n, q.p.cross(n);
        rows.push_back({jac, residual, 1. / (.0006 + p.variance + q.variance), p.odd});
    }
    return rows;
}

// The ridge applies only to checking the proposal. Never add a constraint
// along a tangent or rotation the surface observations cannot determine.
bool Fit(const std::vector<Contact>& rows, int subset, Vec6d& step, Equation& out) {
    step.setZero();
    for (double scale : {.12, .06, .035, .035}) {
        out = {};
        double sum = 0.;
        for (const auto& e : rows) {
            if (subset >= 0 && e.fold != subset) continue;
            const double d = (e.error + e.J.dot(step)) / scale;
            const double w = e.weight / (1. + d * d);
            out.H.noalias() += w * e.J * e.J.transpose();
            out.b.noalias() -= (w * e.error) * e.J;
            out.cost += w * e.error * e.error;
            ++out.n;
            sum += w;
        }
        if (out.n < 4 || !(sum > 0.)) return false;
        out.H /= sum;
        out.b /= sum;
        out.cost /= sum;
        Mat6d regular = out.H;
        regular.diagonal().head<3>().array() += .016;
        regular.diagonal().tail<3>().array() += .4;
        step = regular.ldlt().solve(out.b);
        if (!step.allFinite()) return false;
    }
    return true;
}

bool Validate(const std::vector<Contact>& rows, Equation& result) {
    if (rows.size() < 9) return false;
    Vec6d step;
    for (int subset : {0, 1}) {
        if (!Fit(rows, subset, step, result)) return false;
        double before = 0., after = 0.;
        for (const auto& e : rows) {
            if (e.fold == subset) continue;
            const double x = e.error / .045;
            const double y = (e.error + e.J.dot(step)) / .045;
            before += e.weight * std::log1p(x * x);
            after += e.weight * std::log1p(y * y);
        }
        if (!(after < 1.04 * before)) return false;
    }
    if (!Fit(rows, -1, step, result)) return false;
    const double mse = result.cost + step.dot(result.H * step - 2. * result.b);
    return mse < .035 * .035 && step.head<3>().norm() < .25 && step.tail<3>().norm() < .04;
}

// One six-dimensional increment per pose, expressed in map axes about its
// own sensor center. Linearize T_i^-1*T_j in the second sensor frame.
void RelativeBasis(const SE3& a, const SE3& b, Mat6d& A, Mat6d& B) {
    const Mat3d rt = b.rotationMatrix().transpose();
    B.setZero();
    B.topLeftCorner<3, 3>() = rt;
    B.bottomRightCorner<3, 3>() = rt;
    A = -B;
    A.topRightCorner<3, 3>() = rt * SO3::hat(b.translation() - a.translation());
}

struct Link {
    size_t first, second;
    Equation eq;
    double scale = 1.;
};
using Sparse = Eigen::SparseMatrix<double>;
struct System {
    std::vector<int> index;
    std::vector<Mat6d> diagonals;
    std::vector<Eigen::Triplet<double>> entries;
    Eigen::VectorXd b;

    explicit System(size_t size, const std::vector<Link>& links) : index(size, -1) {
        // A finite halo lets the correction taper into untouched motion.
        // Fix the first graph pose, including when a scanner returns to it.
        for (const auto& e : links) {
            for (size_t k : {e.first, e.second}) {
                const size_t low = k > kHalo ? k - kHalo : 1;
                for (size_t h = low; h < std::min(size, k + kHalo + 1); ++h) index[h] = 0;
            }
        }
        Mat6d prior = Mat6d::Zero();
        prior.diagonal().head<3>().setConstant(1. / (.1 * .1));
        prior.diagonal().tail<3>().setConstant(1. / (.012 * .012));
        for (auto& k : index) {
            if (k < 0) continue;
            k = static_cast<int>(diagonals.size());
            diagonals.push_back(prior);
        }
        b = Eigen::VectorXd::Zero(6 * diagonals.size());
        entries.reserve(60 * diagonals.size() + 36 * links.size());
    }

    void Block(int row, int col, const Mat6d& value) {
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 6; ++c)
                if ((row != col || r >= c) && value(r, c) != 0.)
                    entries.emplace_back(6 * row + r, 6 * col + c, value(r, c));
    }
    void Add(size_t i, size_t j, const Mat6d& A, const Mat6d& B, const Mat6d& H, const Vec6d& z) {
        const int a = index[i], d = index[j];
        if (a >= 0) {
            diagonals[a].noalias() += A.transpose() * H * A;
            b.segment<6>(6 * a).noalias() += A.transpose() * z;
        }
        if (d >= 0) {
            diagonals[d].noalias() += B.transpose() * H * B;
            b.segment<6>(6 * d).noalias() += B.transpose() * z;
        }
        if (a >= 0 && d >= 0) Block(d, a, B.transpose() * H * A);
    }

    void Motion(const std::vector<SE3>& graph) {
        Mat6d weight = Mat6d::Zero();
        weight.diagonal().head<3>().setConstant(1. / (.03 * .03));
        weight.diagonal().tail<3>().setConstant(1. / (.005 * .005));
        for (size_t k = 1; k < graph.size(); ++k) {
            if (index[k] < 0 && index[k - 1] < 0) continue;
            // Preserve relative motion, not absolute velocity or slope.
            // An equal infinitesimal rigid motion at both poses has zero cost.
            const Vec3d arm = graph[k].translation() - graph[k - 1].translation();
            Mat6d A = -Mat6d::Identity(), B = Mat6d::Identity();
            A.topRightCorner<3, 3>() = B.topRightCorner<3, 3>() = .5 * SO3::hat(arm);
            Add(k - 1, k, A, B, weight, Vec6d::Zero());
        }
    }

    bool Solve(const std::vector<SE3>& graph, const std::vector<Link>& links, std::vector<SE3>& out,
               SurfaceTrack::Statistics& stats) {
        if (diagonals.empty() || diagonals.size() > kMaxNodes || links.size() < 3) return false;
        Motion(graph);
        double loss = 0.;
        for (const auto& e : links) {
            Mat6d A, B;
            RelativeBasis(graph[e.first], graph[e.second], A, B);
            const double w = e.scale * std::min(1., e.eq.n / 20.) / (kNoise * kNoise);
            Add(e.first, e.second, A, B, w * e.eq.H, w * e.eq.b);
            loss += w * e.eq.cost;
            stats.observations += e.eq.n;
        }
        for (int k = 0; k < static_cast<int>(diagonals.size()); ++k) Block(k, k, diagonals[k]);
        Sparse H(b.size(), b.size());
        H.setFromTriplets(entries.begin(), entries.end());
        Eigen::SimplicialLDLT<Sparse> solver;
        solver.compute(H);
        if (solver.info() != Eigen::Success) return false;
        const Eigen::VectorXd correction = solver.solve(b);
        if (solver.info() != Eigen::Success || !correction.allFinite()) return false;
        stats.pairs = links.size();
        stats.vertices = diagonals.size();
        stats.before = loss;
        stats.after = stats.before - correction.dot(b);
        if (!(stats.after < stats.before)) return false;
        for (size_t k = 0; k < index.size(); ++k) {
            if (index[k] < 0) continue;
            const Vec6d v = correction.segment<6>(6 * index[k]);
            stats.max_translation = std::max(stats.max_translation, v.head<3>().norm());
            stats.max_angle = std::max(stats.max_angle, v.tail<3>().norm());
        }
        if (stats.max_translation > .20 || stats.max_angle > .032) return false;
        out = graph;
        for (size_t k = 0; k < index.size(); ++k) {
            if (index[k] < 0) continue;
            const Vec6d v = correction.segment<6>(6 * index[k]);
            out[k] = SE3(SO3::exp(v.tail<3>()) * graph[k].so3(), graph[k].translation() + v.head<3>());
        }
        return true;
    }
};
}  // namespace

struct SurfaceTrack::Data {
    using IndexPair = std::pair<size_t, size_t>;
    std::vector<Footprint> scans;
    struct Revisit {
        size_t first, second;
        bool scan_previous = true;
    };
    std::vector<Revisit> recent;
    bool stale = false;
    using Bundle = std::vector<Link>;
    std::map<size_t, Bundle> links;
    std::map<IndexPair, Link> local;

    // Compare neighboring footprints within each visit as well. They
    // reveal changes in viewpoint that a single cross-visit pair cannot
    // distinguish from an error in the other traversal. Only activated by
    // independent support for a verified revisit.
    void LocalTerms(const std::vector<SE3>& graph, std::vector<Link>& terms, Statistics& stats) {
        const size_t count = terms.size();
        std::set<IndexPair> touched;
        for (size_t q = 0; q < count; ++q) {
            for (size_t k : {terms[q].first, terms[q].second}) {
                for (int step : {-2, -1, 1, 2}) {
                    if (step < 0 && k < static_cast<size_t>(-step)) continue;
                    const size_t v = k + step;
                    if (v >= graph.size() || !scans[v].valid) continue;
                    const IndexPair id(std::min(k, v), std::max(k, v));
                    if (!touched.emplace(id).second) continue;
                    auto [it, fresh] = local.try_emplace(id);
                    if (fresh) {
                        ++stats.attempted;
                        Equation eq;
                        if (Refreshed(graph, id.first, id.second, eq))
                            it->second = {id.first, id.second, eq, .42};
                    }
                    if (it->second.eq.n) terms.push_back(it->second);
                }
            }
        }
        // Do not rebuild every unchanged term when an old observation
        // leaves the fixed budget. Drop only abandoned pairs.
        if (local.size() > touched.size() + 64) {
            for (auto it = local.begin(); it != local.end();) {
                if (touched.count(it->first)) ++it;
                else it = local.erase(it);
            }
        }
    }

    bool Refreshed(const std::vector<SE3>& graph, size_t i, size_t j, Equation& eq) const {
        const SE3 estimate = graph[i].inverse() * graph[j];
        if (estimate.translation().squaredNorm() > 13. * 13.) return false;
        return Validate(Correspondences(scans[i], scans[j], estimate), eq);
    }

    bool Match(const std::vector<SE3>& graph, size_t anchor, size_t j, size_t separation, Statistics& stats) {
        if (j < separation || !scans[j].valid || links.count(j)) return false;
        const Vec3d center = graph[j] * scans[j].center;
        const size_t low = anchor > kSpan ? anchor - kSpan : 0;
        const size_t high = std::min(j - separation, anchor + kSpan);
        std::vector<std::pair<double, size_t>> choices;
        for (size_t i = low; i <= high; ++i) {
            if (!scans[i].valid || (graph[i].translation() - graph[j].translation()).squaredNorm() > 169.) continue;
            const double d = (graph[i] * scans[i].center - center).squaredNorm();
            if (d < 5.5 * 5.5) choices.emplace_back(d, i);
        }
        if (choices.empty()) return false;
        std::sort(choices.begin(), choices.end());
        Bundle hits;
        for (size_t k = 0; k < std::min<size_t>(6, choices.size()); ++k) {
            const size_t i = choices[k].second;
            Equation eq;
            ++stats.attempted;
            if (Refreshed(graph, i, j, eq)) hits.push_back({i, j, eq});
        }
        if (hits.empty()) return false;
        std::stable_sort(hits.begin(), hits.end(), [](const Link& x, const Link& y) {
            return x.eq.n > y.eq.n;
        });
        if (hits.size() > 3) hits.resize(3);
        links.emplace(j, std::move(hits));
        return true;
    }

    // Require several independently acquired query and target frames nearby.
    // This rule never turns an isolated flat patch into a loop.
    std::vector<Link> Supported() const {
        std::vector<Link> kept;
        for (const auto& item : links) {
            const size_t j = item.first, i = item.second.front().first;
            auto it = links.lower_bound(j > 8 ? j - 8 : 0);
            size_t agree = 0;
            bool diverse = false;
            for (; it != links.end() && it->first <= j + 8; ++it) {
                const size_t other = it->second.front().first;
                if (other > i + 12 || i > other + 12) continue;
                diverse |= other != i;
                ++agree;
            }
            if (agree < 3 || !diverse) continue;
            // Multiple views share a query. Bound their combined information,
            // counting each distinct query only once for temporal support.
            for (Link e : item.second) {
                e.scale = 1. / std::sqrt(static_cast<double>(item.second.size()));
                kept.push_back(e);
            }
        }
        return kept;
    }
};

SurfaceTrack::SurfaceTrack() : data_(std::make_unique<Data>()) {}
SurfaceTrack::~SurfaceTrack() = default;
void SurfaceTrack::Append(const CloudPtr& cloud) { data_->scans.emplace_back(cloud); }

bool SurfaceTrack::Update(const std::vector<SE3>& graph, const std::vector<LoopCandidate>& accepted,
                          size_t separation, bool moved, bool congested, std::vector<SE3>& poses, Statistics& stats) {
    auto& d = *data_;
    stats = {};
    if (graph.empty() || graph.size() != d.scans.size() || !separation) return false;
    const size_t now = graph.size() - 1;
    // No deferred registration queue. Remember only the origins of recent
    // verified visits, and expire them even if the sensor worker stays busy.
    d.stale |= moved;
    for (const auto& edge : accepted) {
        if (edge.idx2_ > now || edge.idx1_ >= edge.idx2_ || edge.idx2_ - edge.idx1_ < separation) continue;
        if (d.recent.size() >= kMaxSearches) d.recent.erase(d.recent.begin());
        d.recent.push_back({edge.idx1_, edge.idx2_});
    }
    d.recent.erase(std::remove_if(d.recent.begin(), d.recent.end(), [now](const auto& v) {
        return now - v.second > kExtension;
    }), d.recent.end());
    if (congested) return false;

    bool fresh = d.stale;
    if (d.stale) {
        d.stale = false;
        d.local.clear();
        for (auto it = d.links.begin(); it != d.links.end();) {
            auto& views = it->second;
            views.erase(std::remove_if(views.begin(), views.end(), [&](Link& e) {
                ++stats.attempted;
                return !d.Refreshed(graph, e.first, e.second, e.eq);
            }), views.end());
            if (views.empty()) it = d.links.erase(it);
            else ++it;
        }
    }
    for (auto& visit : d.recent) {
        if (!visit.scan_previous) continue;
        const size_t begin = visit.second > kLookBack ? visit.second - kLookBack : 0;
        for (size_t j = begin; j < now; ++j)
            fresh |= d.Match(graph, visit.first, j, separation, stats);
        visit.scan_previous = false;
    }
    for (const auto& visit : d.recent) fresh |= d.Match(graph, visit.first, now, separation, stats);
    // Older measurements still participate in the primary graph. Keep the
    // optional contact solve bounded even for a continually revisited area.
    while (d.links.size() > kMaxQueries) {
        d.links.erase(d.links.begin());
    }
    if (d.links.empty() || (!fresh && now > d.links.rbegin()->first + kHalo)) return false;
    auto links = d.Supported();
    if (links.size() < 3) return false;
    d.LocalTerms(graph, links, stats);
    System system(graph.size(), links);
    return system.Solve(graph, links, poses, stats);
}
}  // namespace lightning::structure
