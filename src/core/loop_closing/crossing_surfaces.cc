// Dori — fixed reciprocal witnesses and independently rematched local planes.
#include <Eigen/Eigenvalues>
#include <map>
#include <set>
#include "crossing_search.h"

namespace lightning::crossing::detail {
namespace {
struct Samples3 {
    Cloud xyz, local;
    std::vector<int> owner;
};
Samples3 features(const Track& poses, const Scans& scans, int center, int lower, int upper) {
    Cloud xyz, local;
    std::vector<int> owner;
    for (int i = std::max(center - 14, lower); i <= std::min(center + 14, upper); ++i) {
        for (size_t j = 0; j < scans[i].size(); j += 2) {
            const Vec point = scans[i][j].cast<double>();
            const Vec d = poses[i].q * point;
            if (!high(d)) continue;
            xyz.push_back(d + poses[i].p);
            local.push_back(point);
            owner.push_back(i);
        }
    }
    Samples3 out;
    for (int k : Samples(xyz, .2)) {
        out.xyz.emplace_back(xyz[k]);
        out.local.emplace_back(local[k]);
        out.owner.emplace_back(owner[k]);
    }
    return out;
}

bool witnesses(const Track& poses, const Scans& scans, const Attempt& edge, int cut, std::vector<Link>& links) {
    const auto [i, j] = edge.ids;
    const auto ref = features(poses, scans, i, 0, cut);
    auto query = features(poses, scans, j, cut + 1, static_cast<int>(scans.size()) - 1);
    if (std::min(ref.xyz.size(), query.xyz.size()) < 100) return false;
    for (auto& p : query.xyz) p = poses[j].p + edge.correction(p - poses[j].p);
    const Index a(ref.xyz), b(query.xyz);
    std::set<int> frames;
    const auto start = links.size();
    const double bound = std::nextafter(.4, 1.);
    for (size_t k = 0; k < query.xyz.size(); ++k) {
        const auto h = a.one(query.xyz[k], bound);
        if (h.second < 0 || h.first > .4 * .4 || b.one(ref.xyz[h.second], bound).second != static_cast<int>(k))
            continue;
        links.push_back({query.owner[k], query.local[k], ref.xyz[h.second], ref.owner[h.second]});
        frames.insert(query.owner[k]);
    }
    return links.size() - start >= 18 && frames.size() >= 3;
}

bool planes(const Scan& scan, Cloud& centers, Cloud& normals, int parity = 0) {
    Cloud xyz;
    for (size_t k = parity; k < scan.size(); k += 2) {
        const Vec p = scan[k].cast<double>();
        const double r = p.squaredNorm();
        if (r >= 1. && r < 24. * 24.) xyz.emplace_back(p);
    }
    if (xyz.size() < 18) return false;
    const Index tree(xyz);
    for (const int i : Samples(xyz, .18)) {
        const auto hits = tree.nearest<9>(xyz[i], .85);
        if (hits.back().second < 0) continue;
        Vec mean = Vec::Zero();
        for (const auto& h : hits) mean += xyz[h.second];
        mean /= hits.size();
        Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
        for (const auto& h : hits) {
            const Vec d = xyz[h.second] - mean;
            scatter.noalias() += d * d.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter / hits.size());
        if (eig.info() != Eigen::Success) continue;
        const Vec l = eig.eigenvalues();
        if (l[0] <= .045 * .045 && l[0] < .15 * l[1] && l[1] > .0025 && l[1] > .09 * l[2]) {
            centers.push_back(mean);
            normals.emplace_back(eig.eigenvectors().col(0));
        }
    }
    return centers.size() >= 12;
}
double median(std::vector<double>& x) {
    const auto middle = x.begin() + x.size() / 2;
    std::nth_element(x.begin(), middle, x.end());
    return x.size() % 2 ? *middle : .5 * (*middle + *std::max_element(x.begin(), middle));
}
}  // namespace

bool MakePlanes(const Scan& scan, Cloud& centers, Cloud& normals, int parity) {
    return planes(scan, centers, normals, parity);
}

Surfaces::Surfaces(const Track& poses, const Scans& scans, const Edges& selected, const Edges& anchors, int cut) {
    for (const auto& edge : selected) {
        if (!witnesses(poses, scans, edge, cut, links_)) {
            links_.clear();
            return;
        }
    }
    std::set<int> ids;
    for (const auto& edge : anchors) {
        const auto [i, j] = edge.ids;
        for (int a = std::max(0, i - 28); a <= std::min(cut, i + 28); ++a) ids.insert(a);
        for (int b = std::max(cut + 1, j - 28); b <= std::min(static_cast<int>(poses.size()) - 1, j + 28); ++b)
            ids.insert(b);
    }
    size_t total = 0;
    for (int id : ids) {
        Block block{id, {}, {}};
        if (!planes(scans[id], block.centers, block.normals)) continue;
        total += block.centers.size();
        if (total > 1500000) throw std::range_error("Plane storage bound");
        if (id > cut) {
            query_.push_back(std::move(block));
            continue;
        }
        for (size_t k = 0; k < block.centers.size(); ++k) {
            reference_.emplace_back(poses[id](block.centers[k]));
            normals_.emplace_back(poses[id].q * block.normals[k]);
            owners_.push_back(id);
        }
    }
}

bool Surfaces::update(const Track& poses, int iter, Terms& terms, Result& result) const {
    if (query_.empty() || reference_.empty()) return false;
    const double radius = std::max(1.05 * std::pow(.8, iter), .37);
    const double scale = std::max(.45 * std::pow(.58, iter), .035);
    const Index tree(reference_);
    std::vector<double> medians;
    terms.clear();
    for (const auto& frame : query_) {
        const auto& pose = poses[frame.id];
        std::map<int, Index::Hit> matches;
        int hits = 0;
        for (size_t j = 0; j < frame.centers.size(); ++j) {
            const auto [d2, i] = tree.one(pose(frame.centers[j]), radius);
            if (i < 0 || std::abs(normals_[i].dot(pose.q * frame.normals[j])) <= .955) continue;
            ++hits;
            auto entry = matches.try_emplace(i, d2, static_cast<int>(j));
            if (!entry.second && d2 < entry.first->second.first) entry.first->second = {d2, static_cast<int>(j)};
        }
        if (hits < 22 || matches.size() < 18) continue;
        std::set<int> seen;
        for (const auto& m : matches) seen.insert(owners_[m.first]);
        const double quality = std::min(1., matches.size() / 80.) * std::min(1., seen.size() / 3.);
        std::vector<double> residuals;
        for (const auto& m : matches) {
            const Vec& n = normals_[m.first];
            const Vec& p = frame.centers[m.second.second];
            const Vec& target = reference_[m.first];
            const double error = n.dot(pose(p) - target);
            const double w = std::sqrt(5. * quality / matches.size() / (1. + error * error / (scale * scale))) / .045;
            terms.push_back({frame.id, p, n, n.dot(target), w});
            residuals.push_back(std::abs(error));
        }
        medians.push_back(median(residuals));
    }
    if (medians.size() < 3) return false;
    result.plane_frames = static_cast<int>(medians.size());
    result.plane_points = static_cast<int>(terms.size());
    result.median_plane = median(medians);
    std::vector<int> counts(poses.size());
    for (const auto& u : links_) ++counts[u.frame];
    for (const auto& u : links_) {
        const double d2 = (poses[u.frame](u.source) - u.target).squaredNorm();
        const double w = std::sqrt(2. / std::max(12, counts[u.frame]) / (1. + d2 / .16)) / .2;
        for (int k = 0; k < 3; ++k) terms.push_back({u.frame, u.source, Vec::Unit(k), u.target[k], w});
    }
    return true;
}

namespace {
// This fit only classifies returns. It contributes neither a pose prior
// nor a floor-height constraint. A failed fit simply disables this cue.
bool nearbySurface(const Scan& scan, const Rot& q, Vec& beta) {
    Cloud pts;
    std::vector<double> level;
    for (size_t i = 0; i < scan.size(); i += 2) {
        if (scan[i].z() >= 0.f) continue;
        const Vec p = q * scan[i].cast<double>();
        const double r2 = p.head<2>().squaredNorm();
        if (r2 <= 1. || r2 >= 16.) continue;
        pts.push_back(p);
        level.push_back(p.z());
    }
    if (level.size() < 80) return false;
    beta = Vec(0., 0., median(level));
    for (double scale : {.20, .10, .06}) {
        Eigen::Matrix3d h = Eigen::Matrix3d::Zero();
        Vec rhs = Vec::Zero();
        size_t used = 0;
        for (auto p : pts) {
            const double z = p.z();
            p.z() = 1.;
            if (std::abs(p.dot(beta) - z) >= scale) continue;
            h.noalias() += p * p.transpose();
            rhs += z * p;
            ++used;
        }
        if (used < 48) return false;
        Eigen::LDLT<Eigen::Matrix3d> ldlt(h);
        if (ldlt.info() != Eigen::Success || !ldlt.isPositive() || ldlt.vectorD().minCoeff() < 1.e-6) return false;
        beta = ldlt.solve(rhs);
        if (!beta.allFinite()) return false;
    }
    return beta.head<2>().norm() <= .20;
}
bool relief(const Vec& v, const Vec& surface) {
    const double d = v.head<2>().squaredNorm();
    const double z = v.z() - Vec(v.x(), v.y(), 1.).dot(surface);
    return d > 4. && d < 14. * 14. && v.z() <= .08 && z > .09 && z < .7;
}
// Vote only for local point associations. No offset is inserted as a loop.
// The two independently accumulated score volumes have a 2-cell halo.
struct NearbyVotes {
    static constexpr int side = 27;
    static constexpr int size = side * side * side;
    std::vector<float> bins = std::vector<float>(size);
    static int index(const Vec& delta) {
        int i = 0;
        for (int k = 0; k < 3; ++k) {
            const int v = int(std::round(delta[k] / .2));
            if (std::abs(v) > 11) throw std::range_error("Local point radius");
            i = side * i + v + 13;
        }
        return i;
    }
    void add(const NearbyVotes& src) {
        for (int i = 0; i < size; ++i) bins[i] += src.bins[i];
    }
    void soften() {
        std::vector<float> temp(size);
        for (int step : {1, side, side * side}) {
            for (int x = 2; x < side - 2; ++x)
                for (int y = 2; y < side - 2; ++y) {
                    int j = (x * side + y) * side;
                    for (int z = 2; z < side - 2; ++z) {
                        const int i = j + z;
                        temp[i] = bins[i] + .60653066f * (bins[i - step] + bins[i + step]) +
                                  .13533528f * (bins[i - 2 * step] + bins[i + 2 * step]);
                    }
                }
            bins.swap(temp);
        }
    }
};
struct VoteHit {
    int dst, src, cell;
    double d2;
};
}  // namespace

void Surfaces::prepare(const Track& poses, const Scans& scans, const std::vector<Pair>& gaps, int cut) {
    std::set<int> frames;
    for (auto [a, b] : gaps) {
        for (int i = std::max(0, a - 14); i <= std::min(cut, a + 14); ++i) frames.insert(i);
        for (int i = std::max(cut + 1, b - 14); i <= std::min(int(scans.size()) - 1, b + 14); ++i) frames.insert(i);
    }
    Cloud reference;
    size_t total = 0;
    for (int i : frames) {
        Cloud local, world;
        Vec beta = Vec::Zero();
        const bool offset = nearbySurface(scans[i], poses[i].q, beta);
        for (size_t k = 0; k < scans[i].size(); k += 2) {
            Vec p = scans[i][k].cast<double>();
            const auto v = poses[i].q * p;
            if (!high(v) && !(offset && relief(v, beta))) continue;
            if (++total > 1500000) throw std::range_error("Structure storage bound");
            if (i <= cut) {
                reference.push_back(poses[i].p + v);
                continue;
            }
            world.push_back(poses[i].p + v);
            local.push_back(p);
        }
        if (world.empty()) continue;
        Block block{i, {}, {}};
        for (int k : Samples(world, .2)) block.centers.push_back(local[k]);
        elevated_.push_back(std::move(block));
    }
    for (int i : Samples(reference, .2)) targets_.push_back(reference[i]);
}

bool Surfaces::addStructure(const Track& poses, int iter, Terms& terms) const {
    if (targets_.empty() || elevated_.empty()) return false;
    const Index index(targets_);
    const double scale = .82 * std::pow(.89, iter) + .18;
    const double radius = 2.2 * scale;
    const int count = int(elevated_.size());
    std::vector<NearbyVotes> channels(count);
    std::vector<std::vector<VoteHit>> matches(count);
    int total = 0;
    for (int k = 0; k < count; ++k) {
        const auto& frame = elevated_[k];
        const auto& pose = poses[frame.id];
        for (int i = 0; i < int(frame.centers.size()); ++i) {
            const Vec query = pose(frame.centers[i]);
            const auto hits = index.nearest<96>(query, radius);
            int n = 0;
            for (auto h : hits)
                if (h.second >= 0) ++n;
            if (!n) continue;
            const float weight = 1.f / std::sqrt(float(n));
            total += n;
            if (total > 2000000) return false;
            for (const auto& h : hits) {
                if (h.second < 0) break;
                const int bin = NearbyVotes::index(targets_[h.second] - query);
                channels[k].bins[bin] += weight;
                matches[k].push_back({h.second, i, bin, h.first});
            }
        }
    }
    int active = 0;
    const auto start = terms.size();
    for (int k = 0; k < count; ++k) {
        const auto& frame = elevated_[k];
        if (matches[k].size() < 12) continue;
        NearbyVotes group[2];
        for (int a = std::max(k - 7, 0); a < std::min(count, k + 8); ++a) {
            const int id = elevated_[a].id;
            if (std::abs(id - frame.id) <= 7) group[id & 1].add(channels[a]);
        }
        for (auto& fold : group) fold.soften();
        auto value = [&](int cell) { return std::min(group[0].bins[cell], group[1].bins[cell]); };
        double peak = 0.;
        for (int i = 0; i < NearbyVotes::size; ++i) peak = std::max(peak, double(value(i)));
        if (peak < 3.) continue;
        // Select only mutually preferred pairs under the two-fold vote.
        std::map<int, Index::Hit> from, to, unique;
        for (const auto& hit : matches[k]) {
            double support = value(hit.cell);
            if (support < .5 * peak) continue;
            const double score = support / (1. + .05 * hit.d2 / (scale * scale));
            const Index::Hit v{-score, hit.dst}, u{-score, hit.src};
            auto [a, add] = from.try_emplace(hit.src, v);
            if (!add && v < a->second) a->second = v;
            auto [b, more] = to.try_emplace(hit.dst, u);
            if (!more && u < b->second) b->second = u;
        }
        for (const auto& [j, h] : from) {
            int i = h.second;
            if (to.at(i).second != j) continue;
            const double d = (targets_[i] - poses[frame.id](frame.centers[j])).squaredNorm();
            unique.emplace(i, Index::Hit{d, j});
        }
        if (unique.size() < 6) continue;
        ++active;
        const double strength = std::min(1., double(unique.size()) / 18.);
        for (const auto& [i, hit] : unique) {
            const double w = std::sqrt(2. * strength / (unique.size() * (1. + hit.first / (radius * radius)))) / .2;
            const Vec& p = frame.centers[hit.second];
            for (int axis = 0; axis < 3; ++axis) terms.push_back({frame.id, p, Vec::Unit(axis), targets_[i][axis], w});
        }
    }
    if (active < 3) {
        terms.resize(start);
        return false;
    }
    return true;
}

namespace {
struct Region {
    Cloud before, after;
    std::vector<int> frame;
    void append(const Vec& x, const Vec& y, int k) {
        before.emplace_back(x);
        after.emplace_back(y);
        frame.push_back(k);
    }
};
Region unseen(const Track& prior, const Track& trial, const Scans& scans, const std::set<int>& frames) {
    Region raw, result;
    for (int i : frames) {
        for (size_t j = 1; j < scans.at(i).size(); j += 2) {
            const Vec point = scans[i][j].cast<double>();
            if (!high(prior.at(i).q * point)) continue;
            if (raw.before.size() >= 1500000) throw std::range_error("Validation sample limit");
            raw.append(prior[i](point), trial.at(i)(point), i);
        }
    }
    for (int i : Samples(raw.before, .2)) result.append(raw.before[i], raw.after[i], raw.frame[i]);
    return result;
}
// Define eligibility in the unmodified solution. Points farther away than
// the initial search radius cannot support any local association.
Region eligible(const Region& src, const Region& other) {
    Region overlap;
    const Index ref(other.before);
    for (size_t k = 0; k < src.before.size(); ++k)
        if (ref.one(src.before[k], 2.2).second >= 0) overlap.append(src.before[k], src.after[k], src.frame[k]);
    return overlap;
}
struct Coverage {
    std::array<int, 2> count{}, hits{};
    double total() const { return double(hits[0] + hits[1]) / std::max(1, count[0] + count[1]); }
};
Coverage coverage(const Cloud& points, const std::vector<int>& frame, const Index& other, const Vec& step) {
    Coverage r;
    for (size_t k = 0; k < points.size(); ++k) {
        const int f = frame[k] & 1;
        ++r.count[f];
        if (other.one(points[k] + step, std::nextafter(.4, 1.)).second >= 0) ++r.hits[f];
    }
    return r;
}
bool supports(const Coverage& prev, const Coverage& cur) {
    for (int i = 0; i < 2; ++i) {
        const int n = cur.count[i];
        if (n <= 0 || prev.count[i] != n || cur.hits[i] < .15 * n || cur.hits[i] - prev.hits[i] < .10 * n) return false;
    }
    return true;
}
}  // namespace

bool Confirm(const Track& control, const Track& proposal, const Scans& scans, const std::vector<Pair>& gaps, int cut,
             GapEvidence& result) {
    const auto n = int(control.size());
    if (int(proposal.size()) != n || int(scans.size()) != n || cut < 0 || cut >= n || gaps.size() < 2) return false;
    std::set<int> early, late;
    for (auto [i, j] : gaps) {
        if (i < 0 || i >= cut || j <= cut || j >= n) return false;
        for (int k = std::max(i - 14, 0); k <= std::min(cut, i + 14); ++k) early.insert(k);
        for (int k = std::max(j - 14, cut + 1); k <= std::min(n - 1, j + 14); ++k) late.insert(k);
    }
    auto x = unseen(control, proposal, scans, early);
    auto y = unseen(control, proposal, scans, late);
    const auto ref = eligible(x, y);
    const auto test = eligible(y, x);
    result.step = "coverage";
    result.samples = {int(ref.frame.size()), int(test.frame.size())};
    for (const auto* side : {&ref, &test}) {
        const auto& f = side->frame;
        if (f.size() < 250 || std::set<int>(f.begin(), f.end()).size() < 4) return false;
    }
    if (ref.before.size() + test.before.size() > 200000) return false;
    const Index base(ref.before), query(test.before), updated(ref.after), observed(test.after);
    const auto a = coverage(ref.before, ref.frame, query, Vec::Zero());
    const auto b = coverage(test.before, test.frame, base, Vec::Zero());
    const auto c = coverage(ref.after, ref.frame, observed, Vec::Zero());
    const auto d = coverage(test.after, test.frame, updated, Vec::Zero());
    result.step = "parity-support";
    result.before = {a.total(), b.total()};
    result.after = {c.total(), d.total()};
    if (!supports(a, c) || !supports(b, d)) return false;

    // Treat horizontal aliases and another level as competing explanations.
    // Both searches use the same point identities and opposite offsets.
    double rival = 0.;
    for (int k = 0; k < 10; ++k) {
        const double angle = 45. * rad * k;
        const Vec step = .8 * (k < 8 ? Vec(std::cos(angle), std::sin(angle), 0.) : Vec(0., 0., k == 8 ? 1. : -1.));
        const auto v = coverage(test.after, test.frame, updated, step);
        const auto w = coverage(ref.after, ref.frame, observed, -step);
        rival = std::max(rival, std::min(v.total(), w.total()));
    }
    result.step = "alias";
    result.competitor = rival;
    return rival <= .8 * std::min(c.total(), d.total());
}
}  // namespace lightning::crossing::detail
