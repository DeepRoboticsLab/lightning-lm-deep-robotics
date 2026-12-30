#include "core/registration/surfel_alignment.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace lightning::registration {
namespace {

struct Patch {
    Vec3f center;
    Vec3f normal;
    float confidence;
};

struct Moment {
    int n = 0;
    Vec3d sx = Vec3d::Zero();
    Mat3d sxx = Mat3d::Zero();
    void Add(const Vec3f &p) {
        ++n;
        const Vec3d d = p.cast<double>();
        sx += d;
        sxx.noalias() += d * d.transpose();
    }
};

// Local, bounded grids. Accumulate centered second moments, so planes through
// the origin are as well-defined as those far from the origin.
class Grid {
   public:
    enum class Purpose { Matching, WideEvidence };

    Grid(const Points &target, float leaf, Purpose purpose = Purpose::Matching)
        : inv_(1.f / leaf), radius2_(2.25f * leaf * leaf) {
        Vec3f extent = Vec3f::Zero();
        for (const auto &p : target) extent = extent.cwiseMax(p.cwiseAbs());
        nx_ = int(extent.x() * inv_) + 3;
        ny_ = int(extent.y() * inv_) + 3;
        nz_ = int(extent.z() * inv_) + 3;
        stride_ = 2 * nx_;
        layer_ = stride_ * 2 * ny_;
        lookup_.assign(2 * nz_ * layer_, -1);
        std::vector<Moment> sums;
        sums.reserve(target.size() / 3);
        for (const auto &p : target) {
            int &idx = lookup_[Offset(p)];
            if (idx < 0) {
                idx = static_cast<int>(sums.size());
                sums.emplace_back();
            }
            sums[idx].Add(p);
        }
        patches_.reserve(sums.size());
        for (int &idx : lookup_) {
            if (idx < 0) continue;
            const Moment &m = sums[idx];
            idx = -1;
            if (m.n < 5) continue;
            const Vec3d c = m.sx / m.n;
            const Mat3d cov = m.sxx / m.n - c * c.transpose();
            Eigen::SelfAdjointEigenSolver<Mat3d> eig;
            eig.computeDirect(cov);
            const Vec3d s = eig.eigenvalues();
            if (!s.allFinite() || s[1] < .0003 || s[0] > .24 * s[1]) continue;
            // A cell spanning multiple beams must resolve both tangents.
            // Restrict absolute thickness too, to avoid fusing nearby levels.
            if (purpose == Purpose::WideEvidence && (m.n < 6 || s[1] < .10 * .10 || s[0] > .03 * .03)) continue;
            const float w = static_cast<float>(1. / (1. + 12. * std::max(0., s[0]) / s[1]));
            idx = static_cast<int>(patches_.size());
            patches_.push_back({c.cast<float>(), eig.eigenvectors().col(0).cast<float>(), w});
        }
    }

    size_t size() const { return patches_.size(); }

    // Several parallel platforms need not be coplanar. Verify that the
    // dominant direction has independent angular support in the scan itself.
    // Sparse clouds without enough local fits are left to the held-out test.
    bool ParallelPatches() const {
        if (patches_.size() < 8) return false;
        const Mat3d directions = NormalMatrix();
        Eigen::SelfAdjointEigenSolver<Mat3d> eig(directions);
        if (eig.info() != Eigen::Success) return true;
        const Vec3f dominant = eig.eigenvectors().col(2).cast<float>();
        double different = 0.;
        for (const auto &p : patches_) {
            if (std::abs(dominant.dot(p.normal)) < .96f) different += p.confidence;
        }
        return different < std::max(1.5, .04 * directions.trace());
    }

    // Dense ground can dominate the fine cells while adjacent beams on
    // a distant facade never meet in a single cell. Before vetoing a fit,
    // check for an independently supported second normal at twice the scale.
    // This never replaces the held-out pose and rank checks on the map.
    static bool OnlyParallel(const Points &fit) {
        if (!Grid(fit, .82f).ParallelPatches()) return false;
        const Mat3d directions = Grid(fit, 1.64f, Purpose::WideEvidence).NormalMatrix();
        Eigen::SelfAdjointEigenSolver<Mat3d> eig(directions, Eigen::EigenvaluesOnly);
        return eig.info() != Eigen::Success || eig.eigenvalues()[1] < std::max(6., .10 * directions.trace());
    }

    const Patch *Nearest(const Vec3f &point, float &residual) const {
        const int base = Offset(point);
        if (base < 0) return nullptr;
        const Patch *best = nullptr;
        float cost = radius2_;
        for (int h = -layer_; h <= layer_; h += layer_) {
            for (int j = -stride_; j <= stride_; j += stride_) {
                const auto *entry = lookup_.data() + base + h + j;
                for (int i = -1; i <= 1; ++i) {
                    if (entry[i] < 0) continue;
                    const auto &patch = patches_[entry[i]];
                    const Vec3f d = point - patch.center;
                    const float r2 = d.squaredNorm();
                    if (r2 > radius2_) continue;
                    const float e = patch.normal.dot(d);
                    const float c = .20f * r2 + e * e;
                    if (c < cost) {
                        best = &patch;
                        cost = c;
                        residual = e;
                    }
                }
            }
        }
        return best;
    }

   private:
    Mat3d NormalMatrix() const {
        Mat3d directions = Mat3d::Zero();
        for (const auto &p : patches_) {
            const Vec3d n = p.normal.cast<double>();
            directions.noalias() += p.confidence * n * n.transpose();
        }
        return directions;
    }

    int Offset(const Vec3f &p) const {
        const int x = int(std::floor(p.x() * inv_)) + nx_;
        const int y = int(std::floor(p.y() * inv_)) + ny_;
        const int z = int(std::floor(p.z() * inv_)) + nz_;
        if (x < 1 || x >= 2 * nx_ - 1 || y < 1 || y >= 2 * ny_ - 1 || z < 1 || z >= 2 * nz_ - 1) return -1;
        return x + y * stride_ + z * layer_;
    }

    float inv_, radius2_;
    int nx_, ny_, nz_, stride_, layer_;
    std::vector<int> lookup_;
    std::vector<Patch> patches_;
};

struct Column {
    uint64_t occupied = 0;
    int Layers() const { return __builtin_popcountll(occupied); }
    float low = std::numeric_limits<float>::infinity();
    float high = -std::numeric_limits<float>::infinity();
    void Add(float h) {
        occupied |= uint64_t(1) << std::clamp(int(std::floor(h / .65f)) + 32, 0, 63);
        low = std::min(low, h);
        high = std::max(high, h);
    }
};

struct Seed {
    SE3 pose;
    double score = 0;
};

bool Distinct(const SE3 &a, const SE3 &b, double shift, double radians) {
    return (a.translation() - b.translation()).norm() > shift || (a.so3().inverse() * b.so3()).log().norm() > radians;
}

// Correlate only columns with genuine vertical extent. This coarse stage is
// insensitive to temporary height drift. Full 3D surface evidence decides.
void Propose(const Points &target, const Points &fit, const Search &search, std::vector<Seed> &seeds) {
    if (search.radius <= 0) return;
    constexpr int half = 96, row = 2 * half;
    constexpr float step = .75f;
    const int radius = std::min(22, int(std::ceil(search.radius / step)));
    std::vector<Column> reference(row * row), moving(row * row);
    const auto bin = [](std::vector<Column> &cells, const Vec3f &p) {
        const int x = half + int(std::round(p.x() / step));
        const int y = half + int(std::round(p.y() / step));
        if (x > 0 && x + 1 < row && y > 0 && y + 1 < row) cells[x + y * row].Add(p.z());
    };
    for (const auto &p : target) bin(reference, p);
    const auto R = search.initial.so3().matrix().cast<float>().eval();
    for (const auto &p : fit) bin(moving, R * p);

    std::vector<uint8_t> raster(row * row);
    std::vector<Eigen::Vector2f> pattern;
    for (int y = 1; y < row - 1; ++y) {
        for (int x = 1; x < row - 1; ++x) {
            const int idx = x + y * row;
            const auto &a = reference[idx];
            if (a.Layers() >= 5 && a.high - a.low > .75f) {
                raster[idx] = 6;
                for (int u : {-1, 0, 1})
                    for (int v : {-1, 0, 1}) {
                        auto &c = raster[idx + u + row * v];
                        c = std::max<uint8_t>(c, u * v ? 1 : 3);
                    }
            }
            const auto &b = moving[idx];
            const Vec2f p(float(x - half), float(y - half));
            if (b.Layers() >= 3 && b.high - b.low > .6f && p.norm() < half - radius - 2) pattern.push_back(p);
        }
    }
    if (pattern.size() < 12) return;
    std::vector<Seed> proposals;
    std::vector<int> offsets;
    const int turns = std::clamp(int(std::ceil(search.yaw / .10)), 0, 32);
    for (int k = -turns; k <= turns; ++k) {
        const double angle = turns ? k * search.yaw / turns : 0.;
        const float c = std::cos(angle), s = std::sin(angle);
        offsets.clear();
        const size_t stride = (pattern.size() + 255) / 256;
        for (size_t i = 0; i < pattern.size(); i += stride) {
            const auto &p = pattern[i];
            offsets.push_back(int(std::round(c * p.x() - s * p.y())) + row * int(std::round(s * p.x() + c * p.y())));
        }
        const SO3 orientation = SO3::exp(Vec3d(0, 0, angle)) * search.initial.so3();
        struct Peak {
            int score;
            int x, y;
        };
        std::vector<Peak> peaks;
        for (int y = -radius; y <= radius; ++y) {
            for (int x = -radius; x <= radius; ++x) {
                if (x * x + y * y > radius * radius) continue;
                const auto *origin = raster.data() + half + x + row * (half + y);
                int score = 0;
                for (int offset : offsets) score += origin[offset];
                if (score) peaks.push_back({score, x, y});
            }
        }
        std::array<Peak, 4> kept{};
        int n = 0;
        while (n < int(kept.size()) && !peaks.empty()) {
            auto best = std::max_element(peaks.begin(), peaks.end(),
                                         [](const auto &a, const auto &b) { return a.score < b.score; });
            const Peak p = *best;
            kept[n++] = p;
            const Vec3d t(p.x * step, p.y * step, search.initial.translation().z());
            proposals.push_back({SE3(orientation, t), p.score / (6. * offsets.size())});
            peaks.erase(std::remove_if(
                            peaks.begin(), peaks.end(),
                            [&](const auto &q) { return (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y) <= 9; }),
                        peaks.end());
        }
    }
    std::sort(proposals.begin(), proposals.end(), [](const Seed &a, const Seed &b) { return a.score > b.score; });
    for (const auto &candidate : proposals) {
        if (int(seeds.size()) >= search.hypotheses) break;
        if (std::all_of(seeds.begin(), seeds.end(),
                        [&](const auto &s) { return Distinct(s.pose, candidate.pose, 1.3, .23); }))
            seeds.push_back(candidate);
    }
}

// A shallow field of view can contain enough walls to recover a turn
// without a single tall column. Keep a bounded set of heading proposals
// at the motion prior alongside the non-local column votes. Each still
// needs independent 6D refinement, validation and mode separation.
void AddHeadings(const Search &search, std::vector<Seed> &seeds) {
    if (search.yaw < .5) {
        if (search.radius > 0 && search.initial.translation().norm() > .5)
            seeds.push_back({SE3(search.initial.so3(), Vec3d::Zero()), 0.});
        return;
    }
    const double span = std::min(search.yaw, M_PI);
    const int half = int(std::ceil(span / .55));
    for (int k = -half; k <= half; ++k) {
        if (k == 0) continue;
        const SO3 turn = SO3::exp(Vec3d(0., 0., k * span / half));
        SE3 pose(turn * search.initial.so3(), search.initial.translation());
        if (std::all_of(seeds.begin(), seeds.end(),
                        [&](const auto &s) { return Distinct(s.pose, pose, .45, .15); }))
            seeds.push_back({pose, 0.});
    }
}

// A height-only vote cannot tell two similar floors apart. Return distinct
// peaks for independent 6D refinement; do not commit to the densest deck.
std::vector<double> HeightOffsets(const Grid &map, const Points &fit, double limit, const SE3 &pose) {
    if (limit <= 0) return {0.};
    const Mat3f R = pose.so3().matrix().cast<float>();
    const Vec3f t = pose.translation().cast<float>();
    std::vector<double> votes;
    const int count = std::min(36, int(std::ceil(limit / .4)));
    const auto stride = (fit.size() + 159) / 160;
    for (int k = -count; k <= count; ++k) {
        const float dz = k * .4f;
        double score = 0;
        for (size_t i = 0; i < fit.size(); i += stride) {
            Vec3f p = R * fit[i] + t;
            p.z() += dz;
            float e;
            const auto *patch = map.Nearest(p, e);
            if (patch) score += std::abs(patch->normal.z()) / (1 + 8 * e * e);
        }
        votes.push_back(score);
    }
    const double best = *std::max_element(votes.begin(), votes.end());
    if (best <= 0) return {0.};
    std::vector<int> peaks;
    for (int i = 0; i <= 2 * count; ++i) {
        if (votes[i] < .5 * best || (i && votes[i] < votes[i - 1]) || (i < 2 * count && votes[i] < votes[i + 1]))
            continue;
        peaks.push_back(i);
    }
    std::stable_sort(peaks.begin(), peaks.end(), [&](int a, int b) { return votes[a] > votes[b]; });
    std::vector<double> offsets;
    for (const int i : peaks) {
        const double dz = (i - count) * .4;
        if (std::none_of(offsets.begin(), offsets.end(), [&](double z) { return std::abs(z - dz) < 1.4; }))
            offsets.push_back(dz);
        if (offsets.size() == 3) break;
    }
    return offsets;
}

bool Refine(const Grid &map, const Points &fit, SE3 &pose, bool fine) {
    const float scale = fine ? .10f : .37f;
    const int budget = fine ? 1800 : 740;
    const size_t stride = (fit.size() + budget - 1) / budget;
    for (int iteration = 0; iteration < (fine ? 10 : 14); ++iteration) {
        const Mat3f R = pose.so3().matrix().cast<float>();
        const Vec3f t = pose.translation().cast<float>();
        Mat6d M = Mat6d::Zero();
        Vec6d g = Vec6d::Zero();
        int n = 0;
        for (size_t i = 0; i < fit.size(); i += stride) {
            const Vec3f &p = fit[i];
            const Vec3f b = R * p;
            float e;
            const auto *patch = map.Nearest(b + t, e);
            if (!patch || std::abs(e) > 4 * scale) continue;
            const double w = patch->confidence / (1. + e * e / (scale * scale));
            Vec6d J;
            J.head<3>() = patch->normal.cast<double>();
            J.tail<3>() = b.cross(patch->normal).cast<double>();
            M.selfadjointView<Eigen::Lower>().rankUpdate(J, w);
            g.noalias() += (w * e) * J;
            ++n;
        }
        if (n < 25) return false;
        M.diagonal().array() += .0005 * n;
        const Vec6d dx = M.ldlt().solve(-g);
        if (!dx.allFinite()) return false;
        const double step = 1. / std::max({1., dx.head<3>().norm() / .8, dx.tail<3>().norm() / .12});
        pose.translation() += step * dx.head<3>();
        pose.so3() = SO3::exp(step * dx.tail<3>()) * pose.so3();
        if (dx.head<3>().norm() < (fine ? .001 : .01) && dx.tail<3>().norm() < (fine ? .0002 : .001)) break;
    }
    return true;
}

Alignment Check(const Grid &map, const Points &check, const SE3 &pose) {
    Alignment out;
    out.pose = pose;
    Mat6d info = Mat6d::Zero();
    double sum_range2 = 0.;
    Mat3d directions = Mat3d::Zero();
    std::vector<float> errors;
    const Mat3f R = pose.so3().matrix().cast<float>();
    const Vec3f t = pose.translation().cast<float>();
    for (const auto &p : check) {
        const Vec3f b = R * p;
        float e;
        const auto *patch = map.Nearest(b + t, e);
        ++out.tested;
        if (!patch || std::abs(e) > .25f) continue;
        errors.emplace_back(std::abs(e));
        if (std::abs(e) > .12f) continue;
        ++out.used;
        const double weight = 1. / (1. + e * e / (.08 * .08));
        const Vec3d n = patch->normal.cast<double>();
        directions.noalias() += weight * n * n.transpose();
        Vec6d J;
        J.head<3>() = patch->normal.cast<double>();
        J.tail<3>() = b.cross(patch->normal).cast<double>();
        sum_range2 += b.squaredNorm();
        info.selfadjointView<Eigen::Lower>().rankUpdate(J);
    }
    if (out.tested == 0) return out;
    // Compare independent positional evidence. A road surface seen hundreds
    // of times constrains height, but cannot determine position along the road.
    // Three times the geometric mean is bounded by the total inlier weight.
    out.support = 3. * std::cbrt(std::max(0., directions.determinant())) / out.tested;
    out.coverage = double(out.used) / out.tested;
    if (out.used < 16) return out;
    const auto mid = errors.begin() + errors.size() / 2;
    std::nth_element(errors.begin(), mid, errors.end());
    out.median = *mid;
    // All residuals describe the same rigid displacement. Rescaling only
    // the angular part of each row by its own range can change the rank:
    // a translation that cancels a rotation then depends on the point.
    // Use one change of angular units for the entire information matrix.
    const double lever = std::max(3., std::sqrt(sum_range2 / out.used));
    info.bottomRows<3>() /= lever;
    info.rightCols<3>() /= lever;
    Eigen::SelfAdjointEigenSolver<Mat6d> solver(info, Eigen::EigenvaluesOnly);
    if (solver.info() != Eigen::Success) return out;
    out.information = solver.eigenvalues()[0] / out.used;
    out.valid = out.coverage >= .18 && out.support >= .14 && out.median <= .085 && out.information > .0004;
    return out;
}

}  // namespace

Verification Compare(const Points &target, const Points &source, const SE3 &prior, const SE3 &proposal) {
    Verification evidence;
    if (target.size() < 80 || source.size() < 40 || !prior.matrix().allFinite() ||
        !proposal.matrix().allFinite()) return evidence;
    Points local;
    local.reserve(target.size());
    for (const auto &p : target) {
        if (p.squaredNorm() < 55 * 55 && std::abs(p.z()) < 35) local.push_back(p);
    }
    const Grid map(local, .82f);
    if (map.size() < 16) return evidence;

    const Mat3f R0 = prior.so3().matrix().cast<float>();
    const Mat3f R1 = proposal.so3().matrix().cast<float>();
    const Vec3f t0 = prior.translation().cast<float>(), t1 = proposal.translation().cast<float>();
    for (const auto &p : source) {
        if (!(p.squaredNorm() < 55 * 55)) continue;
        const Vec3f before = R0 * p + t0, after = R1 * p + t1;
        const Vec3f delta = after - before;
        // Identical weight on the two sides. In particular, sliding along
        // an infinite floor cannot earn a vote from that floor.
        double w = 0.;
        const auto vote = [&](const Vec3f &point) -> double {
            float e;
            const auto *patch = map.Nearest(point, e);
            if (!patch) return 0.;
            const double v = patch->normal.dot(delta);
            constexpr double scale2 = .08 * .08;
            w = std::max(w, v * v / (v * v + scale2));
            return patch->confidence * scale2 / (scale2 + e * e);
        };
        const double prior_score = vote(before);
        const double proposed_score = vote(after);
        if (proposed_score > .5) ++evidence.matched;
        evidence.sensitivity += w;
        evidence.previous += w * prior_score;
        evidence.proposed += w * proposed_score;
    }
    return evidence;
}

Alignment Align(const Points &target, const Points &source, const Search &request, const Points &reserve) {
    return AlignMoving(target, source, request, reserve, request.initial, 0., 0.);
}

Alignment AlignMoving(const Points &target, const Points &source, const Search &request, const Points &reserve,
                      const SE3 &expected, double missing, double elapsed) {
    Alignment result;
    if (target.size() < 80 || source.size() < 100 || !request.origin.allFinite() || !request.up.allFinite() ||
        request.up.norm() < 1e-5 || !request.initial.matrix().allFinite())
        return result;
    const SE3 base(SO3(Eigen::Quaterniond::FromTwoVectors(Vec3d::UnitZ(), request.up.normalized())), request.origin);
    Search search = request;
    search.initial = base.inverse() * request.initial;
    if (search.initial.translation().norm() > 100.) return result;
    const Mat3f inv = base.so3().inverse().matrix().cast<float>();
    const Vec3f origin = base.translation().cast<float>();
    Points fixed, fit, check;
    fixed.reserve(target.size());
    for (const auto &p : target) {
        const Vec3f local = inv * (p - origin);
        if (local.squaredNorm() < 55 * 55 && std::abs(local.z()) < 30) fixed.push_back(local);
    }
    const size_t stride = (source.size() + 5999) / 6000;
    for (size_t i = 0, j = 0; i < source.size(); i += stride, ++j) {
        const Vec3f &p = source[i];
        if (p.squaredNorm() > .25f && p.squaredNorm() < 48 * 48) {
            // Deterministic partition before all proposal generation.
            if (uint32_t((j + 1) * 2654435761u) < 858993459u) check.push_back(p);
            else
                fit.push_back(p);
        }
    }
    if (fit.size() < 80 || check.size() < 20 || fixed.size() < 80) return result;
    // Surface normals are taken from the map. Near clutter they can appear
    // diverse even for a source containing only a single planar patch. Such
    // a sweep cannot independently resolve rotation about its normal.
    Moment shape;
    for (const auto &p : fit) shape.Add(p);
    const Vec3d center = shape.sx / shape.n;
    const Mat3d cov = shape.sxx / shape.n - center * center.transpose();
    Eigen::SelfAdjointEigenSolver<Mat3d> spread(cov, Eigen::EigenvaluesOnly);
    if (spread.info() != Eigen::Success || spread.eigenvalues()[0] < .04 * .04) return result;

    if (Grid::OnlyParallel(fit)) return result;
    const Grid coarse(fixed, 1.8f);
    const Grid fine(fixed, .82f);
    if (coarse.size() < 12 || fine.size() < 16) return result;
    std::vector<Seed> seeds{{search.initial, 1.}};
    const SE3 prior = base.inverse() * expected;
    const bool motion = missing >= 0. && elapsed > 0. && prior.matrix().allFinite();
    // A missing angular rate and an unknown acceleration contribute to
    // uncertainty independently. Allow increasing drift with elapsed time.
    // Limit this preference to a factor of two so a geometrically strong
    // mode can override extrapolation after an actual manoeuvre.
    const double sigma_x = .25 + .35 * elapsed + .5 * missing;
    const double sigma_r = .08 + .32 * missing + .015 * elapsed;
    auto innovation = [&](const Alignment &c) {
        if (!motion) return 0.;
        const SE3 delta = prior.inverse() * c.pose;
        return delta.translation().squaredNorm() / (sigma_x*sigma_x) +
               delta.so3().log().squaredNorm() / (sigma_r*sigma_r);
    };
    auto quality = [&](const Alignment& c) {
        if (!motion) return c.support;
        const double d2 = innovation(c);
        // Keep a broad gate in the full six-dimensional tangent space.
        // These are scale estimates rather than a calibrated covariance.
        if (!(d2 < 25.)) return 0.;
        return c.support * (.5 + .5 / (1. + d2));
    };
    if (motion) {
        seeds.push_back({prior, 1.});
        const auto v = prior.translation();
        if (v.norm() > .8) {
            Vec3d offset = v.normalized() * std::min(.5 * v.norm(), sigma_x);
            for (int sign : {-1, 1}) seeds.push_back({SE3(prior.so3(), v + sign * offset), 1.});
        }
    }
    Propose(fixed, fit, search, seeds);
    AddHeadings(search, seeds);
    std::vector<Alignment> candidates;
    for (const auto &seed : seeds) {
        for (double dz : HeightOffsets(coarse, fit, search.altitude, seed.pose)) {
            SE3 pose = seed.pose;
            pose.translation().z() += dz;
            if (!Refine(coarse, fit, pose, false) || !Refine(fine, fit, pose, true)) continue;
            auto c = Check(fine, check, pose);
            if (c.used < 16) continue;
            if (quality(c) > quality(result)) result = c;
            candidates.push_back(c);
        }
    }
    // A poor original attitude can conceal a repeated structure. Search again
    // at the fitted orientation and check non-local translation modes.
    if (result.valid && search.inspect_ambiguity && search.radius >= 3.) {
        Search verify = search;
        verify.initial = result.pose;
        verify.yaw = 0.;
        verify.hypotheses = 3;
        std::vector<Seed> repeats{{result.pose, 1.}};
        Propose(fixed, fit, verify, repeats);
        for (size_t i = 1; i < repeats.size(); ++i) {
            auto pose = repeats[i].pose;
            if (!Refine(coarse, fit, pose, false) || !Refine(fine, fit, pose, true)) continue;
            const auto c = Check(fine, check, pose);
            if (quality(c) > quality(result)) result = c;
            candidates.push_back(c);
        }
    }
    if (motion && quality(result) == 0.) return {};
    for (const auto &other : candidates) {
        if (Distinct(result.pose, other.pose, .65, .10))
            result.alternative = std::max(result.alternative, motion && quality(result) > 0.
                                                                  ? quality(other)*result.support/quality(result)
                                                                  : other.support);
    }
    if (search.inspect_ambiguity && result.alternative > .87 * result.support) result.valid = false;
    if (result.valid && !reserve.empty()) {
        // A compact, far-away sector may select a convincing match to one
        // repeated structure. Test the winning pose in the wider original
        // view, using no fitting rays. Never promote the runner-up here.
        const size_t step = (reserve.size() + 5999) / 6000;
        for (size_t i = 0; i < reserve.size(); i += step) {
            const float range2 = reserve[i].squaredNorm();
            if (range2 > .25f && range2 < 48 * 48) check.push_back(reserve[i]);
        }
        const auto broad = Check(fine, check, result.pose);
        result.broad_tested = broad.tested;
        result.broad_used = broad.used;
        result.broad_support = broad.support;
        // Near-field occlusion is expected outside the estimated overlap.
        // Still require half of the sector's minimum directional support.
        if (broad.support < .07 || broad.information <= .0004) result.valid = false;
    }
    result.pose = base * result.pose;
    return result;
}

}  // namespace lightning::registration
