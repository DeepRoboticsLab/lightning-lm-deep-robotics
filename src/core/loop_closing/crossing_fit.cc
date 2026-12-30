// Dori — fit on alternating scans, verify on the complementary scans.
#include <Eigen/SVD>
#include <numeric>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include "crossing_search.h"

namespace lightning::crossing::detail {
std::vector<int> Samples(const Cloud& input, double cell) {
    using Key = std::array<int, 4>;
    std::vector<Key> keys;
    if (input.size() > 6000000 || !std::isfinite(cell) || cell <= 0.) throw std::range_error("Sample range");
    keys.reserve(input.size());
    for (size_t i = 0; i < input.size(); ++i) {
        const Vec g = (input[i] / cell).array().floor().matrix();
        if (!g.allFinite() || g.cwiseAbs().maxCoeff() > 1.e8) throw std::range_error("Coordinate range");
        keys.push_back({static_cast<int>(g[0]), static_cast<int>(g[1]), static_cast<int>(g[2]), static_cast<int>(i)});
    }
    std::sort(keys.begin(), keys.end());
    std::vector<int> ids;
    for (size_t i = 0; i < keys.size(); ++i)
        if (!i || !std::equal(keys[i].begin(), keys[i].begin() + 3, keys[i - 1].begin())) ids.push_back(keys[i][3]);
    return ids;
}
namespace {

Cloud pick(const Cloud& source, double cell) {
    const auto ids = Samples(source, cell);
    Cloud out;
    out.reserve(ids.size());
    for (int i : ids) out.emplace_back(source[i]);
    return out;
}

Cloud block(const Track& pose, const Scans& scans, int id, int parity) {
    const int last = std::min(id + 14, static_cast<int>(scans.size()) - 1);
    Cloud points;
    for (int i = std::max(0, id - 14); i <= last; ++i) {
        if (parity >= 0 && (i & 1) != parity) continue;
        for (const auto& v : scans[i]) {
            const Vec d = pose[i].q * v.cast<double>();
            if (high(d)) points.push_back(pose[i].p + d);
        }
    }
    auto x = pick(points, .16);
    for (auto& v : x) v -= pose[id].p;
    return x;
}

// Circular correlation is sampled only inside the bounded search region.
// A yaw-only raster initializes registration; no axis is fixed afterwards.
constexpr int width = 480;
constexpr double resolution = .32;
cv::Mat spectrum(const Cloud& points, const Rot& q) {
    cv::Mat image = cv::Mat::zeros(width, width, CV_32F);
    for (const auto& v : points) {
        const Vec a = q * v;
        const int u = static_cast<int>(std::nearbyint(a.x() / resolution)) + width / 2;
        const int t = static_cast<int>(std::nearbyint(a.y() / resolution)) + width / 2;
        if (u < 0 || t < 0 || u >= width || t >= width) continue;
        float& value = image.at<float>(u, t);
        value = std::min(1.f, value + .6f);
    }
    cv::GaussianBlur(image, image, {9, 9}, .95, .95, cv::BORDER_REFLECT);
    image /= std::max(cv::norm(image), 1.e-6);
    cv::Mat transform;
    cv::dft(image, transform, 0);  // Packed real spectrum, consumed directly by mulSpectrums.
    return transform;
}
Pose coarse(const Cloud& x, const Cloud& y) {
    const auto reference = spectrum(x, Rot::Identity());
    float best = -std::numeric_limits<float>::infinity();
    Pose result;
    constexpr int h = static_cast<int>(17. / resolution);
    for (int deg = -14; deg <= 14; ++deg) {
        const Rot q(Eigen::AngleAxisd(deg * rad, Vec::UnitZ()));
        cv::Mat cross, response;
        cv::mulSpectrums(reference, spectrum(y, q), cross, 0, true);
        cv::dft(cross, response, cv::DFT_INVERSE | cv::DFT_REAL_OUTPUT | cv::DFT_SCALE);
        for (int u = -h; u <= h; ++u) {
            const float* row = response.ptr<float>((width + u) % width);
            for (int v = -h; v <= h; ++v) {
                const float value = row[(width + v) % width];
                if (value > best) {
                    best = value;
                    result = {Vec(u * resolution, v * resolution, 0.), q};
                }
            }
        }
    }
    return result;
}

// Retain separated correlation maxima. The held scans never enter this list
// and are not used in scoring or choosing an initial transform.
std::vector<Pose> starts(const Cloud& x, const Cloud& y) {
    const auto reference = spectrum(x, Rot::Identity());
    struct Candidate {
        float score;
        int u, v, yaw;
    };
    std::vector<Candidate> peaks;
    constexpr int h = static_cast<int>(17. / resolution);
    for (int yaw = -14; yaw <= 14; ++yaw) {
        cv::Mat cross, response;
        const Rot q(Eigen::AngleAxisd(yaw * rad, Vec::UnitZ()));
        cv::mulSpectrums(reference, spectrum(y, q), cross, 0, true);
        cv::dft(cross, response, cv::DFT_INVERSE | cv::DFT_REAL_OUTPUT | cv::DFT_SCALE);
        auto at = [&](int u, int v) { return response.ptr<float>((width + u) % width)[(width + v) % width]; };
        for (int u = -h; u <= h; ++u)
            for (int v = -h; v <= h; ++v) {
                const float z = at(u, v);
                if (!(z > 1.e-4f)) continue;
                bool max = true;
                for (int a = -1; a <= 1 && max; ++a)
                    for (int b = -1; b <= 1; ++b)
                        if (at(u + a, v + b) > z) {
                            max = false;
                            break;
                        }
                if (max) peaks.push_back({z, u, v, yaw});
            }
    }
    std::stable_sort(peaks.begin(), peaks.end(), [](const auto& a, const auto& b) { return a.score > b.score; });
    std::vector<Pose> accepted;
    for (const auto& z : peaks) {
        Pose pose{Vec(z.u * resolution, z.v * resolution, 0.), Rot(Eigen::AngleAxisd(z.yaw * rad, Vec::UnitZ()))};
        const auto same = [&](const Pose& q) {
            return (q.p - pose.p).squaredNorm() < 1.44 && logR(q.q.conjugate() * pose.q).norm() < 6. * rad;
        };
        if (std::none_of(accepted.begin(), accepted.end(), same)) accepted.push_back(pose);
        if (accepted.size() == 5) break;
    }
    return accepted;
}

struct Partition {
    Cloud x, y;
    Index ref, query;
    Partition(Cloud a, Cloud b) : x(std::move(a)), y(std::move(b)), ref(x), query(y) {}
    Partition(const Partition&) = delete;
    Partition& operator=(const Partition&) = delete;

    std::array<double, 2> support(const Pose& t) const {
        if (x.empty() || y.empty()) return {};
        size_t first = 0, second = 0;
        for (const auto& v : y) first += ref.one(t(v), .4).second >= 0;
        for (const auto& v : x) second += query.one(t.inverse(v), .4).second >= 0;
        return {double(first) / y.size(), double(second) / x.size()};
    }

    // Integral of two directional hit rates as the distance limit grows
    // from zero to 0.4 m. A near miss has no influence, a borderline
    // match has little weight and well-centered structure has high weight.
    double merit(const Pose& t) const {
        if (x.empty() || y.empty()) return 0.;
        double direct = 0., reverse = 0.;
        for (const auto& v : y) {
            const auto h = ref.one(t(v), .4);
            if (h.second >= 0) direct += 1. - std::sqrt(h.first) / .4;
        }
        for (const auto& v : x) {
            const auto h = query.one(t.inverse(v), .4);
            if (h.second >= 0) reverse += 1. - std::sqrt(h.first) / .4;
        }
        return std::min(direct / y.size(), reverse / x.size());
    }

    Pose height(Pose trial) const {
        const int count = std::min(1500, static_cast<int>(y.size()));
        std::array<double, 25> scores{};
        const double stride = count > 1 ? (y.size() - 1.) / (count - 1.) : 0.;
        for (int i = 0; i < count; ++i) {
            Vec p = trial(y[i + 1 == count ? y.size() - 1 : static_cast<size_t>(stride * i)]);
            const double z = p.z();
            for (int j = -12; j <= 12; ++j) {
                p.z() = z + .25 * j;
                const auto h = ref.one(p, 1.4);
                if (h.second >= 0) scores[j + 12] += std::exp(-.5 * h.first / (.38 * .38));
            }
        }
        trial.p.z() += .25 * (std::max_element(scores.begin(), scores.end()) - scores.begin() - 12);
        return trial;
    }

    struct FitResult {
        Pose transform;
        Vec extent;
        double quality;
    };
    std::optional<FitResult> align(Pose t) const {
        t = height(t);
        struct Match {
            int left, right;
            double w;
        };
        std::vector<Match> matches;
        matches.reserve(x.size() + y.size());
        std::vector<int> nx(x.size()), ny(y.size());
        Vec span = Vec::Zero();
        for (int epoch = 0; epoch < 13; ++epoch) {
            const double scale = .82 * std::pow(.89, epoch) + .18;
            matches.clear();
            std::fill(nx.begin(), nx.end(), 0);
            std::fill(ny.begin(), ny.end(), 0);
            auto add = [&](int i, int j, double d2, double size) {
                if (i < 0 || j < 0) return;
                matches.push_back({i, j, 1. / (size * std::pow(1. + d2 / (scale * scale), 1.4))});
                ++nx[i];
                ++ny[j];
            };
            for (size_t j = 0; j < y.size(); ++j) {
                const auto h = ref.one(t(y[j]), 2.2 * scale);
                add(h.second, j, h.first, y.size());
            }
            const auto first = matches.size();
            if (first < 18) return {};
            for (size_t i = 0; i < x.size(); ++i) {
                const auto h = query.one(t.inverse(x[i]), 2.2 * scale);
                add(i, h.second, h.first, x.size());
            }
            if (matches.size() - first < 18) return {};
            Vec a = Vec::Zero(), b = Vec::Zero();
            double sum = 0.;
            for (auto& m : matches) {
                m.w /= std::sqrt(double(std::max(nx[m.left], ny[m.right])));
                a += m.w * x[m.left];
                b += m.w * y[m.right];
                sum += m.w;
            }
            a /= sum;
            b /= sum;
            Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
            for (const auto& m : matches) cov.noalias() += m.w * (x[m.left] - a) * (y[m.right] - b).transpose();
            Eigen::JacobiSVD<Eigen::Matrix3d> svd(cov, Eigen::ComputeFullU | Eigen::ComputeFullV);
            if (!svd.singularValues().allFinite()) return {};
            Eigen::Matrix3d u = svd.matrixU();
            const auto vt = svd.matrixV().transpose();
            if ((u * vt).determinant() < 0.) u.col(2) *= -1.;
            t.q = Rot(u * vt).normalized();
            t.p = a - t.q * b;
            span = (svd.singularValues() / sum).cwiseSqrt();
        }
        const auto s = support(t);
        return FitResult{t, span, std::min(s[0], s[1])};
    }
};

void copyScore(const std::array<double, 2>& values, Score& target, int k) {
    target[2 * k] = values[0];
    target[2 * k + 1] = values[1];
}
}  // namespace

Score Measure(Pair ids, const Track& poses, const Scans& scans) {
    Score scores{};
    const auto [i, j] = ids;
    const Pose prior{poses[j].p - poses[i].p, Rot::Identity()};
    for (int k = 0; k < 2; ++k) {
        Partition p(block(poses, scans, i, k), block(poses, scans, j, k));
        copyScore(p.support(prior), scores, k);
    }
    return scores;
}

static Attempt FitWith(Pair ids, const Track& poses, const Scans& scans, bool multiple) {
    const auto [i, j] = ids;
    const Pose prior{poses[j].p - poses[i].p, Rot::Identity()};
    Partition half[] = {{block(poses, scans, i, 0), block(poses, scans, j, 0)},
                        {block(poses, scans, i, 1), block(poses, scans, j, 1)}};
    Attempt result;
    result.ids = ids;
    result.count = static_cast<int>(std::min({half[0].x.size(), half[0].y.size(), half[1].x.size(), half[1].y.size()}));
    for (int k = 0; k < 2; ++k) copyScore(half[k].support(prior), result.before, k);
    if (result.count < 250) return result;
    Pose fit[2];
    bool angles_ok = true;
    for (int k = 0; k < 2; ++k) {
        const auto& held = half[1 - k];
        Partition p(pick(half[k].x, .25), pick(half[k].y, .25));
        std::optional<Partition::FitResult> peak;
        if (!multiple) {
            peak = p.align(coarse(half[k].x, half[k].y));
            const auto odom = p.align(prior);
            if (peak) result.starts[2 * k] = peak->quality;
            if (odom) result.starts[2 * k + 1] = odom->quality;
            if (peak && odom) result.separation[k] = (peak->transform.p - odom->transform.p).norm();
            if (odom && (!peak || odom->quality > peak->quality)) peak = odom;
        } else {
            auto initials = starts(half[k].x, half[k].y);
            initials.push_back(prior);
            std::vector<Partition::FitResult> hypotheses;
            for (const auto& origin : initials) {
                auto fit = p.align(origin);
                if (fit) {
                    result.rivals.push_back(fit->transform);
                    fit->quality = p.merit(fit->transform);
                    hypotheses.push_back(*fit);
                }
            }
            std::stable_sort(hypotheses.begin(), hypotheses.end(),
                             [](const auto& a, const auto& b) { return a.quality > b.quality; });
            if (!hypotheses.empty()) {
                peak = hypotheses.front();
                result.starts[2 * k] = peak->quality;
                for (const auto& candidate : hypotheses) {
                    const auto& a = peak->transform;
                    const auto& b = candidate.transform;
                    const double separation = (a.p - b.p).norm();
                    if (separation <= .65 && logR(a.q.conjugate() * b.q).norm() <= .10) continue;
                    result.starts[2 * k + 1] = candidate.quality;
                    result.separation[k] = separation;
                    if (candidate.quality > .8 * peak->quality) return result;
                    break;
                }
            }
        }
        if (!peak) return result;
        const auto& t = peak->transform;
        // Each half is evaluated on the opposite partition, in both directions.
        copyScore(held.support(t), result.score, k);
        result.extent[k] = peak->extent;
        fit[k] = {t.p - prior.p, t.q};
        const Vec angle = logR(t.q);
        angles_ok = angles_ok && angle.head<2>().norm() <= 2. * rad && std::abs(angle.z()) <= 12. * rad;
    }
    result.estimated = true;
    const Vec delta = fit[1].p - fit[0].p;
    const Vec rotation = logR(fit[0].q.conjugate() * fit[1].q);
    result.scatter = {delta.head<2>().norm(), std::abs(delta.z()), rotation.norm()};
    result.correction = {.5 * (fit[0].p + fit[1].p), (fit[0].q * expR(.5 * rotation)).normalized()};
    const auto& old = result.before;
    result.gain = gain(result.score, {old[2], old[3], old[0], old[1]});
    result.stable = minimum(result.score) >= .15 && result.scatter.x() <= .35 && result.scatter.y() <= .20 &&
                    result.scatter.z() <= 1.5 * rad && angles_ok &&
                    std::min(result.extent[0].y(), result.extent[1].y()) >= 2.;
    result.proposal = result.stable && result.gain >= .10 && result.correction.p.head<2>().norm() <= 20.;
    return result;
}

Attempt Fit(Pair ids, const Track& poses, const Scans& scans) { return FitWith(ids, poses, scans, false); }

static bool distinct(const Attempt& z) {
    for (int k = 0; k < 2; ++k) {
        const double a = z.starts[2 * k], b = z.starts[2 * k + 1];
        if (z.separation[k] > .65 && std::min(a, b) > .8 * std::max(a, b)) return false;
    }
    return true;
}

static void assess(Fold& fold, const Partition& sample, const Pose& prior, const Attempt& a, const Attempt& alt) {
    fold.points[0] = int(sample.x.size());
    fold.points[1] = int(sample.y.size());
    fold.quality = alt.starts;
    fold.separation = alt.separation;
    fold.proposal = alt.proposal;
    const auto& rot = alt.correction.q;
    fold.turn = logR(a.correction.q.conjugate() * rot).norm();
    fold.shift = (a.correction.p - alt.correction.p).norm();
    auto before = sample.support(prior);
    auto after = sample.support({prior.p + alt.correction.p, rot});
    fold.valid = alt.proposal && distinct(alt) && fold.turn <= 1.5 * rad && fold.shift <= .35;
    for (int q = 0; q < 2; ++q) {
        fold.support[q] = after[q];
        fold.gain[q] = after[q] - before[q];
        fold.valid =
            fold.valid && fold.frames[q] >= 4 && fold.points[q] >= 250 && after[q] >= .15 && fold.gain[q] >= .10;
    }
    const Pose winner{prior.p + alt.correction.p, rot};
    const double main_support = std::min(after[0], after[1]);
    fold.held = sample.merit(winner);
    for (const auto& candidate : alt.rivals) {
        if ((winner.p - candidate.p).norm() <= .65 && logR(winner.q.conjugate() * candidate.q).norm() <= .10)
            continue;
        const auto match = sample.support(candidate);
        fold.alternative = std::max(fold.alternative, std::min(match[0], match[1]));
        fold.competitor = std::max(fold.competitor, sample.merit(candidate));
        ++fold.alternatives;
    }
    fold.valid =
        fold.valid && fold.held > 0. && fold.alternative <= .8 * main_support && fold.competitor <= .8 * fold.held;
}

// Cross-fit whole scans. In each fold the held observations are absent
// from both the initialization and the iterative alignment.
bool Independent(Attempt& a, const Track& poses, const Scans& scans) {
    const auto [i, j] = a.ids;
    if (!a.proposal || j - i <= 56 || a.correction.p.norm() > 20. || i < 0 || j >= int(poses.size())) return false;
    if (!distinct(a)) return false;
    const Pose prior{poses[j].p - poses[i].p, Rot::Identity()};
    bool accepted = true;
    for (int f = 0; f < 3; ++f) {
        auto& fold = a.folds[f];
        Scans training(poses.size()), held(poses.size());
        for (int k = 0; k < int(poses.size()); ++k) {
            int side = std::abs(k - i) <= 14 ? 0 : std::abs(k - j) <= 14 ? 1 : -1;
            if (side < 0) continue;
            if (k % 3 == f) {
                held[k] = scans[k];
                if (!held[k].empty()) ++fold.frames[side];
            } else
                training[k] = scans[k];
        }
        Partition sample(block(poses, held, i, -1), block(poses, held, j, -1));
        const auto alt = FitWith(a.ids, poses, training, true);
        assess(fold, sample, prior, a, alt);
        accepted = accepted && fold.valid;
    }
    return accepted;
}

// Test the next viewpoint once. The last ordinary query keeps its original
// history anchor. Only earlier scans may initialize the forward prediction.
bool ConfirmSuffix(const Attempt& witness, const Track& poses, const Scans& scans, SuffixEvidence& out) {
    const int i = witness.ids.first, j = witness.ids.second, last = int(poses.size()) - 1;
    if (!witness.independent || j - i <= 56 || i < 0 || last - j < 4 || last - j > 14 ||
        scans.size() != poses.size()) return false;
    const Vec delta = poses[last].p - poses[j].p;
    if (delta.norm() < 1.) return false;
    out.considered = true;
    out.anchor = witness.ids;
    out.span = delta.norm();
    out.step = "prefix";
    auto& test = out.prediction;
    Scans prefix(scans.size()), suffix(scans.size());
    for (int k = std::max(0, i - 14); k <= i + 14; ++k) {
        prefix[k] = scans[k];
        if (!scans[k].empty()) ++test.frames[0];
    }
    for (int k = j - 14; k <= j; ++k) prefix[k] = scans[k];
    for (int k = j + 1; k <= last; ++k) {
        suffix[k] = scans[k];
        if (!scans[k].empty()) ++test.frames[1];
    }
    const auto alt = FitWith(witness.ids, poses, prefix, true);
    if (!alt.proposal || alt.correction.p.norm() > 20.) return false;
    const Pose prior{poses[j].p - poses[i].p, Rot::Identity()};
    Partition future(block(poses, scans, i, -1), block(poses, suffix, j, -1));
    // All query scans in this test were absent from the preceding fit.
    out.step = "prediction";
    assess(test, future, prior, witness, alt);
    if (!test.valid || !test.alternatives) return false;
    out.step = "terminal";
    auto& terminal = out.terminal;
    terminal = Fit({i, last}, poses, scans);
    terminal.independent = Independent(terminal, poses, scans);
    if (!terminal.independent) return false;
    out.step = "agreement";
    const auto& end = terminal.correction;
    auto agrees = [&](const Pose& x) {
        const double shift = (x(delta) - delta - end.p).norm();
        const double angle = logR(x.q.conjugate() * end.q).norm();
        out.max_shift = std::max(out.max_shift, shift);
        out.max_angle = std::max(out.max_angle, angle);
        return shift <= .35 && angle <= 1.5 * rad;
    };
    const bool a = agrees(witness.correction);
    const bool b = agrees(alt.correction);
    out.confirmed = a && b;
    if (out.confirmed) out.step = "confirmed";
    return out.confirmed;
}

}  // namespace lightning::crossing::detail
