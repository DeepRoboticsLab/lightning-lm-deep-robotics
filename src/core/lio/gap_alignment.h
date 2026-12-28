#pragma once
#include <algorithm>
#include <cmath>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <vector>
#include "common/nav_state.h"
#include "common/point_def.h"

namespace lightning {

// Generate a few translation hypotheses directly from a prior scan.
// Coarse 3D votes cost a bounded number of point pairs and do not extrapolate
// pre-outage velocity across a turn. Leave odd source samples for verification.
inline void ScanGapSeeds(const PointCloudType& previous, const std::vector<Vec3d>& body,
                         const NavState& last, const SO3& initial, double dt, std::vector<Vec3d>& seeds) {
    const SO3 relative = last.rot_.inverse() * initial;
    std::vector<Vec3f> source, target;
    auto eligible = [](const Vec3d& p) { return p.z() > -.25 && p.squaredNorm() > 1. && p.squaredNorm() < 625.; };
    for (size_t i = 0; i < body.size(); i += 2) {
        if (eligible(body[i])) source.push_back((relative * body[i]).cast<float>());
    }
    const size_t sample = std::min<size_t>(previous.size(), 5000);
    for (size_t i = 0; i < sample; ++i) {
        const auto& p = previous.at(i * previous.size() / sample);
        const Vec3d q = last.offset_R_lidar_ * Vec3d(p.x, p.y, p.z) + last.offset_t_lidar_;
        if (eligible(q)) target.push_back(q.cast<float>());
    }
    if (source.size() < 20 || target.size() < 40) return;
    constexpr float step = .65f;
    const float reach = std::min(15., .6 + 2.5 * dt);
    const int radius = std::ceil(reach / step);
    const int width = 2 * radius + 1;
    struct Bin {
        Vec3f sum = Vec3f::Zero();
        int last = -1;
        int count = 0;
    };
    std::vector<Bin> bins(width * width * width);
    const size_t n = std::min<size_t>(200, source.size());
    const size_t m = std::min<size_t>(1600, target.size());
    for (size_t i = 0; i < n; ++i) {
        const Vec3f& x = source[i * source.size() / n];
        for (size_t j = 0; j < m; ++j) {
            const Vec3f d = target[j * target.size() / m] - x;
            if (!(d.squaredNorm() < reach * reach)) continue;
            const auto key = (d / step).array().round().cast<int>().eval();
            auto& bin = bins[((key.x() + radius) * width + key.y() + radius) * width + key.z() + radius];
            if (bin.last == static_cast<int>(i)) continue;
            bin.last = i;
            ++bin.count;
            bin.sum += d;
        }
    }
    // Non-maximum suppression. Votes alone can never change the estimate.
    std::vector<Vec3d> modes;
    for (size_t k = 0; k < 6; ++k) {
        int best = std::max(6, static_cast<int>(n / 14));
        Vec3d shift = Vec3d::Zero();
        for (const auto& cell : bins) {
            if (cell.count < best) continue;
            const Vec3d candidate = last.rot_ * (cell.sum.cast<double>() / cell.count);
            if (std::any_of(modes.begin(), modes.end(), [&](const auto& x) {
                return (candidate - x).squaredNorm() < .8 * .8;
            })) continue;
            best = cell.count + 1;
            shift = candidate;
        }
        if (shift.isZero()) break;
        modes.push_back(shift);
        seeds.push_back(shift);
    }
}

// An unobserved acceleration makes translation uncertain even when relative
// rotation was measured. Try a bounded set of motion predictions in the
// existing local map. No new global frame, map edits or trajectory feedback.
template<class Map>
bool ReacquireAfterGap(const PointCloudType& scan, Map& map, const NavState& last, NavState& prediction,
                       const CloudPtr& previous, const SO3& initial,
                       const Vec3d& integrated = Vec3d::Zero()) {
    const double dt = prediction.timestamp_ - last.timestamp_;
    if (!std::isfinite(dt) || dt < 0.3 || dt > 8.5 || scan.size() < 160) return false;
    const Vec3d travel = prediction.pos_ - last.pos_;
    const Vec3d turn = (initial * last.rot_.inverse()).log();
    if (!travel.allFinite() || travel.norm() > 6 * dt || !turn.allFinite()) return false;

    // Use all three components of the relative rotation. These are seeds,
    // not constraints. Both deceleration and continuing a turn are possible.
    Vec3d arc = Vec3d::Zero();
    for (int k = 0; k < 8; ++k) arc += SO3::exp(turn * ((k + 0.5) / 8.)) * travel / 8.;
    std::vector<Vec3d> seeds = {travel, travel * 1.25, travel * 0.75, travel * 0.5, travel * 0.25,
                           arc, arc * 1.25, arc * 0.65, (travel + arc) * 0.5, Vec3d::Zero()};
    const bool turning = dt > .85 && integrated.allFinite() && integrated.norm() > .2 * dt &&
                         integrated.norm() < 6. * dt && (integrated - travel).norm() > .15 * dt;
    if (turning) {
        for (double f : {1., .9, .8, .65, .5, .3, .25, 1.1, 1.2}) seeds.push_back(integrated * f);
    }
    const size_t count = std::min<size_t>(800, scan.size());
    std::vector<Vec3d> body;
    for (size_t i = 0; i < count; ++i) {
        const auto& p = scan.points[i * scan.size() / count];
        body.push_back(prediction.offset_R_lidar_ * Vec3d(p.x, p.y, p.z) + prediction.offset_t_lidar_);
    }
    if (dt > .85 && previous) ScanGapSeeds(*previous, body, last, initial, dt, seeds);
    PointVector near;
    // Velocity before a stop is uninformative about motion after it.
    // Rank translations along all three measured body axes in both signs.
    // Probe only the even (registration) subset, and refine at most four.
    if (dt > 0.65 && travel.norm() < 0.75 * dt) {
        std::vector<std::pair<double, Vec3d>> options;
        for (int axis = 0; axis < 3; ++axis) {
            const Vec3d direction = last.rot_ * Vec3d::Unit(axis);
            for (int i = -8; i <= 8; ++i) {
                if (i == 0 || std::abs(i) * 0.6 > 2.5 * dt) continue;
                const Vec3d shift = direction * (i * 0.6);
                double score = 0;
                for (size_t j = 0; j < body.size(); j += 6) {
                    PointType x;
                    x.getVector3fMap() = (initial * body[j] + last.pos_ + shift).cast<float>();
                    if (!map.GetClosestPoint(x, near, 1)) continue;
                    const double d2 = (near.front().getVector3fMap() - x.getVector3fMap()).squaredNorm();
                    score += (body[j].z() > -0.25 ? 1. : .2) * std::max(0., 1 - d2 / .36);
                }
                options.emplace_back(score, shift);
            }
        }
        std::stable_sort(options.begin(), options.end(), [](const auto& l, const auto& r) { return l.first > r.first; });
        for (size_t i = 0; i < std::min<size_t>(4, options.size()); ++i) seeds.push_back(options[i].second);
    }
    struct Trial {
        SO3 rotation;
        Vec3d position;
        double score = 0;
        int strength = 0;
    };
    auto run = [&](Trial& trial, bool verify, bool reverse = false) {
        Mat6d h = Mat6d::Zero();
        Vec6d b = Vec6d::Zero();
        double score = 0, total = 0;
        int n = 0;
        for (size_t i = verify != reverse ? 1 : 0; i < body.size(); i += 2) {
            const Vec3d x = trial.rotation * body[i];
            const Vec3d world = x + trial.position;
            const double w = body[i].z() > -0.25 ? 1.0 : 0.3;
            total += w;
            PointType p;
            p.getVector3fMap() = world.cast<float>();
            if (!map.GetClosestPoint(p, near, 6) || near.size() < 4) continue;
            const float d2 = (near.front().getVector3fMap() - p.getVector3fMap()).squaredNorm();
            if (d2 > (verify ? 0.36f : 1.0f)) continue;
            Vec3f center = Vec3f::Zero();
            for (const auto& y : near) center += y.getVector3fMap();
            center /= near.size();
            Mat3f cov = Mat3f::Zero();
            for (const auto& y : near) {
                const Vec3f a = y.getVector3fMap() - center;
                cov.noalias() += a * a.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Mat3f> eig;
            eig.computeDirect(cov);
            if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < 0.001f ||
                eig.eigenvalues()[0] > 0.15f * eig.eigenvalues()[1]) continue;
            const Vec3d normal = eig.eigenvectors().col(0).cast<double>();
            const double e = normal.dot(center.cast<double>() - world);
            if (verify) score += w * (1 - d2 / 0.36) / (1 + e * e / 0.0144);
            Vec6d j;
            j << x.cross(normal), normal;
            const double weight = 0.08 / std::max(0.08, std::abs(e));
            h.noalias() += weight * j * j.transpose();
            b.noalias() += j * (weight * e);
            ++n;
        }
        if (n < 25) return false;
        if (verify) {
            Eigen::SelfAdjointEigenSolver<Mat3d> eig(h.bottomRightCorner<3, 3>(), Eigen::EigenvaluesOnly);
            if (eig.info() != Eigen::Success || eig.eigenvalues()[0] < 0.005 * n) return false;
            trial.score = score / total;
            trial.strength = n;
            return true;
        }
        h.diagonal().head<3>().array() += 20;
        h.diagonal().tail<3>().array() += 1;
        b.head<3>() += 20 * (initial * trial.rotation.inverse()).log();
        const Vec6d step = h.ldlt().solve(b);
        if (!step.allFinite() || step.head<3>().norm() > 0.15 || step.tail<3>().norm() > 1.0) return false;
        trial.rotation = SO3::exp(step.head<3>()) * trial.rotation;
        trial.position += step.tail<3>();
        return step.norm() > 0.002;
    };
    Trial base{prediction.rot_, prediction.pos_};
    run(base, true);
    std::vector<Trial> fits;
    std::vector<Vec3d> starts;
    for (const auto& shift : seeds) {
        // Do not count nearly identical starting points as two solutions.
        if (std::any_of(starts.begin(), starts.end(),
                        [&](const Vec3d& a) { return (a - shift).squaredNorm() < 0.01; })) continue;
        starts.push_back(shift);
        Trial p{initial, last.pos_ + shift};
        for (int i = 0; i < 10 && run(p, false); ++i) {}
        const double angle = (initial.inverse() * p.rotation).log().norm();
        const double move = (p.position - prediction.pos_).norm();
        if (angle < 0.14 && move < 0.6 + 2 * dt && run(p, true)) {
            fits.push_back(p);
            LOG(INFO) << "gap proposal " << shift.transpose() << " shift "
                      << (p.position - prediction.pos_).transpose() << " angle " << angle << " score " << p.score;
        }
    }
    if (fits.size() < 2) return false;
    // A short outage has a smaller reachable set. Favor a smaller change
    // when distinct modes have similar support (e.g. repeated corridors).
    const auto merit = [&](const Trial& f) {
        const Vec3d d = f.position - last.pos_;
        const double distance = std::min((d - travel).squaredNorm(), (d - arc).squaredNorm());
        // Weight support by a broad motion likelihood. An additive
        // displacement penalty can favor a poor fit on a sparse scan.
        const double precision = std::clamp(travel.norm() / dt, 0.15, 0.5);
        // A speed change along the same axis is not an observed turn.
        // In a sustained outage the body speed can be older than the
        // propagated velocity. Do not let it suppress a well supported fit.
        const double prior = std::exp(-precision * distance / std::pow(0.3 + dt * 0.8, 2));
        if (turning) {
            // A change in speed makes travel distance uncertain. The
            // direction obtained from the measured turns still helps
            // disambiguate repeated walls. Allow all 3-D directions.
            const Vec3d dir = integrated.normalized();
            const double along = d.dot(dir);
            const double across = (d - along * dir).norm();
            const double cost = std::pow(across / (.35 + .25 * dt), 2) +
                                std::pow((along - integrated.norm()) / (.4 + (along >= 0. ? .95 : .42) * dt), 2);
            const double arc_prior = std::exp(-.5 * cost);
            return f.score * std::max(prior, arc_prior);
        }
        return f.score * prior;
    };
    const auto& best = *std::max_element(fits.begin(), fits.end(),
        [&](const Trial& a, const Trial& b) { return merit(a) < merit(b); });
    int agree = 0;
    double runner_up = 0;
    for (const auto& fit : fits) {
        if ((best.position - fit.position).norm() < 0.25 &&
            (best.rotation.inverse() * fit.rotation).log().norm() < 0.04) ++agree;
        else runner_up = std::max(runner_up, merit(fit));
    }
    LOG(INFO) << "gap search score " << base.score << " -> " << best.score << " support "
              << best.strength << " consensus " << agree << "/" << fits.size()
              << " shift " << (best.position - prediction.pos_).transpose();
    if (best.score < 0.12 || best.score < base.score + 0.035) return false;
    if (agree < 2) {
        // When a single seed yields a good fit, require support on the
        // opposite sample partition. If another mode has similar merit,
        // require both halves to agree on strong absolute support.
        const bool ambiguous = merit(best) < runner_up + .04;
        if (best.strength < .20 * body.size() || best.score < base.score + .10 ||
            (ambiguous && (best.strength < .25 * body.size() || best.score < .4))) return false;
        // Verify on the other samples starting inside the map search
        // radius, even if the two initial poses were metres apart.
        const Vec3d delta = prediction.pos_ - best.position;
        Trial check{initial, best.position + std::min(.1, .15 / std::max(1.e-6, delta.norm())) * delta};
        for (int i = 0; i < 8 && run(check, false, true); ++i) {}
        const bool valid = run(check, true, true);
        LOG(INFO) << "gap independent fit " << (check.position-best.position).norm() << " m, "
                  << (check.rotation.inverse()*best.rotation).log().norm() << " rad, score " << check.score;
        if (!valid || (check.position - best.position).norm() > 0.25 ||
            (check.rotation.inverse() * best.rotation).log().norm() > 0.04 ||
            check.score < best.score * 0.65 ||
            (ambiguous && (check.strength < .25 * body.size() || check.score < .4))) return false;
    }
    prediction.vel_ += (best.position - prediction.pos_) / dt;
    prediction.pos_ = best.position;
    prediction.rot_ = best.rotation;
    return true;
}
}  // namespace lightning
