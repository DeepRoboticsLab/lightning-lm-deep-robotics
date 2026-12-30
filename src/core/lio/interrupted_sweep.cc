#include "core/lio/interrupted_sweep.h"

#include "core/lio/imu_processing.hpp"
#include "core/lio/surface_patch.hpp"

#include <array>
#include <iomanip>

namespace lightning::lio {
namespace {

constexpr int min_knot_rays = 40;

// Estimate a nuisance pose partway through a long unobserved sweep. The
// provisional end frame is only a coordinate system for the correction.
// No pose, timestamp, covariance or map update is made by this fit.
std::optional<SE3> EstimateKnot(LaserMapping::IVoxType &map, const PointCloudType &scan,
                                const NavState &state, const ImuProcess &imu, double begin, double missing) {
    if (missing <= .07) return std::nullopt;
    constexpr int budget = 320;
    const double anchor = imu.AnchorWeight(.5 * missing);
    const SE3 prior = state.GetPose(), sensor(state.offset_R_lidar_, state.offset_t_lidar_);
    std::vector<size_t> early;
    std::vector<double> times;
    for (size_t i = 0; i < scan.size(); ++i) {
        if (i % 5 == 0) continue;
        const double a = 2. * imu.GapProgress(begin + scan[i].timestamp * .001, missing);
        if (a <= .0 || a > 1.) continue;
        times.push_back(anchor + (1. - anchor) * a);
        early.push_back(i);
    }
    if (early.size() < min_knot_rays || times.back() - times.front() < .3 * (1. - anchor)) return std::nullopt;
    const size_t stride = (early.size() + budget - 1) / budget;
    SE3 knot = prior;
    PointVector near;
    near.reserve(10);
    for (int iter = 0; iter < 5; ++iter) {
        const GapMotion motion(prior, knot);
        Mat6d H = Mat6d::Zero();
        Vec6d g = Vec6d::Zero();
        int inliers = 0;
        for (size_t j = 0; j < early.size(); j += stride) {
            const Vec3d point = scan[early[j]].getVector3fMap().cast<double>();
            PointType q;
            q.getVector3fMap() = motion.World(sensor * point, times[j]).cast<float>();
            near.clear();
            map.GetClosestPoint(q, near, 10);
            Vec4f plane;
            if (!FitSurface(near, fasterlio::ESTI_PLANE_THRESHOLD, plane)) continue;
            const double e = plane.head<3>().dot(q.getVector3fMap()) + plane.w();
            if (std::abs(e) > .23) continue;
            if (std::abs(e) < .10) ++inliers;
            const Vec6d J = motion.Row(point, sensor, plane.head<3>().cast<double>(), times[j], false).head<6>().transpose();
            const double weight = std::min(1., point.squaredNorm() / 2.25) / (1. + e * e / (.08 * .08));
            H.selfadjointView<Eigen::Lower>().rankUpdate(J, weight);
            g.noalias() += (weight * e) * J;
        }
        if (inliers < 16 || inliers * stride < .12 * early.size()) return std::nullopt;
        const Vec3d delta = (prior.so3().inverse() * knot.so3()).log();
        const double turn = imu.PredictedTurn(.5 * missing).norm();
        const double rot_info = .001 / (.0004 + .09 * turn * turn);
        H.diagonal().head<3>().array() += .6;
        H.diagonal().tail<3>().array() += rot_info;
        g.head<3>() += .6 * (knot.translation() - prior.translation());
        g.tail<3>() += rot_info * delta;
        const Vec6d dx = H.ldlt().solve(-g);
        if (!dx.allFinite()) return std::nullopt;
        knot.translation() += dx.head<3>();
        knot.so3() = knot.so3() * SO3::exp(dx.tail<3>());
        if (dx.norm() < .0005) break;
    }
    if ((knot.translation() - prior.translation()).norm() > .35 ||
        (prior.so3().inverse() * knot.so3()).log().norm() > .30) return std::nullopt;
    return knot;
}

constexpr size_t ray_budget = 256;

template <class Visit>
void VisitFitRays(const PointCloudType &scan, Visit visit) {
    const auto eligible = scan.size() - (scan.size() + 4) / 5;
    const size_t n = std::min(ray_budget, eligible);
    for (size_t j = 0; j < n; ++j) {
        // In each group of five, index zero is unseen until final validation.
        const size_t k = (2 * j + 1) * eligible / (2 * n);
        visit(scan.points[k + k / 4 + 1]);
    }
}

// A moving nearby object can produce the same normal change as a reversal
// of sensor motion. Veto that proposal only with separate, more distant
// returns. Both predictions are evaluated on the same tangent plane, found
// at their midpoint. Do not favor the association of either hypothesis.
bool BackgroundDisagrees(LaserMapping::IVoxType &map, const PointCloudType &sample, const SE3 &sensor,
                         const ImuProcess &imu, double begin, double missing, const PlaneTurn &turn) {
    PointVector near;
    near.reserve(10);
    double coast = 0., proposed = 0., energy = 0.;
    int eligible = 0, count = 0;
    VisitFitRays(sample, [&](const PointType &p) {
        const Vec3d ray = sensor * p.getVector3fMap().cast<double>().eval();
        if (ray.squaredNorm() < PlaneTurn::max_range * PlaneTurn::max_range) return;
        const double a = imu.GapProgress(begin + p.timestamp * .001, missing);
        if (a <= 0.) return;
        ++eligible;
        const Vec3d x = turn.prior * ray, y = turn.prior * (turn.At(a) * ray);
        PointType q;
        q.getVector3fMap() = (.5 * (x + y)).cast<float>();
        near.clear();
        map.GetClosestPoint(q, near, 10);
        Vec4f plane;
        if (!FitSurface(near, fasterlio::ESTI_PLANE_THRESHOLD, plane)) return;
        const auto score = [&](const Vec3d &v) {
            const double e = plane.head<3>().cast<double>().dot(v) + plane.w();
            return 1. / (1. + e * e / (.06 * .06));
        };
        const double u = score(x), v = score(y);
        coast += u;
        proposed += v;
        energy += (u - v) * (u - v);
        ++count;
    });
    // A relative advantage between two poor matches is ambiguous. Require
    // majority support for coasting, counting unmatched rays as zero.
    const bool veto = 2. * coast > eligible && coast > 1.05 * proposed &&
                      coast - proposed > 2. * std::sqrt(energy);
    LOG(INFO) << "GAP_TILT_CHECK " << eligible << " " << count << " " << coast << " "
              << proposed << " " << energy << " " << veto;
    return veto;
}

// Initial rotation estimates for an interrupted sweep. This code only
// reads geometry. It never touches the filter covariance, update counters,
// held-out observations or saved maps.
Vec3d SelectTurn(LaserMapping::IVoxType &map, const PointCloudType &scan, const NavState &state,
                 const ImuProcess &imu, double begin, double missing, double anchor) {
    struct Ray {
        Vec3d body;
        double fraction, weight;
    };
    std::vector<Ray> rays;
    rays.reserve(ray_budget);
    const SE3 sensor(state.offset_R_lidar_, state.offset_t_lidar_);
    VisitFitRays(scan, [&](const PointType &p) {
        const Vec3d b = p.getVector3fMap().cast<double>();
        const double a = imu.GapProgress(begin + p.timestamp * .001, missing);
        const double w = std::min(1., b.squaredNorm() / 2.25) * (.25 + a);
        rays.push_back({sensor * b, a, w});
    });

    const Vec3d turn = imu.PredictedTurn(missing);
    Vec3d best = Vec3d::Zero();
    double support = 0.;
    std::array<double, ray_budget> incumbent{};
    PointVector near;
    near.reserve(10);
    const auto attempt = [&](const Vec3d &offset) {
        // Compare each hypothesis on the very same rays. Losing a
        // correspondence counts as zero instead of changing the sample.
        std::array<double, ray_budget> response{};
        double score = 0.;
        size_t relocated = 0;
        for (size_t j = 0; j < rays.size(); ++j) {
            const auto &ray = rays[j];
            const double a = ray.fraction + (1. - ray.fraction) * anchor;
            PointType q;
            const Vec3d moved = SO3::exp(a * offset) * ray.body;
            if ((moved - ray.body).norm() > 5. * fasterlio::ESTI_PLANE_THRESHOLD) ++relocated;
            q.getVector3fMap() = (state.rot_ * moved + state.pos_).cast<float>();
            near.clear();
            map.GetClosestPoint(q, near, 10);
            Vec4f plane;
            if (!FitSurface(near, fasterlio::ESTI_PLANE_THRESHOLD, plane)) continue;
            const double e = plane.head<3>().dot(q.getVector3fMap()) + plane.w();
            response[j] = ray.weight / (1. + e * e / (.06 * .06));
            score += response[j];
        }
        // Sparse geometry can give one accidental plane more than 5% of
        // the score. Require distributed gains when most rays move well
        // outside their original plane tolerance. A large angle at short
        // range can still be a local correction during abrupt motion.
        double energy = 0.;
        for (size_t j = 0; j < rays.size(); ++j) {
            const double delta = response[j] - incumbent[j];
            energy += delta * delta;
        }
        const bool local = 2 * relocated <= rays.size();
        if (score > 1.05 * support && (local || score - support > 2. * std::sqrt(energy))) {
            incumbent = response;
            support = score;
            best = offset;
        }
    };
    attempt(Vec3d::Zero());
    if (turn.norm() > .04)
        for (double scale : {-.5, -1., .5}) attempt(scale * turn);
    if (missing > .07) {
        const double change = std::min(.30, 20. * missing * missing);
        for (double step : {change, change * .5}) {
            const Vec3d center = best;
            for (int j = 0; j < 3; ++j) {
                attempt(center + step * Vec3d::Unit(j));
                attempt(center - step * Vec3d::Unit(j));
            }
        }
    }
    LOG(INFO) << "GAP_LINEARIZATION " << turn.norm() << " " << best.transpose() << " " << support;
    return best;
}

}  // namespace

bool InterruptedSweep::GapBeforeRays(const ImuProcess &imu, double first_ray, double missing) {
    if (missing <= .07) return false;
    const double before = missing * imu.GapProgress(first_ray, missing);
    const double observed = missing - before;
    // Decimation can span two consecutive LiDAR packets. If most of a
    // packet was acquired during the gap, its firings still constrain a
    // change of pose. Do not rigidly align an uncorrected moving sweep.
    if (missing > .125) return before > .125 || observed < .07;
    return before > .07 && observed < min_span;
}

double InterruptedSweep::FirstWeight(double stamp) const {
    const double a = std::min(1., 2. * imu_.GapProgress(stamp, missing_));
    return a + (1. - a) * imu_.AnchorWeight(.5 * missing_);
}

double InterruptedSweep::LastWeight(double stamp) const {
    if (!middle_) {
        const double a = imu_.GapProgress(stamp, missing_);
        return anchor_ + (1. - anchor_) * a;
    }
    const double a = std::max(0., 2. * imu_.GapProgress(stamp, missing_) - 1.);
    return a + (1. - a) * imu_.AnchorWeight(.5 * missing_);
}

void InterruptedSweep::ApplyShape(PointCloudType &cloud) const {
    if (turn_) {
        const SO3 terminal = turn_->At(1.).inverse();
        const SE3 inverse = sensor_.inverse();
        for (auto &p : cloud) {
            const double a = imu_.GapProgress(begin_ + p.timestamp * .001, missing_);
            const Vec3d x = sensor_ * p.getVector3fMap().cast<double>().eval();
            p.getVector3fMap() = (inverse * (terminal * (turn_->At(a) * x))).cast<float>();
        }
        return;
    }
    if (!middle_) return;
    const SE3 inverse = (origin_ * sensor_).inverse();
    for (auto &p : cloud.points) {
        const double a = FirstWeight(begin_ + p.timestamp * .001);
        if (a == 1.) continue;
        const Vec3d ray = sensor_ * p.getVector3fMap().cast<double>().eval();
        p.getVector3fMap() = (inverse * middle_->World(ray, a)).cast<float>();
    }
}

InterruptedSweep::InterruptedSweep(LaserMapping::IVoxType &map, ImuProcess &imu, const NavState &prior,
                                   double begin, double missing, PointCloudType &sample, std::vector<double> &weights,
                                   const PointCloudType &dense)
    : imu_(imu), begin_(begin), missing_(missing), origin_(prior.GetPose()),
      sensor_(prior.offset_R_lidar_, prior.offset_t_lidar_) {
    // TimedVoxels preserves temporal order. The first interval estimates
    // relative motion and is disjoint from the terminal filter measurement.
    const auto boundary = std::partition_point(sample.begin(), sample.end(), [&](const auto &p) {
        return imu_.GapProgress(begin_ + p.timestamp * .001, missing_) <= .5;
    });
    const int first_count = int(boundary - sample.begin());
    const int early_fit = first_count - (first_count + 4) / 5;
    // Splitting doubles the motion parameters. Require about 100 usable
    // fit rays beyond the knot, with a separate fifth left for validation.
    double leverage = 0.;
    for (size_t i = first_count; i < sample.size(); ++i) {
        if (i % 5 == 0) continue;
        leverage += std::min(1., sample[i].getVector3fMap().squaredNorm() / 2.25);
    }
    // With little support near the end of a long gap, a small error
    // common to all rays is amplified by 1 / weight. A gain above two
    // in a single visible direction can alternate and grow on each scan.
    // Use the equal-uncertainty limit when we cannot observe a second knot.
    anchor_ = missing_ > .07 && leverage < 100. ? .5 : imu_.AnchorWeight(missing_);
    const auto knot = leverage >= 100. ? EstimateKnot(map, sample, prior, imu_, begin_, missing_) : std::nullopt;
    // A few late cells can hide a broad surface at close range. Estimate
    // tilt changes only from unused firings in a continuous unobserved tail.
    if (leverage < 100. && early_fit >= min_knot_rays && missing_ > .07 && missing_ <= .125 &&
        imu_.GapProgress(prior.timestamp_ - missing_, missing_) < .001) {
        turn_ = PlaneTurn::Estimate(dense, sample, sensor_, origin_, (prior.timestamp_ - begin_) * 1.e3, missing_ * 1.e3);
        if (turn_ && (!turn_->Reverses(imu_.PredictedTurn(missing_)) ||
                      BackgroundDisagrees(map, sample, sensor_, imu_, begin_, missing_, *turn_))) {
            turn_.reset();
        }
    }
    if (turn_) {
        origin_.so3() = prior.rot_ * turn_->At(1.);
        ApplyShape(sample);
        seed_ = origin_.so3();
        LOG(INFO) << std::setprecision(17) << "GAP_TILT " << prior.timestamp_ << " " << missing_ << " "
                  << turn_->turn.transpose() << " " << turn_->bend.transpose() << " "
                  << imu_.PredictedTurn(missing_).transpose() << " " << leverage;
    } else if (knot) {
        fitted_prefix_ = first_count;
        middle_.emplace(origin_, *knot);
        const Vec3d spin = (prior.rot_.inverse() * knot->so3()).log();
        origin_ = *knot;
        ApplyShape(sample);
        seed_ = knot->so3();
        LOG(INFO) << "GAP_KNOT " << spin.transpose() << " " << first_count << " " << leverage;
    } else if (missing_ > .125 && early_fit < min_knot_rays) {
        // If decimation hid the first half, the turn and the translation
        // already accumulated before the first ray are strongly coupled.
        // Never cancel the observed angular rate by a rotation-only vote.
        // Start the joint pose update at the motion prior instead.
        LOG(INFO) << "GAP_LATE_SWEEP " << early_fit << " " << missing_;
    } else if (imu_.PredictedTurn(missing_).norm() > .08 || missing_ > .07) {
        const auto offset = SelectTurn(map, sample, prior, imu_, begin_, missing_, anchor_);
        if (offset.squaredNorm() > 0.) seed_ = prior.rot_ * SO3::exp(offset);
    }
    weights.resize(sample.size());
    std::transform(sample.begin(), sample.end(), weights.begin(), [&](const auto &p) {
        return LastWeight(begin_ + p.timestamp * .001);
    });
}

void InterruptedSweep::Commit(const NavState &result, PointCloudType &full, PointCloudType &sample) {
    const GapMotion correction(origin_, result.GetPose());
    const SE3 sensor(result.offset_R_lidar_, result.offset_t_lidar_);
    const SE3 inverse = (result.GetPose() * sensor).inverse();
    ApplyShape(full);
    for (auto *cloud : {&full, &sample}) {
        for (auto &p : cloud->points) {
            const Vec3d ray = sensor * p.getVector3fMap().cast<double>().eval();
            p.getVector3fMap() = (inverse * correction.World(ray, LastWeight(begin_ + p.timestamp * .001))).cast<float>();
        }
    }
    if (turn_) imu_.CorrectKnots(*turn_, [&](double t) { return imu_.GapProgress(t, missing_); });
    if (middle_) imu_.CorrectKnots(*middle_, [&](double t) { return FirstWeight(t); });
    imu_.CorrectKnots(correction, [&](double t) { return LastWeight(t); });
}

}  // namespace lightning::lio
