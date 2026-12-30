#include "core/lio/laser_mapping.h"
#include "core/lio/history_view.hpp"
#include "core/registration/surfel_alignment.h"

#include <algorithm>
#include <iomanip>

namespace lightning {

void LaserMapping::RememberScan() {
    const SE3 pose = state_point_.GetPose() * SE3(state_point_.offset_R_lidar_, state_point_.offset_t_lidar_);
    if (!local_history_.empty()) {
        const auto &last = local_history_.back();
        if (lidar_end_time_ - last.time < .35 && (pose.translation() - last.pose.translation()).norm() < .5 &&
            (last.pose.so3().inverse() * pose.so3()).log().norm() < .17)
            return;
    }
    // Retain a bounded set of snapshots, including localization mode where
    // keyframes are normally released. Unconfirmed scans never enter this set.
    local_history_.push_back({pose, scan_undistort_, lidar_end_time_});
    if (local_history_.size() > 16) local_history_.pop_front();
}

bool LaserMapping::Reacquire(double elapsed) {
    if (local_history_.empty()) return false;
    registration::Points fixed, moving, reserve;
    moving.reserve(scan_undistort_->size());
    for (const auto &p : scan_undistort_->points) moving.emplace_back(p.getVector3fMap());

    auto x = kf_.GetX();
    const SE3 imu_from_lidar(x.offset_R_lidar_, x.offset_t_lidar_);
    const auto last = state_point_.GetPose() * imu_from_lidar;
    registration::Search search;
    search.initial = x.GetPose() * imu_from_lidar;
    search.origin = last.translation();
    search.up = -state_point_.grav_.vec_;
    search.radius = std::min(16., 1. + elapsed * (2.5 + state_point_.vel_.norm()));
    search.yaw = std::min(M_PI, .2 + 1.9 * elapsed);
    search.altitude = std::min(5., .6 + elapsed);
    search.hypotheses = elapsed > 1 ? 10 : 5;
    if (uncovered_ == 0.) {
        // A working gyro still measures a turn across a missing LiDAR
        // interval, even when a velocity-only prediction loses translation.
        search.yaw = std::min(.35, .08 + .03 * elapsed);
    } else if (elapsed > 1.5) {
        // The last trusted attitude is safer than extrapolating roll and pitch
        // across a long outage. Yaw candidates then span the full circle.
        search.initial = last;
    }
    bool history = false, common = false;
    if (elapsed > 1.5 && elapsed <= 6. && !kf_.ConstantVelocity()) {
        // With a continuous IMU, use the measured turn and acceleration.
        // Without it the trusted velocity is only a new search center.
        // The filter and its final held-out test still use the complete scan.
        Vec3d travel = search.initial.translation() - last.translation();
        if (uncovered_ > 0.) travel = state_point_.vel_ * elapsed;
        history = lio::HistoryView(moving, search, travel);
        if (history) {
            common = lio::CommonRange(moving, search, last.translation(), reserve);
            LOG(INFO) << "HISTORY_VIEW " << travel.norm() << " " << moving.size() << "/" << scan_undistort_->size()
                      << " common=" << common;
        }
    }
    // At long range the fixed submap must retain enough distant points
    // to estimate surface normals. Bound the memory independently of input size.
    const size_t budget = common ? 12000 : 2500;
    fixed.reserve(budget * local_history_.size());
    for (const auto &snapshot : local_history_) {
        const auto &pts = *snapshot.cloud;
        const size_t stride = std::max<size_t>(1, (pts.size() + budget - 1) / budget);
        const Mat3f R = snapshot.pose.so3().matrix().cast<float>();
        const Vec3f t = snapshot.pose.translation().cast<float>();
        for (size_t i = 0; i < pts.size(); i += stride) fixed.emplace_back(R * pts[i].getVector3fMap() + t);
    }
    // Preserve the local velocity as a weak competing mode, even after a
    // wide yaw search has been requested. The old pose stays in the pool.
    const bool motion = !kf_.ConstantVelocity() && elapsed > 0. && elapsed <= 6.;
    const auto predicted = x.GetPose() * imu_from_lidar;
    // With continuous gyro support the measured turn remains informative.
    // Bound the contribution of long double-integrated acceleration by the
    // displacement uncertainty of a coasting model.
    const bool observed = uncovered_ == 0.;
    const Vec3d coast = last.translation() + elapsed * state_point_.vel_;
    const Vec3d innovation = predicted.translation() - coast;
    const double limit = .25 + .35 * elapsed;
    Vec3d center = elapsed <= 1.5 ? Vec3d(predicted.translation()) : coast;
    if (observed) center = coast + (limit / std::max(limit, innovation.norm())) * innovation;
    const SE3 expected(observed || elapsed <= 1.5 ? predicted.so3() : last.so3(), center);
    const auto a = motion ? registration::AlignMoving(fixed, moving, search, reserve, expected, uncovered_, elapsed)
                          : registration::Align(fixed, moving, search, reserve);
    if (common) {
        LOG(INFO) << "HISTORY_CHECK " << a.broad_used << "/" << a.broad_tested << " support=" << a.broad_support;
    }
    LOG(INFO) << std::setprecision(17) << "REACQUIRE " << lidar_end_time_ << " valid=" << a.valid << " held=" << a.used
              << "/" << a.tested << " median=" << a.median << " info=" << a.information << " score=" << a.support
              << " alternative=" << a.alternative;
    if (!a.valid || (history && !lio::ConsistentHistory(a, search, elapsed, last.translation()))) return false;
    const double speed = history ? std::clamp(state_point_.vel_.norm() + 2.5, 8., 12.) : 8.;
    if ((a.pose.translation() - last.translation()).norm() > .8 + elapsed * speed) return false;
    if (uncovered_ == 0. && (search.initial.so3().inverse() * a.pose.so3()).log().norm() > search.yaw + .05)
        return false;
    if (common) {
        // Snapshot points already expressed in the world frame. This index
        // exists for one reversible filter update only, with no current rays.
        PointVector extra;
        extra.reserve(fixed.size());
        for (const auto &xyz : fixed) {
            PointType p{};
            p.getVector3fMap() = xyz;
            extra.push_back(p);
        }
        recovery_map_ = std::make_unique<IVoxType>(ivox_options_);
        recovery_map_->AddPoints(extra);
    }
    const auto solved = a.pose * imu_from_lidar.inverse();
    x.rot_ = solved.so3();
    x.pos_ = solved.translation();
    // Velocity is not a pose observation. Use a broad prior derived from the
    // last valid motion, permitting the next LiDAR updates to re-estimate it.
    if (elapsed <= 1.5) {
        x.vel_ = (x.pos_ - state_point_.pos_) / elapsed;
    } else {
        x.vel_ = (x.rot_ * state_point_.rot_.inverse()) * state_point_.vel_;
    }
    auto P = kf_.GetP();
    // Drop stale pose/velocity cross-covariances so a reacquisition cannot
    // teach the filter a fictitious gravity, accelerometer bias or extrinsic.
    const auto reset = [&](int first, double sigma) {
        P.block<3, 23>(first, 0).setZero();
        P.block<23, 3>(0, first).setZero();
        P.block<3, 3>(first, first).diagonal().setConstant(sigma * sigma);
    };
    reset(0, .15);
    reset(3, .07);
    reset(12, 2.);
    kf_.ChangeX(x);
    kf_.ChangeP(P);
    return true;
}

}  // namespace lightning
