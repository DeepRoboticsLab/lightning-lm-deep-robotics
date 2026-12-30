#pragma once

#include "common/nav_state.h"

namespace lightning::loc {

// NDT observes map_T_lidar. The IMU prediction is re-anchored after every
// scan, so differencing two posteriors also integrates the scan innovation.
class LidarPropagation {
   public:
    static NavState Sensor(const NavState& x) {
        NavState sensor = x;
        sensor.SetPose(x.GetPose() * SE3(x.offset_R_lidar_, x.offset_t_lidar_));
        sensor.offset_R_lidar_ = SO3();
        sensor.offset_t_lidar_.setZero();
        return sensor;
    }

    NavState Anchor(const NavState& state) {
        last_ = Sensor(state);
        return last_;
    }

    NavState Advance(const NavState& before, const NavState& predicted, const NavState& posterior) {
        // Use an increment only across an actual, uninterrupted prediction.
        // Both endpoints must be on the same side of the scan update.
        if (!before.pose_is_ok_ || !predicted.pose_is_ok_ || before.timestamp_ != last_.timestamp_ ||
            predicted.timestamp_ != posterior.timestamp_ || predicted.timestamp_ <= before.timestamp_) {
            return Anchor(posterior);
        }
        const SE3 body = before.GetPose().inverse() * predicted.GetPose();
        const SE3 extrinsic(before.offset_R_lidar_, before.offset_t_lidar_);
        const SE3 next = last_.GetPose() * (extrinsic.inverse() * body * extrinsic);
        const double dt = predicted.timestamp_ - before.timestamp_;
        const Vec3d velocity = (next.translation() - last_.pos_) / dt;
        last_ = Sensor(posterior);
        last_.SetPose(next);
        last_.SetVel(velocity);
        return last_;
    }

   private:
    NavState last_;
};

}  // namespace lightning::loc
