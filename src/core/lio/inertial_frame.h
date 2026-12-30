// Dori. Integrate the accepted local displacements in an inertial frame.
// Translation in the previous body frame stays exactly observable, even on
// ramps. The up observation constrains two angular directions, never height.
#pragma once
#include <algorithm>
#include <cmath>
#include "common/nav_state.h"

namespace lightning::lio {
class InertialFrame {
   public:
    // Only an accepted pose advances the chain. Local registration keeps
    // its own coordinates and cannot consume a frame change as a new ray.
    void Advance(const NavState &local, const Vec3d &orientation) {
        if (!local.pos_.allFinite() || !std::isfinite(local.timestamp_)) return;
        if (started_ && !(local.timestamp_ > last_)) return;
        const bool have_interval = started_;
        if (!started_) {
            if (!local.grav_.vec_.allFinite() || local.grav_.vec_.norm() < 1.) return;
            down_ = local.grav_.vec_.normalized();
            started_ = true;
        }
        if (engaged_) {
            // Left endpoint of the step, preserving the relative translation.
            anchor_ += rotation_ * (local.pos_ - origin_);
        } else {
            anchor_ = local.pos_;
        }
        origin_ = local.pos_;
        if (orientation.allFinite() && orientation.norm() <= .25 && have_interval) {
            // A reset, prolonged loss or delayed observation cannot snap
            // the frame through an unbounded rotation on the next fix.
            const Vec3d target = orientation - down_.dot(orientation) * down_;
            const Vec3d delta = target - tilt_;
            const double limit = -.25 * std::expm1(-.5 * std::min(.30, local.timestamp_ - last_));
            if (delta.norm() > limit) tilt_ += (limit / delta.norm()) * delta;
            else
                tilt_ = target;
            if (tilt_.squaredNorm() > 0.) engaged_ = true;
            if (engaged_) rotation_ = SO3::exp(tilt_);
        }
        last_ = local.timestamp_;
    }
    NavState Project(const NavState &local) const {
        if (!engaged_) return local;
        NavState out = local;
        out.pos_ = anchor_ + rotation_ * (local.pos_ - origin_);
        out.rot_ = rotation_ * local.rot_;
        out.vel_ = rotation_ * local.vel_;
        // The observed vertical is defined by the original gravity datum.
        out.grav_.vec_ = local.grav_.vec_.norm() * down_;
        return out;
    }
    const Vec3d &Tilt() const { return tilt_; }

   private:
    Vec3d origin_ = Vec3d::Zero(), anchor_ = Vec3d::Zero();
    Vec3d down_ = Vec3d::Zero(), tilt_ = Vec3d::Zero();
    SO3 rotation_;
    double last_ = -1.;
    bool started_ = false, engaged_ = false;
};
}  // namespace lightning::lio
