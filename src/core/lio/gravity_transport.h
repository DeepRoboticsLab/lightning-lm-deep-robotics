#pragma once
#include <algorithm>
#include <cmath>
#include "common/nav_state.h"

namespace lightning {
// Estimate slow tilt drift between local scan registration and the initial
// gravity frame. Carry *increments* into the latter before selecting keyframes.
// No heading, speed, position or surface-normal prior is used. The local
// ESKF and its map always retain their own, internally consistent frame.
class GravityTransport {
    // A gyro-only auxiliary frame. Its heading is arbitrary. Re-anchor on
    // outages instead of extrapolating an acceleration across missing samples.
    SO3 reference_, last_basis_;
    Vec3d up_ = Vec3d::UnitZ(), fast_ = Vec3d::Zero(), slow_ = Vec3d::Zero();
    Vec3d last_raw_ = Vec3d::Zero(), position_ = Vec3d::Zero();
    Vec3d previous_velocity_ = Vec3d::Zero(), tail_ = Vec3d::Zero();
    Vec3d tilt_ = Vec3d::Zero();
    Vec3d force_ = Vec3d::Zero(), moment_ = Vec3d::Zero();
    double elapsed_ = 0., previous_dt_ = 0., last_time_ = -1.;
    bool complete_ = true;
    SO3 observed_frame_;
    double observed_ = -1., heading_ = 0.;

    // After an inertial outage, compare two body rotations over the
    // *same* time span. Never reset to an IMU world heading. The prior
    // transport and the old map are kept in their existing frames.
    double Reconcile(const NavState& local, const SO3* attitude, bool recovered) {
        if (!attitude) return 0.;
        const SO3 next = local.rot_ * attitude->inverse();
        const double dt = local.timestamp_ - observed_;
        const SO3 shift = observed_frame_ * next.inverse();
        const bool valid = observed_ >= 0. && dt >= .03 && dt <= 5.;
        observed_ = local.timestamp_;
        observed_frame_ = next;
        if (!recovered || !valid) return 0.;
        const Vec3d error = shift.log();
        if (!(error.norm() < std::min(.65, .05 + 2. * dt))) return 0.;
        const double turn = up_.dot(error);
        const SO3 next_tilt = SO3::exp(tilt_) * shift;
        const Vec3d measured = next_tilt.inverse() * up_;
        const Vec3d axis = measured.cross(up_);
        const double sine = axis.norm();
        const double angle = std::atan2(sine, measured.dot(up_));
        if (!(angle < .25 && (error - turn * up_).norm() < .12)) return 0.;
        // Move the two low-pass states into the corrected local frame,
        // so subsequent valid acceleration can continue reducing drift.
        const SO3 correction = last_basis_.inverse() * shift.inverse() * last_basis_;
        fast_ = correction * fast_;
        slow_ = correction * slow_;
        tilt_ = axis * (angle / std::max(sine, 1e-12));
        return up_.dot((next_tilt * SO3::exp(-tilt_)).log());
    }

    void Restart(const NavState& local, bool brief = false) {
        // Discard both incomplete halves of the acceleration window. For a
        // brief gap transfer the two filtered vectors to the new gyro basis.
        // Initializing them from the lagging tilt on each short dropout
        // would repeatedly erase their progress during recurring outages.
        if (brief) {
            fast_ = last_basis_ * fast_;
            slow_ = last_basis_ * slow_;
        } else {
            fast_ = slow_ = 9.81 * (SO3::exp(-tilt_) * up_);
        }
        reference_ = local.rot_;
        last_basis_ = SO3();
        previous_dt_ = 0.;
    }

   public:
    void Advance(double dt, const Vec3d& rate, const Vec3d& acc, bool gap) {
        if (last_time_ < 0.) return;
        if (!complete_ || gap || !(dt > 0. && dt <= .05) || !(elapsed_ + dt < .6) ||
            !(rate.norm() < 12.) || !(acc.norm() < 60.)) {
            complete_ = false;
            return;
        }
        const SO3 half = SO3::exp(.5 * dt * rate);
        const Vec3d impulse = dt * ((reference_ * half) * acc);
        force_ += impulse;
        moment_ += (elapsed_ + .5 * dt) * impulse;
        elapsed_ += dt;
        reference_ = (reference_ * half) * half;
    }

    void Correct(const NavState& local, const SO3* attitude = nullptr, bool recovered = false) {
        const double h = local.timestamp_ - last_time_;
        if (last_time_ < 0.) {
            if (!(local.grav_.vec_.norm() > 1.) || !local.grav_.vec_.allFinite()) return;
            up_ = -local.grav_.vec_.normalized();
            position_ = local.pos_;
            Restart(local);
            Reconcile(local, attitude, false);
        } else {
            const Vec3d step = local.pos_ - last_raw_;
            const Vec3d old = tilt_;
            if (!complete_ || !(h >= .03 && h <= .5) || std::abs(elapsed_ - h) > 1e-5) {
                Restart(local, h >= .03 && h <= .5);
            } else {
                const SO3 basis = local.rot_ * reference_.inverse();
                const Vec3d velocity = step / h;
                const Vec3d right = basis * (moment_ / h);
                if (previous_dt_ > 0.) {
                    // The difference of two mean velocities equals the
                    // integral of acceleration against a triangular window.
                    // Use the identical window on specific force. Its two
                    // halves have areas previous_dt/2 and h/2.
                    const Vec3d left = basis * force_ - right;
                    const double dt = .5 * (previous_dt_ + h);
                    const Vec3d gravity = (tail_ + left - (velocity - previous_velocity_)) / dt;
                    const double norm = gravity.norm();
                    if (norm > 6. && norm < 14.) {
                        // Filter in the gyro frame, then rotate back at the
                        // *current* time. This reduces delay during turns.
                        const double k = -std::expm1(-dt / 4.);
                        fast_ += k * (last_basis_.inverse() * gravity - fast_);
                        slow_ += k * (fast_ - slow_);
                    }
                }
                if (slow_.norm() > 7.) {
                    const Vec3d measured = basis * slow_.normalized();
                    const Vec3d axis = measured.cross(up_);
                    const double sine = axis.norm();
                    const double angle = std::atan2(sine, measured.dot(up_));
                    if (angle < .25) {
                        const Vec3d correction = axis * (angle / std::max(sine, 1e-12));
                        const Vec3d update = (-std::expm1(-h)) * (correction - tilt_);
                        tilt_ += std::min(1., .06 * h / std::max(1e-12, update.norm())) * update;
                    }
                }
                last_basis_ = basis;
                previous_velocity_ = velocity;
                previous_dt_ = h;
                tail_ = right;
            }
            const double turn = Reconcile(local, attitude, recovered);
            const Vec3d increment = SO3::exp(.5 * (old + tilt_)) * step;
            const double middle = heading_ + .5 * turn;
            position_ += middle == 0. ? increment : SO3::exp(middle * up_) * increment;
            heading_ += turn;
        }
        last_time_ = local.timestamp_;
        last_raw_ = local.pos_;
        elapsed_ = 0.;
        complete_ = true;
        force_.setZero();
        moment_.setZero();
    }

    NavState Output(NavState local) const {
        if (last_time_ < 0.) return local;
        SO3 change = SO3::exp(tilt_);
        if (heading_ != 0.) change = SO3::exp(heading_ * up_) * change;
        local.pos_ = position_ + change * (local.pos_ - last_raw_);
        local.rot_ = change * local.rot_;
        local.vel_ = change * local.vel_;
        local.grav_ = S2(-up_ * local.grav_.vec_.norm());
        return local;
    }
};
}  // namespace lightning
