#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace lightning::lio {

// A direction-only observation. Transport the measured force into the new IMU
// frame before averaging. This compensates gravity rotation without knowing
// global heading, path grade or the attitude of a supporting surface.
class ForceDirection {
   public:
    using Vec = Eigen::Vector3d;
    using Matrix = Eigen::Matrix3d;

    // Only the initial, quiet segment can fix a navigation-frame vertical.
    // No restriction is placed on the attitude or altitude of later scans.
    void SetInitialFrame(double time, const Matrix &rotation) {
        if (aligned_ || failed_ || samples_ < 80 || !active_ || last_ - first_ < 1.) return;
        if (!rotation.allFinite() || !std::isfinite(time) || time < last_ || time - last_ > .04) return;
        const Vec mean = sum_acc_ / double(samples_);
        const Vec omega = sum_rate_ / double(samples_);
        if (mean.norm() < 9.4 || mean.norm() > 10.2 ||
            acc_square_ / samples_ - mean.squaredNorm() > .01 || omega.norm() > .005) {
            failed_ = true;
            return;
        }
        world_up_ = rotation * mean.normalized();
        aligned_ = true;
    }
    bool HasReference() const { return aligned_; }

    void Push(double time, const Vec &gyro, const Vec &acc, const Vec &bias) {
        if (!std::isfinite(time) || !gyro.allFinite() || !acc.allFinite() || !bias.allFinite()) {
            if (!aligned_) failed_ = true;
            Clear();
            return;
        }
        if (active_ && time <= last_) return;
        if (!aligned_ && !failed_) {
            if (!samples_) first_ = time;
            if (gyro.norm() > .035 || std::abs(acc.norm() - 9.809) > .22 ||
                (samples_ && time - last_ > .15) || time - first_ > 3.) {
                failed_ = true;
            } else {
                ++samples_;
                sum_acc_ += acc;
                sum_rate_ += gyro;
                acc_square_ += acc.squaredNorm();
            }
        }
        const Vec w = gyro - bias;
        if (active_) {
            const double dt = time - last_;
            const Vec turn = .5 * dt * (rate_ + w);
            if (dt > .15 || (dt > .04 && turn.norm() > .05)) {
                Clear();
            } else {
                const Matrix delta = Move(-turn);
                const double retain = std::exp(-dt / tau);
                // A gap cannot contribute an unmeasured force sample.
                const double add = dt > .04 ? 0. : 1. - retain;
                const Vec sample = .5 * (delta * acc_ + acc);
                sum_ = (retain * (delta * sum_) + add * sample).eval();
                mass_ = retain * mass_ + add;
                missing_ = retain * missing_ + (dt > .04 ? 1. - retain : 0.);
            }
        }
        active_ = true;
        last_ = time;
        rate_ = w;
        acc_ = acc;
    }

    bool Read(double stamp, Vec &direction, double &confidence) const {
        const double tail = stamp - last_;
        if (!active_ || !std::isfinite(tail) || tail < 0. || tail > .04 || mass_ < .35) return false;
        const double size = sum_.norm() / mass_;
        if (size < 7.5 || size > 12. || !std::isfinite(size)) return false;
        direction = Move(-tail * rate_) * sum_.normalized();
        const double deviation = (size - 9.809) / .4;
        confidence = mass_ / (1. + 6. * missing_ + deviation * deviation);
        return true;
    }

    // Vary only the two tilt directions of a right-multiplicative rotation.
    // Yaw is in the nullspace, and all translation columns remain zero.
    double Add(double stamp, const Matrix &world_R_body, const Vec &gravity,
               Eigen::MatrixXd &H, Eigen::VectorXd &residual) const {
        Vec observed;
        double confidence;
        if (!Read(stamp, observed, confidence) || !gravity.allFinite() || gravity.squaredNorm() < 1.) return -1.;
        const Vec up = aligned_ ? world_up_ : Vec(-gravity.normalized());
        const Vec predicted = world_R_body.transpose() * up;
        const Vec error = observed.cross(predicted);
        const double angle = std::atan2(error.norm(), observed.dot(predicted));
        if (!std::isfinite(angle) || angle > .25) return -1.;
        // A large number of rays on a single surface share normal errors.
        // Balance the tilt observation against their combined leverage with
        // finite bounds, leaving both yaw and translation entirely free.
        const Matrix tangent = Matrix::Identity() - predicted * predicted.transpose();
        const double energy = (H.middleCols<3>(3) * tangent).squaredNorm();
        const double scale = aligned_ ? std::clamp(.20 * energy, 144., 4096.) : 144.;
        const double weight = std::sqrt(scale * confidence / (1. + std::pow(angle / .08, 2)));
        const auto n = H.rows();
        H.conservativeResize(n + 3, Eigen::NoChange);
        H.bottomRows(3).setZero();
        H.block<3, 3>(n, 3) = weight * tangent;
        residual.conservativeResize(n + 3);
        residual.tail(3) = weight * error;
        return angle;
    }

   private:
    void Clear() {
        active_ = false;
        mass_ = missing_ = 0.;
        sum_.setZero();
    }
    static Matrix Move(const Vec &v) {
        const double angle = v.norm();
        if (angle < 1.e-12) return Matrix::Identity();
        return Eigen::AngleAxisd(angle, v / angle).toRotationMatrix();
    }
    unsigned samples_ = 0;
    bool aligned_ = false;
    bool failed_ = false;
    double first_ = 0.;
    double acc_square_ = 0.;
    Vec sum_acc_ = Vec::Zero();
    Vec sum_rate_ = Vec::Zero();
    Vec world_up_ = Vec::UnitZ();
    static constexpr double tau = 3.;
    bool active_ = false;
    double last_ = 0.;
    double mass_ = 0.;
    double missing_ = 0.;
    Vec sum_ = Vec::Zero();
    Vec rate_ = Vec::Zero();
    Vec acc_ = Vec::Zero();
};
}  // namespace lightning::lio
