#pragma once
#include <cmath>
#include "common/imu.h"

namespace lightning {
// Never impose an absolute heading. Qualify relative attitude changes
// against native gyro increments before using one across an IMU outage.
class GapRotation {
    int good_ = 0;
    double checked_ = -1.;
    double motion_ = 0;
    double qualified_at_ = -1.;

    // An isolated sample may be flanked by two long gaps. Corroborate
    // the far side with a fresh native-rate gyro increment that is already
    // present in this synchronized group. No look-ahead into the next scan.
    static bool Corroborated(const IMU& b, const IMU* c, const Vec3d& bias) {
        if (!c) return false;
        const double dt = c->timestamp - b.timestamp;
        if (!(dt >= 0.001 && dt <= 0.02) || !c->attitude.coeffs().allFinite() ||
            std::abs(c->attitude.squaredNorm() - 1) > 0.02) return false;
        const Vec3d observed = SO3(b.attitude.normalized().conjugate() * c->attitude.normalized()).log();
        const Vec3d expected = (0.5 * (b.angular_velocity + c->angular_velocity) - bias) * dt;
        return observed.norm() > 1e-8 && (observed - expected).norm() < 0.004;
    }

   public:
    bool Recent(double t) const {
        return qualified_at_ >= 0. && t >= qualified_at_ && t - qualified_at_ < 8.;
    }

    bool Confirmed(double t) const { return good_ > 0 && checked_ == t && Recent(t); }

    bool Observe(const IMU& a, const IMU& b, const Vec3d& bias, Vec3d& gyro,
                 const IMU* next = nullptr) {
        const double dt = b.timestamp - a.timestamp;
        // Burst losses can leave only a few valid samples between gaps.
        // Require a recent full check plus fresh corroboration from this
        // short segment. Never carry trust over two isolated endpoints.
        const bool recent = Recent(a.timestamp);
        if (!std::isfinite(dt) || dt <= 0 || dt > 5.0 || std::abs(a.attitude.squaredNorm() - 1) > 0.02 ||
            std::abs(b.attitude.squaredNorm() - 1) > 0.02 || !a.attitude.coeffs().allFinite() ||
            !b.attitude.coeffs().allFinite()) {
            *this = {};
            return false;
        }
        const Vec3d delta = SO3(a.attitude.normalized().conjugate() * b.attitude.normalized()).log();
        const Vec3d expected = (gyro - bias) * dt;
        if (dt <= 0.05) {
            if ((delta - expected).norm() > 0.004 || (delta.norm() < 1e-8 && expected.norm() > 0.001)) {
                *this = {};
            } else {
                checked_ = b.timestamp;
                if (good_ < 1000) ++good_;
                // Keep recent qualification across brief stationary intervals.
                motion_ = std::exp(-dt / 2.5) * motion_ + delta.norm();
                if (good_ >= 16 && motion_ > 0.01) qualified_at_ = b.timestamp;
            }
            return false;
        }
        if (delta.norm() > 6.0 * dt || (delta - expected).norm() > 2.0 * dt + 0.03) {
            *this = {};
            return false;
        }
        const bool trusted = recent && (good_ >= 1 ||
                                       (b.timestamp - qualified_at_ < 8. && Corroborated(b, next, bias)));
        if (!trusted || delta.norm() < 1e-7) {
            // An isolated reception cannot qualify the next one. Keep the
            // expiry of the last fully checked segment. A later, independent
            // native-rate increment may corroborate it again before expiry.
            good_ = 0;
            motion_ = 0;
            return false;
        }
        // A burst is not evidence for the next one. Require new samples
        // before using the same source to bridge another interval.
        good_ = 0;
        motion_ = 0;
        gyro = delta / dt + bias;
        return true;
    }
};
}  // namespace lightning
