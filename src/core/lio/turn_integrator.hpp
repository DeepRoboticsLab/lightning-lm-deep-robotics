#pragma once
#include "common/gyro_interval.h"

#include <cmath>

namespace lightning::lio {

// Integrate unfiltered, measured angular rates. The short extension to a
// scan endpoint is a prediction, never an invented sample. The next
// interval starts at exactly the previous endpoint.
class TurnIntegrator {
   public:
    void Push(double time, const Vec3d &rate) {
        if (!std::isfinite(time) || !rate.allFinite() || rate.norm() > 40.) {
            Reset();
            return;
        }
        if (have_rate_) {
            const double dt = time - last_;
            if (dt > GyroInterval::interruption) interrupted_ = true;
            if (!(dt > 0.) || dt > max_gap_) {
                Reset();
                if (dt <= 0.) return;
            } else {
                path_ = path_ * SO3::exp((.5 * dt) * (rate_ + rate));
            }
        }
        have_rate_ = true;
        last_ = time;
        rate_ = rate;
    }

    GyroInterval Close(double time) {
        const double tail = time - last_;
        GyroInterval value;
        value.interrupted = interrupted_ || (have_rate_ && tail > GyroInterval::interruption);
        interrupted_ = false;
        if (!have_rate_ || !std::isfinite(time) || tail < 0. || tail > max_gap_ ||
            (have_end_ && time <= endpoint_)) {
            Reset();
            return value;
        }
        const SO3 prediction = SO3::exp(tail * rate_);
        const double dt = time - endpoint_;
        if (have_end_ && dt > 0. && dt <= 5.) {
            value.rotation = path_ * prediction;
            value.duration = dt;
        }
        // Reset the reference without discarding the measured boundary rate.
        path_ = prediction.inverse();
        endpoint_ = time;
        have_end_ = true;
        return value;
    }

    void Reset() {
        have_rate_ = false;
        have_end_ = false;
        path_ = SO3();
    }

   private:
    static constexpr double max_gap_ = .04;
    double last_ = 0., endpoint_ = 0.;
    SO3 path_;
    Vec3d rate_ = Vec3d::Zero();
    bool have_rate_ = false, have_end_ = false, interrupted_ = false;
};
}  // namespace lightning::lio
