// Dori. Relative tilt from observed specific-force fragments and velocity differences.
// Only observations received by the current fix can enter a block.
#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include "common/gyro_interval.h"

namespace lightning::lio {
class FragmentGravity {
    using V = Eigen::Vector3d;
    using Q = Eigen::Quaterniond;
    struct Sample {
        double time;
        V force;
    };
    struct Moment {
        V integral = V::Zero(), feedback = V::Zero();
        double seconds = 0.;
    };
    struct Block {
        V residual = V::Zero();
        double weight = 0., midpoint = 0.;
    };
    struct Fix {
        double t = 0.;
        V velocity = V::Zero(), feedback = V::Zero();
        Q rotation = Q::Identity();
        std::uint64_t group = 0;
        Moment observed;
        Block block;
    };
    std::deque<Sample> samples_;
    std::deque<Fix> fixes_;
    std::uint64_t group_ = 0;
    V up_ = V::Zero(), state_ = V::Zero();
    double last_ = -std::numeric_limits<double>::infinity();
    double gap_ = -std::numeric_limits<double>::infinity();
    int width_;
    static constexpr double maximum_interval = .30;
    static constexpr double period = 2.;
    static constexpr int count = 6;
    static V plane(const V &v, const V &u) { return v - v.dot(u) * u; }
    static V align(const V &a, const V &b) {
        V u = a.normalized(), cross = u.cross(b);
        const double n = cross.norm();
        if (n <= 1.e-12) return V::Zero();
        return cross * (std::atan2(n, u.dot(b)) / n);
    }
    Moment integrate(const Fix &a, const Fix &b) const {
        Moment out;
        const double duration = b.t - a.t;
        if (!(duration > 0. && duration <= maximum_interval)) return out;
        for (std::size_t i = 1; i < samples_.size(); ++i) {
            const auto &l = samples_[i - 1], &r = samples_[i];
            if (l.time < a.t || r.time > b.t) continue;
            const double dt = r.time - l.time;
            if (!(dt > 0. && dt <= .015)) continue;
            const double fraction = ((l.time - a.t) + .5 * dt) / duration;
            out.integral += dt * (a.rotation.slerp(fraction, b.rotation) * (.5 * (l.force + r.force)));
            out.feedback += dt * ((1. - fraction) * a.feedback + fraction * b.feedback);
            out.seconds += dt;
        }
        return out;
    }
    Block observation() const {
        Block block;
        const int end = int(fixes_.size()) - 1, begin = end - width_;
        if (begin < 0 || fixes_[begin].group != fixes_[end].group) return block;
        Moment sum;
        for (int j = begin + 1; j <= end; ++j) {
            const auto &q = fixes_[j].observed;
            sum.integral += q.integral;
            sum.feedback += q.feedback;
            sum.seconds += q.seconds;
        }
        if (sum.seconds < .02) return block;
        const auto &a = fixes_[begin], &b = fixes_[end];
        const V mean = sum.integral / sum.seconds - (b.velocity - a.velocity) / (b.t - a.t);
        const double size = mean.norm();
        if (!(size > 5.5 && size < 14.5 && mean.dot(up_) > 0.)) return block;
        const V residual = align(mean, up_);
        if (!(residual.norm() < .25)) return block;
        // Bring historical observations to a common cumulative angular reference.
        // Average only feedback transported at actual accelerometer timestamps.
        block.residual = residual + plane(sum.feedback / sum.seconds, up_);
        block.midpoint = a.t + .5 * (b.t - a.t);
        const double deviation = (size - 9.81) / 1.15;
        block.weight = std::min(.20, sum.seconds) / (1. + deviation * deviation);
        return block;
    }

   public:
    struct Info {
        V target = V::Zero(), estimate = V::Zero();
        int support = 0;
        bool active = false, fresh = false, duplicate = false;
        double noise = 0., age = 0., influence = 0.;
    };
    explicit FragmentGravity(int hz = 5) : width_(hz >= 3 && hz <= 20 ? 2 * hz : 0) {}
    // The next IMU measurement may still be in the future. Count the
    // observed missing tail only through this scan's acquisition end.
    bool Interrupted(double t) const {
        return std::isfinite(last_) &&
               (t - last_ > GyroInterval::interruption || (gap_ <= t && t - gap_ <= count * period));
    }
    const V &up() const { return up_; }
    const V &estimate() const { return state_; }
    std::size_t history_size() const { return fixes_.size(); }
    std::size_t pending() const { return samples_.size(); }
    void push(double t, const V &f) {
        if (!width_ || !std::isfinite(t) || !f.allFinite() || t <= last_) return;
        if (std::isfinite(last_) && t - last_ > GyroInterval::interruption) gap_ = t;
        last_ = t;
        if (samples_.size() >= 1024) samples_.pop_front();
        samples_.push_back({t, f});
    }
    V predict(double t) const {
        if (fixes_.empty()) return V::Zero();
        const double dt = t - fixes_.back().t;
        if (!(dt > 0. && dt <= maximum_interval)) return V::Zero();
        return state_;
    }
    Info commit(double t, const V &velocity, Q rot, const V &g, const V &feedback = V::Zero()) {
        Info report;
        if (!width_ || !std::isfinite(t) || !velocity.allFinite() || !rot.coeffs().allFinite() ||
            !(rot.squaredNorm() > .5) || !g.allFinite() || !(g.norm() > 1.) || !feedback.allFinite() ||
            (!fixes_.empty() && t <= fixes_.back().t))
            return report;
        if (fixes_.empty()) up_ = -g.normalized();
        const double dt = fixes_.empty() ? 0. : t - fixes_.back().t;
        if (dt > maximum_interval) ++group_;
        if (dt > period) {
            state_.setZero();
            fixes_.clear();
        }
        Fix x;
        x.t = t;
        x.velocity = velocity;
        x.rotation = rot.normalized();
        x.feedback = feedback;
        x.group = group_;
        if (!fixes_.empty()) x.observed = integrate(fixes_.back(), x);
        while (!samples_.empty() && samples_.front().time < t) samples_.pop_front();
        fixes_.push_back(x);
        while (int(fixes_.size()) > width_ * count + 1) fixes_.pop_front();
        fixes_.back().block = observation();
        report.active = gap_ <= t && t - gap_ <= count * period;
        if (!report.active) state_ *= std::exp(-dt / period);
        report.estimate = state_;
        if (!report.active || dt > maximum_interval || !(dt > 0.)) return report;
        std::array<const Block *, count> selected{};
        double mass = 0.;
        for (int j = int(fixes_.size()) - 1; j >= width_; j -= width_) {
            const auto &f = fixes_[j];
            if (t - f.t > (count - 1) * period + .05 || f.block.weight <= 0.) continue;
            selected[report.support++] = &f.block;
            mass += f.block.weight;
        }
        if (report.support < 3) return report;
        double rho = 0.;
        V mean = V::Zero();
        for (int j = 0; j < report.support; ++j) {
            const auto &q = *selected[j];
            const double w = q.weight / mass;
            mean += w * q.residual;
            report.age += w * (t - q.midpoint);
            rho += w * w;
        }
        double scatter = 0.;
        for (int j = 0; j < report.support; ++j) {
            const auto &q = *selected[j];
            const double w = q.weight / mass;
            scatter += w * (mean - q.residual).squaredNorm();
            const V one = (mean - w * q.residual) / std::max(1.e-12, 1. - w);
            report.influence = std::max(report.influence, (mean - one).norm());
        }
        // A single high-leverage block cannot account for the whole correction.
        report.noise = std::sqrt(scatter * rho / std::max(1.e-12, 1. - rho));
        const double size = mean.norm();
        const double radius = std::max(report.noise, report.influence);
        if (size > std::max(1.e-12, radius)) report.target = (1. - radius / size) * mean;
        report.fresh = true;
        state_ += (-std::expm1(-dt / std::max(period, report.age))) * (report.target - state_);
        report.estimate = state_;
        return report;
    }
};
}  // namespace lightning::lio
