#pragma once

#include "common/eigen_types.h"
#include <Eigen/Cholesky>

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <vector>

namespace lightning::lio {

// Estimate an effective sampling delay without using any navigation state.
// This is strictly an input timing observation. Neither the plane nor its
// normal ever becomes an attitude, position or gravity constraint.
class ScanPhase {
   public:
    struct Ray {
        double stamp;
        Vec3d point;
    };
    using Packet = std::vector<Ray>;
    static constexpr size_t kSamples = 384;
    static constexpr int kHalf = 10;
    static constexpr double kStep = .005;  // phase resolution, seconds
    using Curve = std::array<double, 2 * kHalf + 1>;
    struct Decision {
        size_t pairs = 0;
        int best = 0, first = 0, second = 0;
        double gain = 0., win = 0., strength = 0.;
        bool active = false;
        double start = 0.;
    };

    const Decision &Evidence() const { return decision_; }
    bool Active() const { return decision_.active; }

    // Map a raw sample to the LiDAR clock. Slew only past the decision
    // instant. A 1/32 derivative bound keeps all input samples ordered.
    double Time(double raw) const {
        if (!Active() || !(raw > decision_.start)) return raw;
        const double limit = (raw - decision_.start) / 32.;
        return raw - std::clamp(decision_.best * kStep, -limit, limit);
    }

    void Rate(double stamp, const Vec3d &omega) {
        if (Active()) return;
        if (!std::isfinite(stamp) || !omega.allFinite() || omega.squaredNorm() > 40. * 40.) {
            rates_.clear();
            return;
        }
        Vec3d integral = Vec3d::Zero();
        if (!rates_.empty()) {
            const double dt = stamp - rates_.back().stamp;
            if (dt > 0. && dt <= .04) {
                integral = rates_.back().integral + .5 * dt * (rates_.back().omega + omega);
            } else {
                rates_.clear();
            }
        }
        rates_.push_back({stamp, omega, integral});
        while (rates_.size() > 512 || stamp - rates_.front().stamp > 1.) rates_.pop_front();
    }

    // Packet boundaries may cut straight through a compact angular sector.
    // A bounded time window joins contiguous returns across packet boundaries.
    // Work on acquisition time only and use each completed burst at most once.
    bool Observe(double end, Packet batch) {
        if (Active() || !std::isfinite(end)) return false;
        if (batch.size() > kSamples || pending_.size() > 6 * kSamples ||
            (!pending_.empty() && pending_.front().stamp < end - .8)) {
            pending_.clear();
            left_.clear();
        }
        if (batch.size() > kSamples) return false;
        for (const auto &r : batch) {
            if (r.stamp > closed_ && r.stamp >= end - .5 && r.stamp <= end + 1.e-6)
                pending_.push_back(r);
        }
        std::stable_sort(pending_.begin(), pending_.end(),
                         [](const Ray &a, const Ray &b) { return a.stamp < b.stamp; });
        // Leave space for a late packet and right-sided gyro interpolation.
        const double ready = end - .25;
        size_t first = 0;
        while (first < pending_.size() && pending_[first].stamp <= ready) {
            size_t last = first + 1;
            while (last < pending_.size() && pending_[last].stamp - pending_[last-1].stamp <= .025) ++last;
            if (pending_[last-1].stamp > ready) break;
            closed_ = pending_[last-1].stamp;
            const size_t n = std::min(kSamples, last-first);
            if (n >= 100 && pending_[last-1].stamp - pending_[first].stamp <= .075) {
                Packet burst;
                burst.reserve(n);
                for (size_t k = 0; k < n; ++k)
                    burst.push_back(pending_[first + k*(last-first)/n]);
                if (left_.empty()) {
                    left_ = std::move(burst);
                } else {
                    Inspect(left_, burst, end);
                    left_.clear();
                    if (Active()) {
                        rates_.clear();
                        pending_.clear();
                        return true;
                    }
                }
            }
            first = last;
        }
        pending_.erase(pending_.begin(), pending_.begin()+first);
        return false;
    }

    template <class Points>
    static Packet Pick(double start, const Points &points) {
        const auto eligible = [](const auto &p) {
            const double r2 = double(p.x)*p.x + double(p.y)*p.y + double(p.z)*p.z;
            return p.z < -.2 && r2 > .75 * .75 && r2 < 3.25 * 3.25 && std::isfinite(p.timestamp);
        };
        const size_t count = std::count_if(points.begin(), points.end(), eligible);
        const size_t n = std::min(count, kSamples);
        Packet out;
        if (!n) return out;
        out.reserve(n);
        size_t i = 0;
        for (const auto &p : points) {
            if (!eligible(p)) continue;
            if (i++ == out.size() * count / n)
                out.push_back({start + p.timestamp * .001, Vec3d(p.x,p.y,p.z)});
        }
        return out;
    }

   private:
    struct Sample {
        double stamp;
        Vec3d omega, integral;
    };
    struct Beam {
        Vec3d xyz;
        size_t index;
        double stamp;
    };
    struct Sector {
        std::vector<Beam> rays;
        double pivot = 0., first = 0., last = 0.;
        size_t index = 0;
    };
    using Iter = std::deque<Sample>::const_iterator;
    Iter At(double t) const {
        return std::lower_bound(rates_.begin(), rates_.end(), t,
                                [](const Sample &a, double b) { return a.stamp < b; });
    }
    bool Part(const Packet &data, double sign, Sector &s) const {
        s.rays.reserve(data.size());
        for (const auto &ray : data) {
            if (!(ray.point.x() * sign > 0.)) continue;
            if (!ray.point.allFinite() || !std::isfinite(ray.stamp)) return false;
            if (s.rays.empty()) s.first = s.last = ray.stamp;
            s.first = std::min(s.first, ray.stamp);
            s.last = std::max(s.last, ray.stamp);
            s.pivot += ray.stamp;
            s.rays.push_back({ray.point,0,ray.stamp});
        }
        if (s.rays.size() < 100 || s.last - s.first > .075) return false;
        s.pivot /= s.rays.size();
        return true;
    }

    // All calls are within a bracket in one contiguous gyro sequence.
    Vec3d SampleAt(double t, size_t &i) const {
        while (i + 1 < rates_.size() - 1 && rates_[i+1].stamp < t) ++i;
        return rates_[i].integral + (.5 * (t - rates_[i].stamp)) * (rates_[i].omega + rates_[i+1].omega);
    }

    // Suppress non-planar clutter and weak plane fits. A separate intercept
    // absorbs arbitrary height on each side of a pair. No flat-world prior.
    bool Normal(Sector &part, double offset, Vec3d &normal, Vec3d &theta) const {
        theta = SampleAt(part.pivot + offset, part.index);
        std::array<Vec3d, kSamples> points;
        std::array<double, kSamples> errors;
        size_t n = 0;
        for (auto &p : part.rays) {
            const Vec3d delta = SampleAt(p.stamp + offset, p.index) - theta;
            if (delta.squaredNorm() > .01) return false;
            points[n++] = p.xyz + delta.cross(p.xyz);
        }
        Vec3d coeff = Vec3d::Zero();
        for (double scale : {0., .06, .023, .012}) {
            Mat3d m = Mat3d::Zero();
            Vec3d b = Vec3d::Zero();
            for (size_t j = 0; j < n; ++j) {
                const Vec3d &p = points[j];
                const Vec3d x(p.x(), p.y(), 1.);
                const double e = scale ? (p.z() - x.dot(coeff)) / scale : 0.;
                const Vec3d weighted = x * (1. / (1. + e*e));
                m.noalias() += weighted * x.transpose();
                b.noalias() += weighted * p.z();
            }
            const auto ldlt = m.ldlt();
            if (!ldlt.isPositive() || ldlt.vectorD().minCoeff() < .002 * n) return false;
            coeff = ldlt.solve(b);
        }
        if (!coeff.allFinite() || coeff.head<2>().squaredNorm() > .75 * .75) return false;
        if (offset == 0.) {
            for (size_t j = 0; j < n; ++j) {
                const auto &p = points[j];
                errors[j] = std::abs(p.z() - coeff.x()*p.x() - coeff.y()*p.y() - coeff.z());
            }
            std::nth_element(errors.begin(), errors.begin() + n/2, errors.begin() + n);
            if (errors[n/2] > .02) return false;
        }
        normal = Vec3d(-coeff.x(), -coeff.y(), 1.).normalized();
        return true;
    }

    bool Compare(Sector &a, Sector &b, Curve &out) const {
        const double time = b.pivot - a.pivot;
        if (rates_.size() < 3 || time < .065 || time > .14) return false;
        const double low = std::min(a.first,b.first) - kStep*kHalf;
        const double high = std::max(a.last,b.last) + kStep*kHalf;
        if (low <= rates_.front().stamp || high > rates_.back().stamp) return false;
        auto first = At(low) - 1;
        const auto last = At(high) + 1;
        double energy = 0.;
        for (auto i = first; i != last; ++i) energy += i->omega.head<2>().squaredNorm();
        energy /= double(last-first);
        if (energy < .04*.04 || energy > .75*.75) return false;
        for (int j = -kHalf; j <= kHalf; ++j) {
            Vec3d n,m,theta,phi;
            if (!Normal(a,j*kStep,n,theta) || !Normal(b,j*kStep,m,phi)) return false;
            const Vec3d delta = phi-theta;
            const double error = (n - SO3::exp(delta)*m).norm();
            if (!std::isfinite(error)) return false;
            out[j+kHalf] = std::min(1., error * (180. / M_PI));
        }
        return true;
    }
    void Inspect(const Packet &a, const Packet &b, double end) {
        if (!std::isfinite(end)) return;
        Curve score{};
        int count = 0;
        for (double sign : {-1.,1.}) {
            Sector x,y;
            Curve sample;
            if (!Part(a,sign,x) || !Part(b,sign,y) || !Compare(x,y,sample)) continue;
            ++count;
            for (size_t j=0; j<score.size(); ++j) score[j] += sample[j];
        }
        if (!count) return;
        for (auto &s : score) s /= count;
        if (loss_.size() == 256) loss_.pop_front();
        loss_.push_back(score);
        ++decision_.pairs;
        if (loss_.size() >= 128 && decision_.pairs % 32 == 0) Choose(end);
    }
    int Minimum(int start, int stride) const {
        Curve sum{};
        for (size_t i=start; i<loss_.size(); i+=stride)
            for (size_t j=0; j<sum.size(); ++j) sum[j] += loss_[i][j];
        return int(std::min_element(sum.begin(),sum.end())-sum.begin()) - kHalf;
    }
    // Independent interleaved minima must agree. Zero delay wins ties.
    // Improvement on either fold is measured at the other fold's optimum.
    void Choose(double end) {
        auto &d = decision_;
        d.best = Minimum(0,1);
        d.first = Minimum(0,2);
        d.second = Minimum(1,2);
        d.win = d.gain = d.strength = 0.;
        if (std::abs(d.first-d.second) > 1 || std::abs(d.best-d.first) > 1 ||
            std::abs(d.best-d.second) > 1 || std::abs(d.best) < 2 ||
            std::abs(d.best) >= kHalf - 1 || d.first * d.second <= 0) return;
        double sum = 0., sum2 = 0., wins = 0.;
        for (size_t i=0; i<loss_.size(); ++i) {
            const auto &v = loss_[i];
            const double gain = v[kHalf] - v[kHalf+(i%2 ? d.first : d.second)];
            sum += gain;
            sum2 += gain*gain;
            wins += gain > 0.;
        }
        const double n = loss_.size();
        d.gain = sum/n;
        d.win = wins/n;
        const double variance = std::max(0.,sum2/n - d.gain*d.gain);
        d.strength = d.gain / std::sqrt((variance + 1.e-10)/(n-1.));
        if (d.win >= .60 && d.gain >= .01 && d.strength >= 4.) {
            d.active = true;
            d.start = end;
        }
    }

    std::deque<Sample> rates_;
    std::deque<Curve> loss_;
    Packet left_,pending_;
    Decision decision_;
    double closed_ = -std::numeric_limits<double>::infinity();
};
}  // namespace lightning::lio
