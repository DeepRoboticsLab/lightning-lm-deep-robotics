#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include "common/eigen_types.h"

namespace lightning {
struct Acquisition {
    double first = std::numeric_limits<double>::infinity();
    double last = -std::numeric_limits<double>::infinity();
    void Include(double t) {
        if (std::isfinite(t) && t > 0) {
            first = std::min(first, t);
            last = std::max(last, t);
        }
    }
    bool Valid(double header, double previous) const {
        // Guard against malformed units and a single distant clock epoch.
        return std::isfinite(header) && last > first && last > previous && last - first <= 0.5 &&
               std::abs(header - first) <= 0.5;
    }
};

// Absolute-time knots. A scan can start BEFORE the previous correction.
// Carry a short history in the corrected frame, never integrate the overlap twice.
class ScanMotion {
    struct Knot {
        double time;
        SE3 pose;
        Vec3d rate;  // body angular velocity over the interval ending here
    };
    std::deque<Knot> knots_;

   public:
    void Start(double time, const SE3& pose) {
        if (!knots_.empty() && knots_.back().time != time) knots_.clear();
        if (knots_.empty()) {
            knots_.push_back({time, pose, Vec3d::Zero()});
            return;
        }
        const SE3 correction = pose * knots_.back().pose.inverse();
        for (auto& k : knots_) k.pose = correction * k.pose;
        knots_.back().pose = pose;
    }

    void Append(double time, const SE3& pose, const Vec3d& rate) {
        knots_.push_back({time, pose, rate});
        while (knots_.size() > 2 && (knots_[1].time < time - 0.5 || knots_.size() > 512)) knots_.pop_front();
    }

    // Sorted time cursor, O(points + knots). Translation matches NavState::oplus.
    template <class Cloud>
    size_t Deskew(Cloud& cloud, double begin, const SE3& body_from_lidar) const {
        const SE3 out = (knots_.back().pose * body_from_lidar).inverse();
        size_t i = 1, n = 0;
        for (auto& p : cloud.points) {
            double t = begin + p.timestamp * 0.001;
            if (!std::isfinite(t) || t < knots_.front().time - 1e-6 || t > knots_.back().time + 1e-6) continue;
            t = std::clamp(t, knots_.front().time, knots_.back().time);
            while (i + 1 < knots_.size() && t > knots_[i].time) ++i;
            const auto& a = knots_[i - 1];
            const auto& b = knots_[i];
            const double dt = t - a.time;
            const Vec3d x = body_from_lidar * Vec3d(p.x, p.y, p.z);
            const Vec3d world = a.pose * (SO3::exp(b.rate * dt) * x) +
                                (dt / (b.time - a.time)) * (b.pose.translation() - a.pose.translation());
            const Vec3d y = out * world;
            if (!y.allFinite()) continue;
            p.x = y.x();
            p.y = y.y();
            p.z = y.z();
            if (&p != &cloud.points[n]) cloud.points[n] = p;
            ++n;
        }
        const size_t discarded = cloud.points.size() - n;
        cloud.points.resize(n);
        cloud.width = n;
        cloud.height = 1;
        return discarded;
    }
};
}  // namespace lightning
