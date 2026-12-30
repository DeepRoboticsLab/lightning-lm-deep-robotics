#pragma once

#include <algorithm>
#include <cmath>
#include <utility>

#include "common/eigen_types.h"
#include "common/point_def.h"

namespace lightning::lio {

// In high-rate non-repetitive scans the two halves of the observation may
// see very different surfaces. Keep at most the immediately preceding,
// uncorrected fragment. Never predict or update the filter a second time.
class ScanFragment {
   public:
    void Reset() { cloud_.reset(); }

    void Stage(const CloudPtr &cloud, const SE3 &pose, double begin, double end) {
        Reset();
        if (!cloud || cloud->empty() || !(end > begin && end - begin <= .075)) return;
        cloud_ = cloud;
        pose_ = pose;
        begin_ = begin;
        end_ = end;
    }

    bool Join(CloudPtr &current, const SE3 &pose, double begin, double end) {
        auto previous = std::move(cloud_);
        if (!previous || !current || current->empty() || previous == current ||
            !(end > end_ && begin > begin_ && end > begin && end - begin_ <= .125 &&
              std::abs(begin - end_) <= .005)) return false;

        const SE3 relative = pose.inverse() * pose_;
        const Mat3f R = relative.so3().matrix().cast<float>();
        const Vec3f t = relative.translation().cast<float>();
        if (!R.allFinite() || !t.allFinite()) return false;

        CloudPtr merged(new PointCloudType);
        merged->header = current->header;
        merged->reserve(previous->size() + current->size());
        // Both inputs are already deskewed to their own sensor end pose.
        // Express their offsets relative to the unchanged current header.
        const double shift_ms = (begin_ - begin) * 1.e3;
        for (auto p : previous->points) {
            p.getVector3fMap() = (R * p.getVector3fMap() + t).eval();
            p.timestamp += shift_ms;
            merged->push_back(p);
        }
        merged->points.insert(merged->points.end(), current->points.begin(), current->points.end());
        merged->width = merged->size();
        merged->height = 1;
        // Individual line firings can overlap the next packet boundary.
        std::inplace_merge(merged->points.begin(), merged->points.begin() + previous->size(), merged->points.end(),
                           [](const auto &a, const auto &b) { return a.timestamp < b.timestamp; });
        current = std::move(merged);
        return true;
    }

   private:
    CloudPtr cloud_;
    SE3 pose_;
    double begin_ = 0, end_ = 0;
};

}  // namespace lightning::lio
