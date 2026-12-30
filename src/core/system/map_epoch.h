// A map export owns its poses. Immutable, deskewed LiDAR points are shared.
#pragma once
#include <chrono>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>
#include "common/keyframe.h"
#include "core/loop_closing/crossing_review.h"

namespace lightning {
struct InputTiming {
    int64_t stamp = 0, received = 0, dispatched = 0;
    char topic = 0;
    static int64_t now() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }
};
struct MapEpoch {
    using Frames = std::vector<Keyframe::Ptr>;
    Frames frames;
    crossing::History history;
    std::vector<InputTiming> samples;
    std::vector<SE3> seed;
    size_t lidar = 0, imu = 0;
    int64_t drained = 0;
    bool optimized = false;
    bool complete_samples = true;
    void capture(const Frames& live, bool use_optimizer);
    void refine();
    void writeAudit(const std::string& directory, size_t sequence) const;
};
}  // namespace lightning
