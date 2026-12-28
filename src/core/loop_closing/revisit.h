#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <thread>
#include <vector>

namespace lightning {
struct Revisit {
    size_t id;
    double distance;
};

// Keep nearby representatives of distinct historical passes. Do not spend
// the full budget on the first part of a long trajectory inside the radius.
inline std::vector<Revisit> SelectRevisits(std::vector<Revisit> pool, size_t separation) {
    std::vector<Revisit> result;
    for (int pass = 0; pass < 2; ++pass) {
        Revisit best{0, 0};
        bool found = false;
        for (const auto& item : pool) {
            if (!std::isfinite(item.distance)) continue;
            if (pass && std::max(item.id, result.front().id) - std::min(item.id, result.front().id) <= separation)
                continue;
            if (!found || item.distance < best.distance) {
                found = true;
                best = item;
            }
        }
        if (!found) break;
        result.push_back(best);
    }
    return result;
}

// Yield only the loop worker. Resume the SAME candidate at the SAME level,
// even if no further keyframe arrives. Bound starvation under sustained load.
template <class Busy>
inline int YieldToSensors(const Busy& busy) {
    int waits = 0;
    while (waits < 20 && busy()) {
        ++waits;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return waits;
}
}  // namespace lightning
