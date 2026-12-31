#pragma once

#include <algorithm>
#include <thread>

#ifdef __linux__
#include <sched.h>
#endif

namespace lightning {

inline int AvailableCpuCount() {
    static const int cached = []() -> int {
#ifdef __linux__
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        if (sched_getaffinity(0, sizeof(cpuset), &cpuset) == 0) {
            int count = CPU_COUNT(&cpuset);
            if (count > 0) {
                return count;
            }
        }
#endif
        const unsigned hw = std::thread::hardware_concurrency();
        return std::max(1, static_cast<int>(hw));
    }();
    return cached;
}

}  // namespace lightning
