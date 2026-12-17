#pragma once

#include <algorithm>
#include <thread>

#ifdef __linux__
#include <sched.h>
#include <sys/resource.h>
#endif

namespace lightning {

inline int AvailableCpuCount() {
    static const int cached_count = []() -> int {
#ifdef __linux__
        cpu_set_t mask;
        CPU_ZERO(&mask);
        if (sched_getaffinity(0, sizeof(mask), &mask) == 0) {
            const int count = CPU_COUNT(&mask);
            if (count > 0) {
                return count;
            }
        }
#endif
        const unsigned int hw = std::thread::hardware_concurrency();
        return static_cast<int>(std::max(1u, hw));
    }();
    return cached_count;
}

inline void LowerCurrentThreadPriority() {
#ifdef __linux__
    setpriority(PRIO_PROCESS, 0, 10);
#endif
}

}  // namespace lightning
