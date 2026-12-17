#pragma once

#include <sched.h>
#include <algorithm>

namespace lightning {

// Use the process affinity mask, including taskset/cpuset limits on robots.
inline int MappingThreads() {
    cpu_set_t allowed;
    if (sched_getaffinity(0, sizeof(allowed), &allowed) != 0) return 1;
    return std::clamp(CPU_COUNT(&allowed), 1, 4);
}

}  // namespace lightning
