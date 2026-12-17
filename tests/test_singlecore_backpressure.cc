#include <cstdlib>
#include <iostream>
#include <mutex>
#include <vector>

#include "core/lio/laser_mapping.h"
#include "utils/async_message_process.h"
#include "utils/cpu_affinity.h"

#undef CHECK
#define CHECK(cond)                                                                      \
    do {                                                                                 \
        if (!(cond)) {                                                                   \
            std::cerr << "CHECK FAILED (" << __FILE__ << ":" << __LINE__ << "): " #cond \
                      << "\n";                                                           \
            std::abort();                                                                \
        }                                                                                \
    } while (0)

using namespace lightning;

int main() {
    // 1) AvailableCpuCount() must return >= 1 and reflect taskset/sched_getaffinity
    const int cpus = AvailableCpuCount();
    CHECK(cpus >= 1);

    // 2) StrideCapCloud() must deterministically cap dense clouds without altering sparse ones
    CloudPtr dense(new PointCloudType);
    for (int i = 0; i < 6000; ++i) {
        PointType pt;
        pt.x = static_cast<float>(i);
        pt.y = static_cast<float>(i) * 0.5f;
        pt.z = 1.0f;
        dense->points.push_back(pt);
    }
    dense->width = static_cast<uint32_t>(dense->points.size());
    dense->height = 1;

    CloudPtr capped1 = LaserMapping::StrideCapCloud(dense, 2000);
    CloudPtr capped2 = LaserMapping::StrideCapCloud(dense, 2000);
    CHECK(capped1->size() == 2000);
    CHECK(capped2->size() == 2000);
    CHECK(capped1->points[0].x == 0.0f);
    CHECK(capped1->points[1999].x == capped2->points[1999].x);

    CloudPtr sparse(new PointCloudType);
    for (int i = 0; i < 500; ++i) {
        PointType pt;
        pt.x = static_cast<float>(i);
        sparse->points.push_back(pt);
    }
    CloudPtr uncapped = LaserMapping::StrideCapCloud(sparse, 2000);
    CHECK(uncapped->size() == 500);

    // 3) AsyncMessageProcess QueueSize() / QueueBytes() tracking & drain
    std::mutex gate_mtx;
    std::unique_lock<std::mutex> hold(gate_mtx);
    AsyncMessageProcess<int> q([&](const int &) {
        std::lock_guard<std::mutex> lk(gate_mtx);
    }, "sensor input");
    q.SetMaxSize(100);
    q.SetMaxBytes(1024 * 1024);
    q.Start();
    for (int i = 0; i < 50; ++i) {
        q.AddMessage(i, 1024);
    }
    // At least 49 items remain queued while item 0 is blocked on gate_mtx
    CHECK(q.QueueSize() >= 49);
    CHECK(q.QueueBytes() >= 49 * 1024);
    hold.unlock();
    q.WaitUntilIdle();
    CHECK(q.QueueSize() == 0);
    CHECK(q.QueueBytes() == 0);
    q.Quit();

    std::cout << "PASS: AvailableCpuCount=" << cpus
              << " StrideCapCloud=" << capped1->size()
              << " QueueDrain=OK\n";
    return 0;
}
