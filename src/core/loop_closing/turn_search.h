#pragma once
#include "common/keyframe.h"
#include <optional>
#include <vector>

namespace lightning::turn_search {
// A search hypothesis only. The transform is never committed to the graph.
struct Evidence {
    std::optional<SE3> proposal;
    double expected = 0.;
    double spread = 0.;
    int blocks = 0;
};
Evidence Alternative(const std::vector<Keyframe::Ptr>& frames, int a, int b,
                               double radius, double max_range);
}  // namespace lightning::turn_search
