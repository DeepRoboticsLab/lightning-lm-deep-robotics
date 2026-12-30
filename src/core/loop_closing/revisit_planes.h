#pragma once

#include "common/keyframe.h"
#include <vector>

namespace lightning::revisit {

// A surface patch may constrain only a subspace of relative pose.
struct Link {
    int past, current;
    SE3 observed;
    Mat6d information;
};

// Search strictly between two already verified loop pairs. No map-to-map
// association found here can open a new loop or affect place recognition.
std::vector<Link> Measure(const std::vector<Keyframe::Ptr>& frames, const std::vector<SE3>& pose,
                          int a, int b, int c, int d, const Mat6d& loop_information);

}  // namespace lightning::revisit
