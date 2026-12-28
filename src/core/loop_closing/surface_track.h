#pragma once

#include <cstddef>
#include <memory>
#include <vector>
#include "common/eigen_types.h"
#include "common/point_def.h"
#include "common/loop_candidate.h"

namespace lightning::structure {

// Estimate small relative corrections to an already verified pose graph.
// Never supply a new loop candidate, create evidence on an unvisited
// trajectory, or reuse these corrections as odometry or a loop seed.
class SurfaceTrack {
   public:
    struct Statistics {
        size_t attempted = 0, pairs = 0, observations = 0, vertices = 0;
        double before = 0., after = 0., max_translation = 0., max_angle = 0.;
    };

    SurfaceTrack();
    ~SurfaceTrack();
    void Append(const CloudPtr& cloud);
    // `graph` is the unmodified primary estimate. If it moved, relinearize
    // the measured contacts. A current scan can extend a recent revisit.
    bool Update(const std::vector<SE3>& graph, const std::vector<LoopCandidate>& accepted,
                size_t separation, bool moved, bool congested, std::vector<SE3>& poses, Statistics& stats);

   private:
    struct Data;
    std::unique_ptr<Data> data_;
};
}  // namespace lightning::structure
