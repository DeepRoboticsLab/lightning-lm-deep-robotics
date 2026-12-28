#pragma once
#include <pcl/registration/ndt.h>

namespace lightning {

// A nonempty target cloud can still leave the NDT grid with no searchable
// cells. In particular, PCL 1.12 can mark a grid as searchable without
// having built its centroid tree. Check the actual grid at each scale,
// including the auxiliary registration of local surfaces.
template <class Point>
class LoopNdt : public pcl::NormalDistributionsTransform<Point, Point> {
   public:
    bool SetSearchableTarget(const typename pcl::PointCloud<Point>::ConstPtr& cloud) {
        if (!cloud || cloud->empty()) return false;
        this->setInputTarget(cloud);
        const auto centres = this->target_cells_.getCentroids();
        return centres && !centres->empty();
    }
};
}  // namespace lightning
