#pragma once

#include "core/types/edge_se3.h"

namespace lightning::structure {
// Same measurement, residual and information as EdgeSE3. VertexSE3 adds
// translations in the world frame and right-multiplies local rotations.
// Avoid per-coordinate vertex copies and finite differences at map scale.
class RelativeEdge : public miao::EdgeSE3 {
   public:
    void LinearizeOplus() override {
        const auto& a = static_cast<const miao::VertexSE3*>(vertices_[0])->Estimate();
        const auto& b = static_cast<const miao::VertexSE3*>(vertices_[1])->Estimate();
        const SE3 relative = a.inverse() * b;
        const Quatd q = (measurement_.so3().inverse() * relative.so3()).unit_quaternion();
        const Mat3d m = measurement_.so3().matrix().transpose();
        const Mat3d translation = m * a.so3().matrix().transpose();
        const Mat3d scalar = q.w() * Mat3d::Identity();
        const Mat3d cross = SO3::hat(q.vec());

        jacobian_oplus_xi_.setZero();
        jacobian_oplus_xj_.setZero();
        jacobian_oplus_xi_.topLeftCorner<3, 3>() = -translation;
        jacobian_oplus_xj_.topLeftCorner<3, 3>() = translation;
        jacobian_oplus_xi_.topRightCorner<3, 3>() = m * SO3::hat(relative.translation());
        // The residual is the signed vector of the error quaternion.
        // Left and right perturbations give opposite cross-product signs.
        jacobian_oplus_xi_.bottomRightCorner<3, 3>() = -.5 * (scalar - cross) * m;
        jacobian_oplus_xj_.bottomRightCorner<3, 3>() = .5 * (scalar + cross);
    }
};
}  // namespace lightning::structure
