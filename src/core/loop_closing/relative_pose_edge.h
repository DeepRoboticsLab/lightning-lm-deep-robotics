#pragma once

#include "core/types/edge_se3.h"

namespace lightning {

// Miao's generic SE3 edge uses the vector part of a quaternion for g2o
// compatibility. Here the noise model is in radians, including large residuals.
// VertexSE3 adds translation in the world and a rotation on the right.
class RelativePoseEdge : public miao::EdgeSE3 {
   public:
    void ComputeError() override {
        const auto &a = static_cast<miao::VertexSE3 *>(vertices_[0])->Estimate();
        const auto &b = static_cast<miao::VertexSE3 *>(vertices_[1])->Estimate();
        const SE3 delta = measurement_.inverse() * (a.inverse() * b);
        error_.head<3>() = delta.translation();
        error_.tail<3>() = delta.so3().log();
    }

    void LinearizeOplus() override {
        const auto &a = static_cast<miao::VertexSE3 *>(vertices_[0])->Estimate();
        const auto &b = static_cast<miao::VertexSE3 *>(vertices_[1])->Estimate();
        const Mat3d Z = measurement_.so3().inverse().matrix();
        const Mat3d R = a.so3().inverse().matrix();
        const Vec3d r = error_.tail<3>();
        const Mat3d W = SO3::hat(r);
        const double angle = r.norm();
        const double k = angle < 1e-4 ? 1. / 12. : (1 - .5 * angle / std::tan(.5 * angle)) / (angle * angle);
        const Mat3d sym = Mat3d::Identity() + k * W * W;
        jacobian_oplus_xi_.setZero();
        jacobian_oplus_xj_.setZero();
        jacobian_oplus_xj_.topLeftCorner<3, 3>() = Z * R;
        jacobian_oplus_xi_.topLeftCorner<3, 3>() = -Z * R;
        jacobian_oplus_xi_.topRightCorner<3, 3>() = Z * SO3::hat(R * (b.translation() - a.translation()));
        jacobian_oplus_xi_.bottomRightCorner<3, 3>() = -(sym - .5 * W) * Z;
        jacobian_oplus_xj_.bottomRightCorner<3, 3>() = sym + .5 * W;
    }
};

}  // namespace lightning
