#pragma once
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

// Fit a small inter-frame tilt using one authenticated cycle. The closure
// displacement is measured in 3D; the endpoints need not coincide or be level.
namespace lightning::cycle_axis {
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
inline M skew(const V &x) {
    M h; h << 0.,-x.z(),x.y(), x.z(),0.,-x.x(), -x.y(),x.x(),0.;
    return h;
}
inline M turn(const V &x) {
    const double n=x.norm();
    if (n<1.e-12) return M::Identity();
    return Eigen::AngleAxisd(n,x/n).toRotationMatrix();
}

class Cycle {
public:
    void Add(const V &up_body, const V &delta) {
        if (!delta.allFinite() || !up_body.allFinite() || std::abs(up_body.squaredNorm()-1.)>.001) {valid_=false;return;}
        path_+=delta.norm();
        product_.noalias()+=up_body*delta.transpose();
        ++size_;
    }
    // Sum up_i^T exp(angle) d_i - up_first^T exp(angle) d_loop.
    // The velocity directions are observed locally by lidar. Their frame is
    // related to the transported inertial vertical by one common small rotation.
    double Height(const M &q, const V &first, const V &measurement) const {
        return product_.cwiseProduct(q).sum()-first.dot(q*measurement);
    }
    bool Estimate(const V &first, const V &last,const M &relative,const V &measurement,V &out) const {
        out.setZero();
        if (!valid_ || size_<25 || path_<60. || !std::isfinite(path_) || !first.allFinite() || !last.allFinite() ||
            std::abs(first.norm()-1.)>1.e-4 || std::abs(last.norm()-1.)>1.e-4 ||
            !measurement.allFinite() || !relative.allFinite() || relative.determinant()<.9999 ||
            (relative.transpose()*relative-M::Identity()).norm()>1.e-5) return false;
        const double sigma=.15+.001*path_;
        const double z=Height(M::Identity(),first,measurement);
        if (std::abs(z)<3.*sigma) return false;
        const V base=last-relative.transpose()*first;
        const double degree=std::acos(-1.)/180.;
        // Observe only roll and pitch, accounting for the norm of the actual
        // distance Jacobian. Unexcited directions retain their zero prior.
        Eigen::Matrix<double,4,2> J;
        for (int i=0;i<2;++i) J(0,i)=Height(skew(V::Unit(i)),first,measurement)/sigma;
        if (J.row(0).norm()*degree<2.) return false;
        J.bottomRows<3>()=(skew(last)-relative.transpose()*skew(first)).leftCols<2>()/(.6*degree);
        Eigen::Vector4d res;
        res<<z/sigma,base/(.6*degree);
        Eigen::Matrix2d H=J.transpose()*J;
        H.diagonal().array()+=1./(degree*degree);
        const Eigen::Vector2d step=H.ldlt().solve(-J.transpose()*res);
        if (!step.allFinite() || step.norm()>2.*degree) return false;
        const V delta(step.x(),step.y(),0.);
        const M q=turn(delta);
        const V remaining=q.transpose()*last-relative.transpose()*q.transpose()*first;
        if (std::abs(Height(q,first,measurement))>std::min(sigma,.25*std::abs(z)) ||
            remaining.norm()>std::min(1.5*degree,base.norm()+.3*degree)) return false;
        out=delta;
        return true;
    }
private:
    bool valid_=true;
    unsigned size_=0;
    M product_=M::Zero();
    double path_=0.;
};
} // namespace lightning::cycle_axis
