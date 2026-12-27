#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <pcl/kdtree/kdtree_flann.h>
#include "common/nav_state.h"
#include "common/point_def.h"

namespace lightning {
// Very short LiDAR-only intervals. Compare raw sweeps at the same acquisition
// phase before deskewing. Use the result only to initialize the missing turn.
// This is not an extra ESKF observation. The normal scan update still follows.
class SweepRotation {
    CloudPtr last_, current_;
    double last_time_ = -1., time_ = -1.;
    SO3 initial_;
    Vec3d motion_ = Vec3d::Zero();

   public:
    void Push(const PointCloudType& scan, double start, double end, const NavState& state) {
        last_.swap(current_);
        last_time_ = time_;
        time_ = end;
        initial_ = state.rot_;
        motion_ = (end - last_time_) * (initial_.inverse() * state.vel_);
        if (!current_) current_.reset(new PointCloudType);
        current_->clear();
        const size_t n = std::min<size_t>(6500, scan.size());
        if (!n) return;
        current_->reserve(n);
        for (size_t i = 0; i < n; ++i) {
            const auto& input = scan.at(i * scan.size() / n);
            const double age = end - start - .001 * input.timestamp;
            if (!(age >= -1.e-6 && age < .106)) continue;
            const Vec3d v = state.offset_R_lidar_ * input.getVector3fMap().cast<double>() + state.offset_t_lidar_;
            if (!(v.squaredNorm() > 1.69 && v.squaredNorm() < 35. * 35.)) continue;
            PointType p;
            p.getVector3fMap() = v.cast<float>();
            p.data[3] = 1.f;
            p.intensity = 0.f;
            p.timestamp = 0.;
            current_->push_back(p);
        }
    }

    bool Estimate(const NavState& state, double dt, Vec3d& gyro) const {
        const double period = time_ - last_time_;
        if (!last_ || !current_ || last_->size() < 420 || current_->size() < 420 ||
            !(period >= .06 && period <= .16) || !(dt > .05 && dt <= period + 1.e-5) ||
            !motion_.allFinite() || motion_.norm() > 1.) return false;
        const SO3 consumed = initial_.inverse() * state.rot_;
        const SO3 prior = consumed * SO3::exp((gyro - state.bg_) * dt);
        pcl::KdTreeFLANN<PointType> tree;
        tree.setInputCloud(last_);
        struct Plane {
            int state = 0;
            Vec3f centre = Vec3f::Zero(), normal = Vec3f::Zero();
        };
        std::vector<Plane> cache(last_->size());
        std::vector<int> ids(10), closest(1);
        std::vector<float> radii(10), radius(1);
        auto get = [&](int k) -> const Plane& {
            Plane& f = cache[k];
            if (f.state) return f;
            f.state = -1;
            const auto& p = last_->at(k);
            if (tree.nearestKSearch(p, 10, ids, radii) != 10 || radii[9] > 1.44f) return f;
            for (int i : ids) f.centre += last_->at(i).getVector3fMap();
            f.centre *= .1f;
            Mat3f a = Mat3f::Zero();
            for (int i : ids) {
                const Vec3f d = last_->at(i).getVector3fMap() - f.centre;
                a.noalias() += d * d.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Mat3f> eig;
            eig.computeDirect(a);
            if (eig.info() != Eigen::Success) return f;
            const Vec3f e = eig.eigenvalues();
            if (!(e[1] > .004f && e[1] > .02f * e[2] && e[0] < .12f * e[1])) return f;
            f.normal = eig.eigenvectors().col(0);
            f.state = 1;
            return f;
        };
        struct Fit {
            SO3 q;
            Vec3d p;
            double score = 0.;
        };
        const size_t n = std::min<size_t>(current_->size() / 2, 512);
        auto system = [&](Fit& fit, int step) {
            Mat6d h = Mat6d::Zero();
            Vec6d b = Vec6d::Zero();
            const bool verify = step < 0;
            const double cut = verify ? .09 : std::max(.055, .26 - step * .042);
            const double radius2 = verify ? .36 : std::max(.25, 1.1 - .17 * step);
            double seen = 0.;
            for (size_t j = 0; j < n; ++j) {
                const auto& point = current_->at((2 * j + size_t(verify)) * current_->size() / (2 * n));
                const Vec3d x = fit.q * point.getVector3fMap().cast<double>();
                const Vec3d y = x + fit.p;
                PointType p;
                p.getVector3fMap() = y.cast<float>();
                if (tree.nearestKSearch(p, 1, closest, radius) != 1 || radius[0] >= radius2) continue;
                const auto& f = get(closest[0]);
                if (f.state != 1) continue;
                const Vec3d normal = f.normal.cast<double>();
                const double e = normal.dot(f.centre.cast<double>() - y);
                const double w = 1. / (1. + std::pow(e / cut, 2));
                Vec6d jac;
                jac << normal, x.cross(normal);
                h.noalias() += w * jac * jac.transpose();
                b.noalias() += w * jac * e;
                seen += verify ? w * (1. - radius[0] / radius2) : w;
            }
            if (seen < 50.) return false;
            if (verify) {
                const Mat3d m = h.topLeftCorner<3,3>() / n;
                Eigen::SelfAdjointEigenSolver<Mat3d> e(m, Eigen::EigenvaluesOnly);
                if (e.info() != Eigen::Success || e.eigenvalues()[0] < .004) return false;
                fit.score = seen / n;
                return true;
            }
            h.diagonal().head<3>().array() += 1.;
            h.diagonal().tail<3>().array() += 8.;
            const Vec6d dx = h.ldlt().solve(b);
            if (!dx.allFinite() || dx.head<3>().norm() > .45 || dx.tail<3>().norm() > .2) return false;
            fit.q = SO3::exp(dx.tail<3>()) * fit.q;
            fit.p += dx.head<3>();
            return dx.squaredNorm() > 1.e-7;
        };
        Fit old{prior, motion_};
        system(old, -1);
        Fit best = old;
        for (int seed = 0; seed < 2; ++seed) {
            if (seed && (prior.inverse() * consumed).log().norm() < .035) break;
            Fit fit{seed ? prior : consumed, motion_};
            for (int it = 0; it < 8 && system(fit, it); ++it) {}
            if ((fit.p - motion_).norm() > .40 || !system(fit, -1)) continue;
            if (fit.score > best.score) best = fit;
        }
        if (best.score < .20 || best.score < old.score + .024) return false;
        const Vec3d turn = (consumed.inverse() * best.q).log();
        if (!turn.allFinite() || turn.norm() > dt * 5.) return false;
        gyro = turn / dt + state.bg_;
        return true;
    }
};
}  // namespace lightning
