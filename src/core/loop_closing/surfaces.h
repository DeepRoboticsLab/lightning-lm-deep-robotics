#pragma once

#include <array>
#include <algorithm>
#include <cmath>
#include <set>
#include <unordered_map>
#include <vector>
#include <Eigen/Eigenvalues>
#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "core/graph/base_binary_edge.h"
#include "core/types/vertex_se3.h"

namespace lightning::structure {
constexpr double rad = M_PI / 180.;
struct Sample {
    size_t id;
    double bearing, weight;
    Vec3d local;
};

// A relative observation of the projected directions of two planar patches.
// Either sign of a plane normal represents the same plane. No world heading
// or angle between distinct families of surfaces is prescribed.
class BearingEdge : public miao::BaseBinaryEdge<1, double, miao::VertexSE3, miao::VertexSE3> {
   public:
    BearingEdge(const Vec3d& a, const Vec3d& b, const Vec3d& axis) : normals_{a, b}, axis_(axis) {}
    void ComputeError() override {
        const Vec3d a = World(0), b = World(1);
        const double x = a.dot(b) - a.dot(axis_) * b.dot(axis_);
        const double y = axis_.dot(a.cross(b));
        error_[0] = std::hypot(x, y) > 1e-4 ? std::remainder(std::atan2(y, x), M_PI) : 0.;
    }
    void LinearizeOplus() override {
        jacobian_oplus_xi_.setZero();
        jacobian_oplus_xj_.setZero();
        jacobian_oplus_xi_.rightCols<3>() = -Derivative(0);
        jacobian_oplus_xj_.rightCols<3>() = Derivative(1);
    }

   private:
    SO3 Rotation(int k) const { return static_cast<const miao::VertexSE3*>(vertices_[k])->Estimate().so3(); }
    Vec3d World(int k) const { return Rotation(k) * normals_[k]; }
    Eigen::RowVector3d Derivative(int k) const {
        const Vec3d d = axis_.cross(World(k));
        if (d.squaredNorm() < 1e-8) return Eigen::RowVector3d::Zero();
        return -d.transpose() * Rotation(k).matrix() * SO3::hat(normals_[k]) / d.squaredNorm();
    }
    Vec3d normals_[2], axis_;
};

// Raw keyframe measurements only. Anisotropic motion uncertainty is present
// even with no loop. It never changes an odometry measurement.
class History {
    struct Bin {
        Vec3d sum = Vec3d::Zero();
        Mat3d moment = Mat3d::Zero();
        Vec3d tangent = Vec3d::Zero();
        double low = 1e5, high = -1e5, left = 1e5, right = -1e5, noise = 0;
        int n = 0;
        void Add(const Vec3d& x) {
            ++n;
            sum += x;
            moment.noalias() += x * x.transpose();
            low = std::min(low, x.z());
            high = std::max(high, x.z());
        }
        auto Pca() const {
            const Mat3d cov = moment / n - sum * sum.transpose() / (double(n) * n);
            Eigen::SelfAdjointEigenSolver<Mat3d> e;
            e.computeDirect(cov);
            return e;
        }
    };
    struct Group {
        Sample anchor;
        double center;
        size_t next;
    };

    SO3 frame_;
    std::vector<Sample> samples_;
    std::vector<Group> groups_;
    std::vector<Vec3d> motion_noise_;
    std::vector<double> speeds_;
    std::set<std::pair<size_t, size_t>> linked_;
    bool enabled_ = false;

    static double Delta(double a, double b) { return std::remainder(a - b, 180.); }

    // Surface normals constrain translation along their own direction.
    // Weak support and an atypical speed change together indicate possible
    // sliding along a poorly observed direction.
    static double Support(const PointCloudType& scan, const Vec3d& dir) {
        std::unordered_map<int, Bin> bins;
        for (const auto& pt : scan) {
            const Vec3d p = pt.getVector3fMap().cast<double>();
            if (!(p.squaredNorm() > 1 && p.squaredNorm() < 40 * 40)) continue;
            const auto key = (p / 1.25).array().floor().cast<int>().eval();
            bins[(key[0] * 100 + key[1]) * 100 + key[2]].Add(p);
        }
        double strength = 0.;
        for (const auto& [key, b] : bins) {
            if (b.n < 7) continue;
            const auto e = b.Pca();
            const auto& s = e.eigenvalues();
            if (e.info() != Eigen::Success || s[0] >= std::min(.0049, .08 * s[1]) ||
                s[1] <= .0036 || s[2] <= .0121) continue;
            const double a = dir.dot(e.eigenvectors().col(0));
            strength += a * a;
        }
        return strength;
    }

    struct Vote { double angle, weight; };

    // Independent horizontal windows at multiple scales. PCA uses all
    // three coordinates and rejects short, noisy or near-linear patches.
    static void Patches(const std::vector<Vec3d>& pts, double width, const SO3& frame, std::vector<Vote>& votes) {
        std::unordered_map<int, Bin> bins;
        auto key = [width](const Vec3d& x) {
            return static_cast<int>(std::floor(x.x() / width)) * 100 + static_cast<int>(std::floor(x.y() / width));
        };
        for (const auto& p : pts) bins[key(p)].Add(p);
        for (auto& [cell, b] : bins) {
            if (b.n < 14 || b.high - b.low < 1.2) continue;
            const auto e = b.Pca();
            const auto& s = e.eigenvalues();
            if (e.info() != Eigen::Success || s[0] >= std::min(.0064, .03 * s[1]) ||
                s[1] <= .24 * .24 || s[2] <= .25) continue;
            const Vec3d n = e.eigenvectors().col(0);
            if (std::abs(n.z()) > .22) continue;
            b.tangent = Vec3d(-n.y(), n.x(), 0.);
            b.noise = std::max(0., s[0]);
            b.sum = frame * n;
        }
        for (const auto& p : pts) {
            auto& b = bins.at(key(p));
            const double u = b.tangent.dot(p);
            b.left = std::min(b.left, u);
            b.right = std::max(b.right, u);
        }
        for (const auto& [cell, b] : bins) {
            if (b.right - b.left < 1.2 || b.sum.head<2>().squaredNorm() < .7) continue;
            const double w = std::min(b.n / 25., 4.) * std::min(5., b.high - b.low) * std::min(5., b.right - b.left)
                           / (1 + b.noise / (.035 * .035));
            votes.push_back({std::atan2(b.sum.y(), b.sum.x()) / rad, w});
        }
    }

    // One weighted vote per distinct direction and keyframe. Limit each
    // frame to two observations regardless of its return density.
    void Observe(size_t id, const PointCloudType& scan, const SO3& body, const SO3& calibration) {
        std::vector<Vec3d> pts;
        for (const auto& pt : scan) {
            const Vec3d p = pt.getVector3fMap().cast<double>();
            if (p.z() > .25 && p.squaredNorm() > 4 && p.squaredNorm() < 3600.) pts.push_back(p);
        }
        if (pts.size() < 14) return;
        std::vector<Vote> votes;
        const SO3 view = frame_.inverse() * body;
        for (double width : {3., 5., 8.}) Patches(pts, width, view * calibration, votes);
        for (int i = 0; i < 2; ++i) {
            std::array<double, 180> histogram{};
            for (auto v : votes) {
                const int id = std::lround(v.angle) + 360;
                for (int k = -2; k <= 2; ++k) histogram[(id + k) % 180] += v.weight;
            }
            const double base = std::max_element(histogram.begin(), histogram.end()) - histogram.begin();
            double x = 0., y = 0., weight = 0.;
            for (auto& v : votes) {
                const double d = std::abs(Delta(v.angle, base));
                if (d < 3.) {
                    x += v.weight * std::cos(2 * v.angle * rad);
                    y += v.weight * std::sin(2 * v.angle * rad);
                    weight += v.weight;
                }
                if (d < 9.) v.weight = 0.;
            }
            if (weight < 8.) break;
            const double a = .5 * std::atan2(y, x);
            samples_.push_back({id, a / rad, std::min(weight / 25., 1.), view.inverse() * Vec3d(std::cos(a), std::sin(a), 0.)});
        }
    }

    void Discover() {
        if (samples_.size() < 20) return;
        while (groups_.size() < 2) {
            std::array<double, 180> hist{};
            for (const auto& c : samples_) {
                if (!groups_.empty() && std::abs(Delta(c.bearing, groups_.front().center)) < 14.) continue;
                const int ix = std::lround(c.bearing) + 360;
                for (int k = -4; k <= 4; ++k) hist[(ix + k) % 180] += c.weight;
            }
            auto peak = std::max_element(hist.begin(), hist.end());
            if (*peak < 14.) break;
            double center = std::distance(hist.begin(), peak);
            for (int i = 0; i < 3; ++i) {
                double diff = 0., weight = 0.;
                for (const auto& c : samples_) {
                    const double err = Delta(c.bearing, center);
                    if (std::abs(err) < 7.) {
                        diff += c.weight * err;
                        weight += c.weight;
                    }
                }
                if (weight > 0.) center += diff / weight;
            }
            if (!groups_.empty() && std::abs(Delta(center, groups_.front().center)) < 15.) break;
            const Sample* anchor = nullptr;
            double best = -1.;
            size_t count = 0, first = samples_.back().id, last = 0;
            for (const auto& c : samples_) {
                const double err = Delta(c.bearing, center);
                if (std::abs(err) >= 7.) continue;
                ++count;
                first = std::min(first, c.id);
                last = std::max(last, c.id);
                const double confidence = c.weight / (1. + err * err);
                if (confidence > best) {
                    anchor = &c;
                    best = confidence;
                }
            }
            if (!anchor || count < 20 || last - first < 40) break;
            groups_.push_back({*anchor, center, 0});
        }
    }

   public:
    void Append(const Keyframe::Ptr& frame, const Keyframe::Ptr& last) {
        const auto cloud = frame->GetCloud();
        const auto s = frame->GetState();
        const size_t id = frame->GetID();
        if (!last) frame_ = s.rot_;
        Vec3d extra = Vec3d::Zero();
        if (last) {
            const double dt = s.timestamp_ - last->GetState().timestamp_;
            const Vec3d travel = s.pos_ - last->GetLIOPose().translation();
            const double v = dt > 0 ? travel.norm() / dt : 0;
            if (cloud && id >= 5 && v > .1 && !speeds_.empty()) {
                auto tmp = speeds_;
                std::sort(tmp.begin(), tmp.end());
                const double med = .5 * (tmp[tmp.size() / 2] + tmp[(tmp.size() - 1) / 2]);
                const double excess = std::abs(v - med) - .15 * med;
                if (excess > 0 && med > .1) {
                    const Vec3d dir = (s.rot_ * s.offset_R_lidar_).inverse() * travel.normalized();
                    extra = 4. * std::min(.75, excess / v) / (1. + Support(*cloud, dir)) * travel;
                }
            }
            if (speeds_.size() == 8) speeds_.erase(speeds_.begin());
            speeds_.push_back(v);
        }
        motion_noise_.push_back(extra);
        if (cloud) Observe(id, *cloud, s.rot_, s.offset_R_lidar_);
    }

    // EdgeSE3 uses the translation and quaternion vector of measured^-1
    // times predicted motion. For a small rotation, theta = 2 * q.vec().
    // A rotation error in the first step also moves the second endpoint.
    Mat6d MotionInformation(size_t from, size_t to, const SO3& target, const Vec3d& arm,
                            double sigma_t, double sigma_q) const {
        const double var_q = sigma_q * sigma_q;
        Mat6d cov = Mat6d::Zero();
        cov.topLeftCorner<3, 3>().diagonal().setConstant((to - from) * sigma_t * sigma_t);
        cov.bottomRightCorner<3, 3>().diagonal().setConstant((to - from) * var_q);
        for (size_t i = from + 1; i <= to; ++i) {
            const Vec3d e = target.inverse() * motion_noise_.at(i);
            cov.topLeftCorner<3, 3>().noalias() += e * e.transpose();
        }
        if (to - from == 2) {
            const Mat3d J = -2. * SO3::hat(arm);
            cov.topLeftCorner<3, 3>().noalias() += var_q * J * J.transpose();
            cov.topRightCorner<3, 3>() = var_q * J;
            cov.bottomLeftCorner<3, 3>() = var_q * J.transpose();
        }
        return cov.inverse();
    }

    template <class Fn>
    void Connect(const std::vector<LoopCandidate>& loops, bool enable, Fn add) {
        if (loops.empty()) return;
        for (auto& c : loops) linked_.emplace(c.idx1_, c.idx2_);
        enabled_ |= enable;
        if (!enabled_) return;
        Discover();
        for (auto& g : groups_) {
            for (; g.next < samples_.size(); ++g.next) {
                const auto& c = samples_[g.next];
                auto key = std::minmax(c.id, g.anchor.id);
                // Miao stores one off-diagonal block per pair. Do not
                // duplicate an odometry, loop or previous bearing factor.
                if (key.second - key.first <= 2 || std::abs(Delta(c.bearing, g.center)) >= 7. ||
                    !linked_.insert(key).second) continue;
                add(g.anchor, c, frame_ * Vec3d::UnitZ());
            }
        }
    }
};
} // namespace lightning::structure
