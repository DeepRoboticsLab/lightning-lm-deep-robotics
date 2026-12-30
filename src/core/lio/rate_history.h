// Dori. Conditional angular increment for a time interval with missing samples.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstddef>
#include <vector>

namespace lightning::lio {

// The predictor never supplies synthetic IMU messages. It learns from pairs
// of complete past intervals and returns a relative rotation and its spread.
// It cannot authenticate a pose and owns no map or navigation state.
class RateHistory {
   public:
    using Vec = Eigen::Vector3d;
    struct Estimate {
        Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        std::size_t n = 0;
        int previous = 0, present = 0, dimension = 0;
        double weight = 0., leverage = 0., start = 0., end = 0.;
        bool available = false;
    };
    void Reset();
    void Push(double t, const Vec& rate);
    Estimate Close(double end);
    bool EmptySince(double start) const { return live_ && !invalid_ && pending_.empty() && start == start_; }

   private:
    // A fixed normalized grid keeps the moment matrix and work bounded.
    static constexpr int cells = 40;
    static constexpr int block = 8;
    static constexpr int width = 3 * cells;
    static constexpr double gap = .04;
    using Strip = std::array<Vec, cells>;
    using Mask = std::array<bool, cells>;
    struct Reading {
        double stamp;
        Vec w;
    };
    std::vector<Reading> pending_;
    double start_ = 0., spacing_ = 0.;
    bool live_ = false, invalid_ = false, complete_ = false;
    Strip previous_{}, previous_full_{};
    Mask active_{};
    Eigen::MatrixXd moments_;
    std::size_t n_ = 0;
    void Learn(const Strip& current);
    void EstimateGap(const Strip& data, const Mask& mask, Estimate& prediction) const;
};

}  // namespace lightning::lio
