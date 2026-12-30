// Dori. Two visits bracketed by the same pair of independent registrations.
#pragma once
#include "crossing_internal.h"

namespace lightning::crossing::detail::balanced {
using Six = Eigen::Matrix<double, 6, 1>;
using Mat = Eigen::Matrix<double, 6, 6>;
struct Point {
    int i, j;
    Vec normal;
    Vec source;
    double target, weight;
    // Left normal and plane intercept in the local coordinates of i.
    // The observation is in j. The residual is invariant to a common rigid transform.
    double residual(const Track& x, Six* a = nullptr, Six* b = nullptr) const;
};
using Points = std::vector<Point>;
struct Edge {
    int i, j;
    Pose delta;
    double scale;
    Edge(const Track& base, int node);
    Six residual(const Track& x, Mat* a = nullptr, Mat* b = nullptr) const;
};
struct Variable {
    int frame;
    Vec vertical, goal;
    double weight;
    // Empty axis permits all 6 degrees of freedom. On the first visit,
    // one observed normal permits one translation and two tilt components.
    Vec axis;
    Eigen::Matrix<double, 3, 2> tangent;
    Variable(int id, const Vec& up, const Vec& target, double precision, const Vec& normal);
    bool constrained() const { return axis.squaredNorm() > .5; }
    Mat jacobian(const Pose& ref, const Pose& x) const;
    Pose update(const Pose& ref, const Pose& x, const Six& d) const;
};
struct Problem {
    std::vector<Variable> vars;
    std::vector<Edge> motion;
    Points adjacent;
    void solve(const Track& control, const Points& cross, Track& x) const;
};
double energy(const Points& v, const Track& x);
bool dominant(const Points& terms, const Track& control, Vec& axis);
}  // namespace lightning::crossing::detail::balanced
