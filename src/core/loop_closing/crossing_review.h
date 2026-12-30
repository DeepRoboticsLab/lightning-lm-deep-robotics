// Dori — independent six-axis verification of overlapping submaps at map export.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <string>
#include <utility>
#include <vector>

namespace lightning::crossing {
using Vec = Eigen::Vector3d;
using Rot = Eigen::Quaterniond;
using Pair = std::pair<int, int>;
struct Pose {
    Vec p = Vec::Zero();
    Rot q = Rot::Identity();
    Vec operator()(const Vec& v) const { return q * v + p; }
    Vec inverse(const Vec& v) const { return q.conjugate() * (v - p); }
};
using Track = std::vector<Pose>;
using Scan = std::vector<Eigen::Vector3f>;
using Scans = std::vector<Scan>;

struct History {
    std::vector<Pair> checks;
    std::vector<Pair> accepted;
    int reviewed = -1;  // Last endpoint evaluated by the native graph, including continuation.
    bool complete = true;
};
struct Fold {
    int alternatives = 0;
    double held = 0., competitor = 0., alternative = 0.;
    std::array<double, 4> quality{};
    std::array<double, 2> separation{};
    bool proposal = false;
    int frames[2]{};
    int points[2]{};
    double support[2]{}, gain[2]{};
    double shift = 0., turn = 0.;
    bool valid = false;
};
struct Attempt {
    std::vector<Pose> rivals;
    bool independent = false;
    std::array<Fold, 3> folds{};
    Pair ids{};
    Pose correction;            // Rotation about the query's origin, translation in map axes.
    Vec scatter = Vec::Zero();  // Horizontal, vertical, angular (radians).
    std::array<Vec, 2> extent{{Vec::Zero(), Vec::Zero()}};
    std::array<double, 4> score{}, before{}, after{};
    std::array<double, 4> starts{{-1., -1., -1., -1.}};
    std::array<double, 2> separation{{-1., -1.}};
    int count = 0;
    double gain = 0.;
    bool estimated = false, stable = false, proposal = false;
    bool protected_pair = false, preserved = false;
};
struct GapEvidence {
    const char* step = "inactive";
    std::array<int, 2> samples{};
    std::array<double, 2> before{}, after{};
    double competitor = 0.;
    bool considered = false;
    bool accepted = false;
};
struct BalanceEvidence {
    const char* step = "inactive";
    int sections = 0, variables = 0;
    size_t odd = 0;
    double before = 0., after = 0.;
    bool considered = false, accepted = false;
    std::vector<unsigned char> movable;
};
struct SuffixEvidence {
    const char* step = "inactive";
    Pair anchor{};
    Attempt terminal;
    Fold prediction;
    double span = 0., max_shift = 0., max_angle = 0.;
    bool considered = false, confirmed = false;
};
struct Result {
    SuffixEvidence suffix;
    GapEvidence gap;
    BalanceEvidence balance;
    Track poses;  // Empty on failure or when there is insufficient evidence to revise the map.
    std::vector<Attempt> attempts;
    std::vector<Pair> chosen, retained;
    int cut = -1, reciprocal = 0, plane_frames = 0, plane_points = 0;
    double median_plane = 0., worst_odom = 0., max_translation = 0., max_rotation = 0.;
    std::vector<double> loop_sigma;
    std::string reason;
    bool applied() const { return !poses.empty(); }
};

// The input is read-only. The caller should use a single drained epoch and apply
// the result only to a separate export snapshot. No file names or routes enter the solver.
Result Review(const Track& poses, const std::vector<double>& stamps, const Scans& scans, const History& graph);
}  // namespace lightning::crossing
