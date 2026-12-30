#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
#include "crossing_review.h"

namespace lightning::crossing::detail {
constexpr double rad = 0.017453292519943295;
using Cloud = std::vector<Vec>;
using Score = std::array<double, 4>;
using Edges = std::vector<Attempt>;

inline Vec logR(const Rot& q) {
    Eigen::AngleAxisd axis(q.normalized());
    return axis.angle() * axis.axis();
}
inline Rot expR(const Vec& w) {
    const double a = w.norm();
    if (a < 1e-14) return Rot(1., .5 * w.x(), .5 * w.y(), .5 * w.z()).normalized();
    return Rot(Eigen::AngleAxisd(a, w / a));
}
inline double minimum(const Score& s) { return *std::min_element(s.begin(), s.end()); }
inline double gain(const Score& now, const Score& prior) {
    double g = 1.;
    for (size_t i = 0; i < now.size(); ++i) g = std::min(g, now[i] - prior[i]);
    return g;
}
inline bool high(const Vec& delta) {
    const double r2 = delta.head<2>().squaredNorm();
    return 4. < r2 && r2 < 36. * 36. && delta.z() > .08 && delta.z() < 5.5;
}

// Point identities matter. Pick the first observed sample in each cell, ordered
// lexicographically. This is not the centroid filter used to form the PCD.
std::vector<int> Samples(const Cloud& input, double cell);
Attempt Fit(Pair ids, const Track& poses, const Scans& scans);
bool Independent(Attempt& a, const Track& poses, const Scans& scans);
bool ConfirmSuffix(const Attempt& witness, const Track& poses, const Scans& scans, SuffixEvidence& out);
Score Measure(Pair ids, const Track& poses, const Scans& scans);
struct Term {
    int frame;
    Vec source, normal;
    double target, weight;
};
using Terms = std::vector<Term>;
struct Link {
    int frame;
    Vec source, target;
    int owner;
};
bool MakePlanes(const Scan& scan, Cloud& centers, Cloud& normals, int parity);
bool Confirm(const Track& control, const Track& proposal, const Scans& scans, const std::vector<Pair>& gaps, int cut,
             GapEvidence& result);
class Surfaces {
    friend struct BalancedReview;
   public:
    Surfaces(const Track& poses, const Scans& scans, const Edges& selected, const Edges& anchors, int cut);
    bool update(const Track& poses, int iter, Terms& terms, Result& result) const;
    void prepare(const Track& poses, const Scans& scans, const std::vector<Pair>& gaps, int cut);
    bool addStructure(const Track& poses, int iter, Terms& terms) const;
    int pairs() const { return static_cast<int>(links_.size()); }

   private:
    struct Block {
        int id;
        Cloud centers, normals;
    };
    Cloud targets_;
    std::vector<Block> elevated_;
    Cloud reference_, normals_;
    std::vector<int> owners_;
    std::vector<Block> query_;
    std::vector<Link> links_;
};
void Balance(Result& report, const Track& prior, const Scans& scans, const Edges& chosen, const Surfaces& geometry);
Track Solve(const Track& original, const Track& seed, const Edges& edges, int cut, const Terms& terms, Result& report,
            const std::vector<unsigned char>& movable = {});
}  // namespace lightning::crossing::detail
