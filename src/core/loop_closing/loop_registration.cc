#include "core/loop_closing/loop_closing.h"
#include "core/loop_closing/turn_search.h"
#include "core/registration/surfel_alignment.h"

#include <pcl/registration/ndt.h>
#include <algorithm>
#include <chrono>

namespace lightning {
namespace {

using registration::Points;
constexpr double min_explained = .35;

// The graph vertices describe IMU poses. Deskewed measurements are still
// in their own LiDAR frame, including on systems with a nonzero lever arm.
void AppendScan(Points &out, const Keyframe::Ptr &frame, const SE3 &anchor_from_map, size_t budget) {
    const auto cloud = frame->GetCloud();
    if (!cloud || cloud->empty()) return;
    const SE3 pose = anchor_from_map * frame->GetLidarPose(true);
    const Mat3f R = pose.so3().matrix().cast<float>();
    const Vec3f t = pose.translation().cast<float>();
    const size_t n = std::min(budget, cloud->size());
    for (size_t i = 0; i < n; ++i) {
        const auto p = ToVec3f((*cloud)[i * cloud->size() / n]);
        if (p.squaredNorm() > .25f && p.squaredNorm() < 48 * 48) out.emplace_back(R * p + t);
    }
}

// The last six frames may all show the same repeated structure. Before
// committing a loop, ask if separate parts of the approach already support
// the odometry prediction better. These scans cannot select or refine a
// hypothesis. A missing or uninformative approach is not a contradiction.
bool Contradicted(const std::vector<Keyframe::Ptr> &frames, int lo, int hi, int j, const SE3 &reference, const SE3 &query,
                  const SE3 &prior, const SE3 &proposal) {
    Points context, approach;
    const int first = std::max(j - 15, hi + 7);
    if (first > j - 6) return false;
    for (int delta = 8; delta <= 17; delta += 3) {
        if (lo >= delta) AppendScan(context, frames[lo - delta], reference, 1800);
        if (hi + delta < first) AppendScan(context, frames[hi + delta], reference, 1800);
    }
    for (int k = j - 6; k >= first; k -= 3) AppendScan(approach, frames[k], query, 1200);

    const auto check = registration::Compare(context, approach, proposal, prior);
    // Drift can grow between the two windows. A small advantage on the
    // earlier one is not enough. Require a well-supported prior and a
    // loss of at least half its normal-direction support at the new pose.
    const bool contradiction = check.Improves() && check.proposed >= min_explained * check.sensitivity &&
                               check.proposed > 2. * check.previous;
    LOG(INFO) << "LOOP_APPROACH range=" << lo << "," << hi << " query=" << j << " n=" << context.size() << "," << approach.size()
              << " matched=" << check.matched << " sensitive=" << check.sensitivity
              << " proposal=" << check.previous << " prior=" << check.proposed << " veto=" << contradiction;
    return contradiction;
}

CloudPtr AsCloud(const Points &pts, size_t budget) {
    auto out = CloudPtr(new PointCloudType);
    const size_t n = std::min(budget, pts.size());
    out->resize(n);
    for (size_t i = 0; i < n; ++i) (*out)[i].getVector3fMap() = pts[i * pts.size() / n];
    return out;
}

// Check the actual PCL NDT score at a geometrically verified proposal. Do
// not substitute a surfel inlier ratio for the configured probability gate.
double CheckNDT(const Points &history, const Points &recent, const SE3 &pose) {
    pcl::NormalDistributionsTransform<PointType, PointType> ndt;
    ndt.setTransformationEpsilon(.015);
    ndt.setStepSize(.12);
    ndt.setMaximumIterations(8);
    ndt.setResolution(1.);
    ndt.setInputTarget(AsCloud(history, 30000));
    ndt.setInputSource(AsCloud(recent, 1400));
    PointCloudType aligned;
    ndt.align(aligned, pose.matrix().cast<float>());
    const Mat4d fit = ndt.getFinalTransformation().cast<double>();
    if (!ndt.hasConverged() || !fit.allFinite()) return 0;
    const Quatd rotation(fit.topLeftCorner<3, 3>());
    if ((fit.topRightCorner<3, 1>() - pose.translation()).norm() > .22 ||
        rotation.angularDistance(pose.unit_quaternion()) > .025)
        return 0;
    const double score = ndt.getTransformationProbability();
    return std::isfinite(score) ? score : 0.;
}

}  // namespace

LoopClosing::Check LoopClosing::ComputeForCandidate(LoopCandidate &c) {
    const auto start = std::chrono::steady_clock::now();
    const int i = c.idx1_, j = c.idx2_;
    LOG(INFO) << "aligning " << i << " with " << j;
    const auto reference = all_keyframes_[i]->GetOptPose().inverse();
    const auto query = all_keyframes_[j]->GetOptPose().inverse();
    // Alternate from the first available scan. Clipping the window near
    // the start of the map must not swap fit and witness sets every time
    // the nearest historical keyframe moves by one.
    const double search_range = std::min(14., 1.5 + .028 * (arc_length_[j]-arc_length_[i]));
    turn_search::Evidence support;
    auto& second = support.proposal;
    int lo = i, hi = i;
    if (edge_loops_.empty() && !options_.with_height_) {
        support = turn_search::Alternative(all_keyframes_,i,j,search_range,options_.max_range_);
        if (second) {
            // Select the historical window before looking at a single
            // correspondence. Both searches see the same bounded submap.
            const Vec3d up = -all_keyframes_[j]->GetState().grav_.vec_.normalized();
            const Vec3d predicted = reference.inverse()*second->translation();
            double nearest = std::numeric_limits<double>::infinity();
            int choice = i;
            for (int k = std::max(0,i-10); k <= std::min(i+10,j-14); ++k) {
                const Vec3d d = all_keyframes_[k]->GetOptPose().translation()-predicted;
                const double distance = (d-d.dot(up)*up).squaredNorm();
                if (distance < nearest) { nearest = distance; choice = k; }
            }
            lo = std::min(i,choice);
            hi = std::max(i,choice);
        }
    }
    const int first_history = std::max(0, lo - 6);
    const int last_history = std::min(hi + 6, j - 8);
    const int span = last_history-first_history+1;
    const int per_fit = std::min(4500,31500/((span+1)/2));
    const int per_witness = std::min(3000,18000/std::max(1,span/2));
    Points history, recent;
    history.reserve(31500);
    recent.reserve(5400);
    for (int k = first_history; k <= last_history; ++k) {
        if ((k - first_history) % 2 == 0) AppendScan(history, all_keyframes_[k], reference, per_fit);
    }
    // Entirely disjoint time intervals, even with a short configured ID gap.
    for (int k = j; k >= j - 2; --k) AppendScan(recent, all_keyframes_[k], query, 1800);
    if (history.size() < 500 || recent.size() < 200) {
        LOG(INFO) << "LOOP_GATE pair=" << i << "," << j << " ndt_called=0 stage=sparse_input";
        return Check::Inconclusive;
    }
    if (history_.checks.size() < 64) history_.checks.emplace_back(i, j);
    else history_.complete = false;
    const double distance = arc_length_[j] - arc_length_[i];
    registration::Search search;
    search.initial = c.Tij_;
    search.origin = c.Tij_.translation();
    const auto query_alignment=cur_kf_->GetOptPose().so3()*cur_kf_->GetLIOPose().so3().inverse();
    search.up = reference.so3() * query_alignment * (-cur_kf_->GetState().grav_.vec_);
    search.radius = search_range;
    search.yaw = std::min(.36, .08 + .0007 * distance);
    search.altitude = std::min(14., 1.5 + .085 * distance);
    search.hypotheses = 4;
    auto a = registration::Align(history, recent, search);
    bool inertial = false;
    auto chosen = search;
    if (second) {
            auto extra = search;
            extra.initial = *second;
            extra.origin = second->translation();
            auto other = registration::Align(history, recent, extra);
            // Same quality statistic, from the same withheld fifth. An
            // alternative basin may veto the match, never relax its tests.
            if (other.support > a.support) {
                std::swap(other, a);
                inertial = true;
                chosen = extra;
            }
            if ((other.pose.translation()-a.pose.translation()).norm() > .65 ||
                (other.pose.so3().inverse()*a.pose.so3()).log().norm() > .10)
                a.alternative = std::max(a.alternative, other.support);
            if (a.alternative > .87*a.support) a.valid = false;
            LOG(INFO) << "LOOP_SECOND pair=" << i << "," << j << " shift="
                      << (extra.origin-search.origin).norm() << " selected=" << inertial
                      << " support=" << a.support << " alternate=" << a.alternative;
    }
    const Vec3d dt = a.pose.translation() - c.Tij_.translation();
    const Vec3d up = search.up.normalized();
    const double dz = dt.dot(up), xy = (dt - dz * up).norm();
    const double angle = a.pose.unit_quaternion().angularDistance(c.Tij_.unit_quaternion());
    Check result = Check::Inconclusive;
    bool ndt_called = false;
    const char* stage = "geometry";
    const Vec3d local = a.pose.translation() - chosen.origin;
    const double radial = (local-local.dot(up)*up).norm();
    if (a.valid && a.used >= 40 && a.median < .075 && radial < search.radius + .6 &&
        (!inertial || xy < options_.max_range_) && std::abs(dz) < search.altitude + .5 &&
        angle < search.yaw + .025) {
        // A motion prior can veto a gross heading contradiction. It can
        // never validate a registration. Keep a floor for local fit error.
        bool compatible = true;
        if (support.blocks >= 6) {
            const double observed = (a.pose.so3()*c.Tij_.so3().inverse()).log().dot(up);
            const double uncertainty = std::hypot(support.spread, std::acos(-1.)/180.);
            const double ratio = std::abs(observed-support.expected)/uncertainty;
            compatible = std::isfinite(ratio) && ratio <= 3.;
            LOG(INFO) << "LOOP_TURN pair=" << i << "," << j << " blocks=" << support.blocks
                      << " observed=" << observed << " predicted=" << support.expected
                      << " sigma=" << uncertainty << " ratio=" << ratio << " compatible=" << compatible;
        }
        stage = "inertial";
        if (compatible) {
            ndt_called = true;
            c.ndt_score_ = CheckNDT(history, recent, a.pose);
            stage = "ndt";
        }
        if (compatible && c.ndt_score_ > options_.ndt_score_th_) {
            // Test every map-frame change on acquisitions not used above.
            // This also catches a high-scoring alias shared by all three
            // registration frames. Neither pose is refined on this data.
            stage = "held_out";
            Points witness, earlier;
            for (int k = first_history; k <= last_history; ++k) {
                if ((k - first_history) % 2 != 0) AppendScan(witness, all_keyframes_[k], reference, per_witness);
            }
            for (int k = j - 3; k >= std::max(0, j - 5); --k)
                AppendScan(earlier, all_keyframes_[k], query, 1200);
            const auto proof = registration::Compare(witness, earlier, c.Tij_, a.pose);
            LOG(INFO) << "LOOP_EVIDENCE pair=" << i << "," << j << " n=" << witness.size() << "," << earlier.size()
                      << " matched=" << proof.matched << " sensitive=" << proof.sensitivity
                      << " before=" << proof.previous << " after=" << proof.proposed
                      << " supported=" << proof.Improves() << " coverage_ok=" << (proof.matched >= .18*earlier.size());
            // Independent scans must have at least the same coverage as the fit holdout.
            if (proof.Improves() && proof.matched >= .18*earlier.size()) {
                stage = "contradiction";
                if (!Contradicted(all_keyframes_, lo, hi, j, reference, query, c.Tij_, a.pose)) {
                    c.Tij_ = a.pose;
                    result = Check::Correction;
                }
            } else if (dt.norm() <= .12 && angle <= .015 && proof.matched >= 40 &&
                       proof.previous >= min_explained * proof.sensitivity &&
                       proof.previous >= .95 * proof.proposed) {
                // The fit is close and the old pose already explains the
                // independent observations. A weak or distant alternative
                // remains inconclusive, so another candidate can be tried.
                result = Check::Consistent;
            }
        }
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (result == Check::Correction) stage = "trial";
    if (result == Check::Consistent) stage = "consistent";
    LOG(INFO) << "LOOP_GATE pair=" << i << "," << j << " ndt_called=" << ndt_called
              << " stage=" << stage << " geometry_valid=" << a.valid << " radial=" << radial
              << " radius=" << search.radius << " yaw=" << search.yaw << " altitude=" << search.altitude;
    LOG(INFO) << "LOOP_CHECK pair=" << i << "," << j << " history_end=" << last_history << " start=" << first_history << " query_begin=" << j - 2
              << " n=" << history.size() << "," << recent.size() << " held=" << a.used << "/" << a.tested
              << " median=" << a.median << " mode=" << a.support << " other=" << a.alternative
              << " info=" << a.information << " xy=" << xy << " dz=" << dz << " radians=" << angle
              << " ndt=" << c.ndt_score_ << " admitted=" << (result == Check::Correction)
              << " consistent=" << (result == Check::Consistent) << " ms=" << ms;
    return result;
}

}  // namespace lightning
