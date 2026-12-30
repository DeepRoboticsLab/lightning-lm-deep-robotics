#pragma once

#include "core/loop_closing/relative_pose_edge.h"
#include "core/loop_closing/revisit_planes.h"
#include "core/opti_algo/algo_select.h"
#include "core/types/vertex_se3.h"
#include "common/keyframe.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

namespace lightning::cycle_output {
using Frames = std::vector<Keyframe::Ptr>;
using Closure = std::shared_ptr<miao::EdgeSE3>;
using Poses = std::vector<SE3>;
using Links = std::vector<revisit::Link>;

// The search graph and the published graph share clouds, never poses.
// Only the first proposal owns the history of committed surface links.
struct Proposal final : public Keyframe {
    explicit Proposal(Keyframe::Ptr external)
        : Keyframe(external->GetID(), external->GetCloud(), external->GetState()), output(external) {
        SetLIOPose(output->GetLIOPose());
    }
    Keyframe::Ptr output;
    SE3 unrefined;
    bool reviewed = false;
    Links surfaces;
};

inline Proposal& proposal(const Keyframe::Ptr& frame) { return *static_cast<Proposal*>(frame.get()); }
inline Keyframe::Ptr published(const Keyframe::Ptr& frame) { return proposal(frame).output; }

// Recover differences in local turning rate, not an absolute yaw. A
// single constant gyro offset must not be integrated into a long turn.
inline bool correct(const Frames& frames, Poses& motion) {
    const auto gravity = published(frames.front())->GetState().grav_.vec_;
    if (!gravity.allFinite() || gravity.norm() < 1.) return false;
    const Vec3d up = -gravity.normalized();
    std::vector<double> turn(frames.size()), time(frames.size());
    double sum = 0., duration = 0.;
    size_t valid = 0;
    for (size_t i = 1; i < frames.size(); ++i) {
        const auto& sample = published(frames[i])->GetGyroInterval();
        // A single rate for a disconnected gyro trajectory would transfer
        // heading error from one observed component into the other. Keep the
        // measured six-dimensional odometry chain and all accepted closures.
        if (sample.interrupted) {
            LOG(INFO) << "INERTIAL_DISCONTINUITY keyframe=" << i << " frames=" << frames.size();
            return false;
        }
        if (!(sample.duration > 0. && sample.duration <= 5.)) continue;
        const SO3 a = frames[i - 1]->GetLIOPose().so3();
        const SO3 b = frames[i]->GetLIOPose().so3();
        const Vec3d error = (a * sample.rotation * b.inverse()).log();
        if (!error.allFinite() || error.norm() >= .035 + .005 * sample.duration) continue;
        sum += (turn[i] = error.dot(up));
        duration += (time[i] = sample.duration);
        ++valid;
    }
    if (valid < 8 || 5 * valid < 3 * (frames.size() - 1) || duration < 5.) return false;
    const double rate = sum / duration;
    if (!std::isfinite(rate) || std::abs(rate) > .005) return false;
    for (size_t i = 1; i < frames.size(); ++i) {
        if (time[i] == 0.) continue;
        const Vec3d axis = frames[i - 1]->GetLIOPose().so3().inverse() * up;
        motion[i].so3() = SO3::exp((turn[i] - rate * time[i]) * axis) * motion[i].so3();
    }
    LOG(INFO) << "INERTIAL_REVIEW frames=" << frames.size() << " covered=" << valid
              << " seconds=" << duration << " rate=" << rate;
    return true;
}

// Search tilt is not a separate measurement. Rebuild from motion and
// actual crossings, and check every retained observation before publishing.
inline bool optimize(const Poses& seed, const Poses& motion, const Mat6d& odom,
                     const std::vector<Closure>& loops, const Links& surfaces,
                     double limit, Poses& result) {
    miao::OptimizerConfig config(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                  miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    config.incremental_mode_ = true;
    auto graph = miao::SetupOptimizer<6, 3>(config);
    std::vector<std::shared_ptr<miao::VertexSE3>> vertices;
    std::vector<std::shared_ptr<RelativePoseEdge>> tests;
    vertices.reserve(seed.size());
    for (size_t i = 0; i < seed.size(); ++i) {
        auto v = std::make_shared<miao::VertexSE3>();
        v->SetId(i);
        v->SetFixed(i == 0);
        v->SetEstimate(seed[i]);
        graph->AddVertex(v);
        if (i) {
            const auto& delta = motion[i];
            const double scale = std::clamp(.5 * delta.translation().norm() + delta.so3().log().norm(), .4, 6.);
            auto link = std::make_shared<RelativePoseEdge>();
            link->SetVertex(0, vertices.back());
            link->SetVertex(1, v);
            link->SetMeasurement(delta);
            link->SetInformation(odom / scale);
            graph->AddEdge(link);
        }
        vertices.push_back(v);
    }
    auto insert = [&](size_t a, size_t b, const SE3& pose, const Mat6d& info) {
        if (a >= b || b >= vertices.size()) return false;
        auto link = std::make_shared<RelativePoseEdge>();
        link->SetVertex(0, vertices[a]);
        link->SetVertex(1, vertices[b]);
        link->SetMeasurement(pose);
        link->SetInformation(info);
        graph->AddEdge(link);
        tests.push_back(link);
        return true;
    };
    for (const auto& e : loops) {
        if (!e || e->Level() || !insert(e->GetVertex(0)->GetId(), e->GetVertex(1)->GetId(),
                                         e->GetMeasurement(), e->Information())) return false;
    }
    for (const auto& s : surfaces)
        if (!insert(s.past, s.current, s.observed, s.information)) return false;
    graph->InitializeOptimization();
    graph->SetVerbose(false);
    const int steps = graph->Optimize(12);
    if (steps <= 0) return false;
    double peak = 0.;
    for (const auto& e : tests) {
        e->ComputeError();
        const double x = e->Chi2();
        if (!std::isfinite(x) || x > limit) return false;
        peak = std::max(peak, x);
    }
    Poses candidate;
    candidate.reserve(seed.size());
    for (const auto& v : vertices) {
        if (!v->Estimate().matrix().allFinite()) return false;
        candidate.push_back(v->Estimate());
    }
    LOG(INFO) << "ODOMETRY_REVIEW frames=" << seed.size() << " loops=" << loops.size()
              << " surfaces=" << surfaces.size() << " chi2=" << peak << " steps=" << steps;
    result.swap(candidate);
    return true;
}

inline bool solve(const Frames& frames, const std::vector<Closure>& accepted, const Closure& trial,
                  const Mat6d& odom, double limit, Poses& result) {
    if (frames.size() < 2 || !trial) return false;
    Poses seed(frames.size()), raw(frames.size());
    SE3 latest;
    for (size_t i = 0; i < frames.size(); ++i) {
        auto& p = proposal(frames[i]);
        if (!p.output || p.output->GetID() != i) return false;
        const SE3 pose = p.GetLIOPose();
        if (i) raw[i] = frames[i - 1]->GetLIOPose().inverse() * pose;
        // The surface pass must not influence the seeds for a future
        // measurement. Extend only the preceding unrefined prefix.
        if (p.reviewed) latest = p.unrefined * pose.inverse();
        seed[i] = p.reviewed ? p.unrefined : latest * pose;
    }
    auto loops = accepted;
    loops.push_back(trial);
    Poses corrected = raw, base;
    bool aided = correct(frames, corrected);
    if (aided && !optimize(seed, corrected, odom, loops, {}, limit, base)) aided = false;
    if (!aided && !optimize(seed, raw, odom, loops, {}, limit, base)) return false;

    auto& cache = proposal(frames.front()).surfaces;
    Links links = aided ? cache : Links{};
    if (aided && !accepted.empty() && links.size() < 128) {
        const auto& prev = accepted.back();
        auto extra = revisit::Measure(frames, base, prev->GetVertex(0)->GetId(), prev->GetVertex(1)->GetId(),
                                      trial->GetVertex(0)->GetId(), trial->GetVertex(1)->GetId(),
                                      trial->Information());
        const size_t count = std::min(extra.size(), size_t(128) - links.size());
        links.insert(links.end(), extra.begin(), extra.begin() + count);
    }
    if (links.empty() || !optimize(base, corrected, odom, loops, links, limit, result)) {
        if (!links.empty()) LOG(WARNING) << "SURFACE_REVIEW rejected inconsistent joint solve";
        links.clear();
        result = base;
    }
    for (size_t i = 0; i < frames.size(); ++i) {
        auto& p = proposal(frames[i]);
        p.unrefined = base[i];
        p.reviewed = true;
    }
    cache.swap(links);
    return true;
}

// During a return, the matching surface need not end at the last
// independently verified 6D crossing. Test a single continuation of
// the observed order once the usual cooldown has passed. This never
// modifies the search graph or claims an extra place recognition.
inline bool Continue(const Frames& frames, const std::vector<Closure>& loops,
                     const Mat6d& odom, double limit, Poses& result) {
    if (loops.size()<2 || frames.empty()) return false;
    const auto& last=loops.back();
    const int prev=loops[loops.size()-2]->GetVertex(0)->GetId();
    const int a=last->GetVertex(0)->GetId(), b=last->GetVertex(1)->GetId();
    const int d=int(frames.size())-1;
    if (std::abs(prev-a)<8 || b-a<32 || d-b<16 || d-b>48) return false;
    const int sign=a>prev?1:-1;
    const auto& cache=proposal(frames.front()).surfaces;
    if (cache.empty() || cache.size()>=128) return false;
    Poses seed(frames.size()), motion(frames.size());
    SE3 old;
    for (size_t k=0;k<frames.size();++k) {
        seed[k]=published(frames[k])->GetOptPose();
        const auto raw=frames[k]->GetLIOPose();
        if (k) motion[k]=old.inverse()*raw;
        old=raw;
    }
    // The most recent point is reserved for placing the end of the
    // search window. Only interior acquisitions can supply a constraint.
    double best=std::numeric_limits<double>::infinity();
    int c=a;
    for (int t=0;t<=2*(d-b);++t) {
        int i=a+t*sign;
        if (i<0 || i>=b-16) break;
        double e=(seed[i].translation()-seed[d].translation()).squaredNorm();
        if (e<best) { best=e; c=i; }
    }
    if (best>16.*16. || std::abs(c-a)<8) return false;
    auto more=revisit::Measure(frames,seed,a,b,c,d,last->Information());
    LOG(INFO) << "CYCLE_EXTENSION pair=" << a << "," << b << " window=" << c << "," << d
              << " new=" << more.size();
    if (more.size()<2 || cache.size()+more.size()>128) return false;
    // Reconstruct exactly the previously verified heading increments
    // without recalibrating on the unclosed tail.
    Frames prefix(frames.begin(),frames.begin()+b+1);
    if (!correct(prefix,motion)) return false;
    Links links=cache;
    links.insert(links.end(),more.begin(),more.end());
    if (!optimize(seed,motion,odom,loops,links,limit,result)) return false;
    double largest=0.,turn=0.;
    for (size_t k=0;k<seed.size();++k) {
        const auto delta=seed[k].inverse()*result[k];
        largest=std::max(largest,delta.translation().norm());
        turn=std::max(turn,delta.so3().log().norm());
    }
    if (largest>.45 || turn>.06) return false;
    LOG(INFO) << "CYCLE_EXTENSION_APPLY through=" << d << " peak_m=" << largest << " peak_rad=" << turn;
    return true;
}
}  // namespace lightning::cycle_output
