//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include "core/loop_closing/turn_search.h"
#include <algorithm>
#include <chrono>

#include "core/loop_closing/relative_pose_edge.h"
#include "core/loop_closing/cycle_axis.hpp"
#include "core/loop_closing/cycle_output.hpp"
#include <iomanip>
#include "core/opti_algo/algo_select.h"
#include "core/types/edge_se3.h"
#include "core/types/edge_se3_height_prior.h"
#include "core/types/vertex_se3.h"
#include "io/yaml_io.h"

namespace lightning {

namespace {
class AxisMeasurement final : public RelativePoseEdge {
public:
    explicit AxisMeasurement(const Vec3d &value) : axis(value) {}
    Vec3d axis;
};
class CalibratedMotion final : public RelativePoseEdge {
public:
    explicit CalibratedMotion(const SE3 &input) : raw(input) {}
    static SE3 inSensor(const SE3 &x, const Vec3d &axis) {
        if (axis.isZero(0.)) return x;
        const SO3 q=SO3::exp(axis);
        return SE3(q.inverse()*x.so3()*q,x.translation());
    }
    void setAxis(const Vec3d &axis) {SetMeasurement(inSensor(raw,axis));}
private:
    SE3 raw;
};
Vec3d axisFrom(const std::vector<std::shared_ptr<miao::EdgeSE3>> &loops) {
    if (loops.empty()) return Vec3d::Zero();
    return static_cast<AxisMeasurement *>(loops.back().get())->axis;
}
Vec3d estimateAxis(const std::vector<Keyframe::Ptr> &frames, int a, int b, const SE3 &match) {
    if (a<0 || b<=a || size_t(b)>=frames.size()) return Vec3d::Zero();
    const auto gravity=frames.front()->GetState().grav_.vec_;
    if (!gravity.allFinite() || gravity.norm()<1.) return Vec3d::Zero();
    const Vec3d up=-gravity.normalized();
    cycle_axis::Cycle cycle;
    const auto first=frames[a]->GetLIOPose();
    auto pose=first;
    for (int k=a;k<b;++k) {
        const auto next=frames[k+1]->GetLIOPose();
        const auto g=frames[k]->GetState().grav_.vec_;
        if (!g.allFinite() || g.norm()<1. || (-g.normalized()-up).norm()>.025) return Vec3d::Zero();
        cycle.Add(pose.so3().inverse()*up,(pose.inverse()*next).translation());
        pose=next;
    }
    Vec3d angle;
    const Vec3d left=first.so3().inverse()*up;
    const bool used=cycle.Estimate(left,pose.so3().inverse()*up,match.so3().matrix(),match.translation(),angle);
    LOG(INFO) << std::setprecision(12) << "AXIS_CYCLE pair=" << a << "," << b << " used=" << used
              << " raw=" << cycle.Height(Mat3d::Identity(),left,match.translation())
              << " remaining=" << cycle.Height(cycle_axis::turn(angle),left,match.translation())
              << " rotation=" << angle.transpose();
    return angle;
}
} // namespace

namespace turn_search {
// Exact SO(3) increments compare gyro and lidar headings without using a
// world yaw reference. Short gaps carry only the measured LIO increment.
// Estimate scatter on blocks: a per-scan standard error understates the
// dispersion of correlated headings. These are proposal scales, not gates.
Evidence Alternative(const std::vector<Keyframe::Ptr>& frames, int a, int b,
                               double radius, double max_range) {
    if (a < 0 || b <= a || size_t(b) >= frames.size() || b-a < 80 || !(radius > 0.)) return {};
    const auto gravity = frames.front()->GetState().grav_.vec_;
    if (!gravity.allFinite() || gravity.norm() < 1.) return {};
    const Vec3d up = -gravity.normalized();
    std::vector<double> angle(b+1), time(b+1);
    std::vector<SE3> odom(b+1);
    odom[0] = frames[0]->GetLIOPose();
    double mean = 0., scatter = 0.;
    int blocks = 0, first = 0;
    for (int k=1; k<=b; ++k) {
        odom[k] = frames[k]->GetLIOPose();
        angle[k] = angle[k-1];
        time[k] = time[k-1];
        const auto &sample = cycle_output::published(frames[k])->GetGyroInterval();
        if (!(sample.duration > 0. && sample.duration <= 5.)) continue;
        const Vec3d diff = (odom[k-1].so3()*sample.rotation*odom[k].so3().inverse()).log();
        if (!diff.allFinite() || diff.norm() >= .035 + .005 * sample.duration) continue;
        time[k] += sample.duration;
        angle[k] += diff.dot(up);
        const double dt = time[k]-time[first];
        if (dt >= 20.) {
            const double rate = (angle[k]-angle[first])/dt;
            const double old = mean;
            mean += (rate-mean)/double(++blocks);
            scatter += (rate-mean)*(rate-old);
            first = k;
        }
    }
    const double span = frames[b]->GetState().timestamp_-frames[a]->GetState().timestamp_;
    if (blocks < 6 || !(span > 0.) || time[b]-time[a] < .6*span || !(scatter > 0.)) return {};
    const double width = 2.*std::sqrt(scatter/double(blocks*(blocks-1)));
    const double center = angle[b]/time[b];
    if (!std::isfinite(center) || std::abs(center) > .005 || width > .002) return {};
    // Score potential overlap, never closeness of a solution. At most one
    // extra search shares the original disjoint map and witness sets.
    const Vec3d raw = odom[b].translation()-odom[a].translation();
    const double limit = std::min(max_range, 2.*radius);
    double best = limit;
    std::optional<SE3> proposal;
    for (const double rate : {center, center-width, center+width}) {
        Vec3d predicted = Vec3d::Zero();
        const auto turn = [&](int k) {
            return SO3::exp(((angle[k]-angle[a])-rate*(time[k]-time[a]))*up);
        };
        for (int k=a; k<b; ++k)
            predicted += turn(k)*(odom[k+1].translation()-odom[k].translation());
        const double shift = (predicted-raw).norm();
        if (shift < .5*radius || shift > limit || predicted.norm() >= best) continue;
        const SO3 inverse = odom[a].so3().inverse();
        proposal = SE3(inverse*turn(b)*odom[b].so3(),inverse*predicted);
        best = predicted.norm();
    }
    const double observed = time[b]-time[a];
    return {proposal, angle[b]-angle[a]-center*observed, .5*width*observed, blocks};
}
}  // namespace turn_search

LoopClosing::~LoopClosing() {
    if (options_.online_mode_) {
        kf_thread_.Quit();
    }
}

void LoopClosing::Init(const std::string yaml_path) {
    /// setup miao
    miao::OptimizerConfig config(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                 miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    config.incremental_mode_ = true;
    optimizer_ = miao::SetupOptimizer<6, 3>(config);

    info_motion_.setIdentity();
    info_motion_.block<3, 3>(0, 0) =
        Mat3d::Identity() * 1.0 / (options_.motion_trans_noise_ * options_.motion_trans_noise_);
    info_motion_.block<3, 3>(3, 3) =
        Mat3d::Identity() * 1.0 / (options_.motion_rot_noise_ * options_.motion_rot_noise_);

    info_loops_.setIdentity();
    info_loops_.block<3, 3>(0, 0) = Mat3d::Identity() * 1.0 / (options_.loop_trans_noise_ * options_.loop_trans_noise_);
    info_loops_.block<3, 3>(3, 3) = Mat3d::Identity() * 1.0 / (options_.loop_rot_noise_ * options_.loop_rot_noise_);

    if (!yaml_path.empty()) {
        YAML_IO yaml(yaml_path);

        options_.loop_kf_gap_ = yaml.GetValue<int>("loop_closing", "loop_kf_gap");
        options_.loop_retry_kf_gap_ = YAML::LoadFile(yaml_path)["loop_closing"]["loop_retry_kf_gap"].as<int>(5);
        if (options_.loop_retry_kf_gap_ < 1) throw std::invalid_argument("loop_retry_kf_gap must be positive");
        options_.min_id_interval_ = yaml.GetValue<int>("loop_closing", "min_id_interval");
        options_.closest_id_th_ = yaml.GetValue<int>("loop_closing", "closest_id_th");
        options_.max_range_ = yaml.GetValue<double>("loop_closing", "max_range");
        options_.ndt_score_th_ = yaml.GetValue<double>("loop_closing", "ndt_score_th");
        options_.with_height_ = yaml.GetValue<bool>("loop_closing", "with_height");
        options_.optimize_on_every_keyframe_ =
            YAML::LoadFile(yaml_path)["loop_closing"]["optimize_on_every_keyframe"].as<bool>(true);
    }

    if (options_.online_mode_) {
        LOG(INFO) << "loop closing module is running in online mode";
        kf_thread_.SetProcFunc([this](Keyframe::Ptr kf) { HandleKF(kf); });
        kf_thread_.SetName("handle loop closure");
        kf_thread_.SetMaxSize(std::numeric_limits<size_t>::max());
        kf_thread_.Start();
    }
}

void LoopClosing::AddKF(Keyframe::Ptr kf) {
    if (options_.online_mode_) {
        kf_thread_.AddMessage(kf);
    } else {
        HandleKF(kf);
    }
}

void LoopClosing::HandleKF(Keyframe::Ptr kf) {
    if (!kf || (last_kf_ && cycle_output::published(last_kf_) == kf)) return;
    const auto begin_kf = std::chrono::steady_clock::now();
    // Do not let the search branch write a provisional pose into the map.
    kf->SetOptPose(MapFromOdometry()*kf->GetLIOPose());
    kf=std::make_shared<cycle_output::Proposal>(kf);
    CHECK_EQ(kf->GetID(), all_keyframes_.size());
    cur_kf_ = kf;
    // A keyframe can have been enqueued before the preceding solve finished.
    // The odometry-only suffix has an exact solution for every added vertex.
    const auto raw = kf->GetLIOPose();
    const Vec3d currentAxis=axisFrom(edge_loops_);
    if (!last_kf_ || currentAxis.isZero(0.)) {
        kf->SetOptPose(MapFromOdometry()*raw);
    } else {
        const SE3 delta=last_kf_->GetLIOPose().inverse()*raw;
        kf->SetOptPose(last_kf_->GetOptPose()*CalibratedMotion::inSensor(delta,currentAxis));

    }
    arc_length_.push_back(
        last_kf_ ? arc_length_.back() + (raw.translation() - last_kf_->GetLIOPose().translation()).norm() : 0.);
    all_keyframes_.emplace_back(kf);
    DetectLoopCandidates();
    ComputeLoopCandidates();
    PoseOptimization();
    if (!edge_loops_.empty() && !axisFrom(edge_loops_).isZero(0.) &&
        int(kf->GetID()) - edge_loops_.back()->GetVertex(1)->GetId() ==
            std::clamp(int(options_.loop_kf_gap_)+1,16,48)) {
        const auto start = std::chrono::steady_clock::now();
        cycle_output::Poses estimate;
        if (cycle_output::Continue(all_keyframes_,edge_loops_,info_motion_,options_.max_loop_chi2_,estimate)) {
            history_.reviewed = static_cast<int>(kf->GetID());
            for (size_t k=0;k<estimate.size();++k)
                cycle_output::published(all_keyframes_[k])->SetOptPose(estimate[k]);
            { std::lock_guard<std::mutex> lock(correction_mutex_); map_from_odom_=estimate.back()*raw.inverse(); }
            if (loop_cb_) loop_cb_();
        }
        LOG(INFO) << "CYCLE_EXTENSION_TIME ms="
                  << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    }
    last_kf_ = kf;
    ++completed_;
    const auto end_kf = std::chrono::steady_clock::now();
    LOG(INFO) << "LC_INTERVAL " << kf->GetID() << " "
              << std::chrono::duration_cast<std::chrono::nanoseconds>(begin_kf.time_since_epoch()).count() << " "
              << std::chrono::duration_cast<std::chrono::nanoseconds>(end_kf.time_since_epoch()).count() << " "
              << kf_thread_.Statistics().pending << " " << edge_loops_.size();
}

void LoopClosing::DetectLoopCandidates() {
    candidates_.clear();
    const int cur = cur_kf_->GetID();
    if (last_verified_kf_ && cur - int(last_verified_kf_->GetID()) <= options_.loop_kf_gap_) return;
    if (last_attempt_kf_ && cur - int(last_attempt_kf_->GetID()) < options_.loop_retry_kf_gap_) return;
    const SE3 query = cur_kf_->GetOptPose();
    const auto gravity = cur_kf_->GetState().grav_.vec_;
    if (!gravity.allFinite() || gravity.norm() < 1.) return;
    const Vec3d up = (query.so3()*cur_kf_->GetLIOPose().so3().inverse()) * (-gravity.normalized());
    std::vector<std::pair<double, int>> ranked;
    for (int id = 0; id <= cur - std::max(8, options_.closest_id_th_); ++id) {
        const Vec3d d = all_keyframes_[id]->GetOptPose().translation() - query.translation();
        const double travel = arc_length_.back() - arc_length_[id];
        const double horizontal = (d - d.dot(up) * up).norm();
        // Keep the configured range as an upper bound. A straight continuation
        // with no shortcut provides no independent evidence of a revisit.
        if (horizontal >= std::min(options_.max_range_, 12. + std::min(10., travel * .025)) ||
            horizontal > .68 * travel || std::abs(d.dot(up)) > 16.)
            continue;
        ranked.emplace_back(horizontal + .12 * std::abs(d.dot(up)), id);
    }
    std::sort(ranked.begin(), ranked.end());
    for (const auto &[dist, id] : ranked) {
        if (!candidates_.empty() && std::abs(id - int(candidates_[0].idx1_)) <= options_.min_id_interval_) continue;
        auto &c = candidates_.emplace_back(id, cur);
        c.Tij_ = all_keyframes_[id]->GetOptPose().inverse() * query;
        const Vec3d d = all_keyframes_[id]->GetOptPose().translation() - query.translation();
        const double height = d.dot(up);
        LOG(INFO) << std::setprecision(12) << "LOOP_SEARCH pair=" << id << "," << cur
                  << " horizontal=" << (d - height * up).norm() << " up_ref_minus_query=" << height
                  << " distance=" << d.norm() << " rank_cost=" << dist << " travel=" << arc_length_.back() - arc_length_[id];
        if (candidates_.size() == 2) break;
    }
    if (!candidates_.empty()) last_attempt_kf_ = cur_kf_;
}

void LoopClosing::ComputeLoopCandidates() {
    // Admit at most one independent constraint at a time. Never count several
    // related scans from the same query as independent measurements.
    for (auto &c : candidates_) {
        const auto result = ComputeForCandidate(c);
        if (result == Check::Consistent) {
            // This revisit independently supports the current estimate. Do
            // not feed the prior back as a measurement or immediately retry.
            last_verified_kf_ = cur_kf_;
            break;
        }
        if (result == Check::Correction) {
            candidates_.front() = c;
            candidates_.resize(1);
            return;
        }
    }
    candidates_.clear();
}

void LoopClosing::PoseOptimization() {
    const auto id = cur_kf_->GetID();
    auto v = std::make_shared<miao::VertexSE3>();
    v->SetId(id);
    v->SetFixed(id == 0);
    v->SetEstimate(cur_kf_->GetOptPose());
    optimizer_->AddVertex(v);
    kf_vert_.push_back(v);

    const Vec3d initial_output=cycle_output::published(cur_kf_)->GetOptPose().translation();
    const Vec3d previous=axisFrom(edge_loops_);
    if (last_kf_) {
        const SE3 increment=last_kf_->GetLIOPose().inverse()*cur_kf_->GetLIOPose();
        auto e = std::make_shared<CalibratedMotion>(increment);
        e->SetVertex(0, kf_vert_[id - 1]);
        e->SetVertex(1, v);
        const SE3 motion = last_kf_->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
        e->setAxis(previous);
        // Consecutive increments are the independent observations. A composed
        // second-neighbour increment would reuse exactly the same data.
        const double scale = std::clamp(.5 * motion.translation().norm() + motion.so3().log().norm(), .4, 6.);
        e->SetInformation(info_motion_ / scale);
        optimizer_->AddEdge(e);
    }
    // Preserve the explicitly requested legacy height option. By default the
    // graph has six free coordinates per pose after the first one.
    if (id && options_.with_height_) {
        auto e = std::make_shared<miao::EdgeHeightPrior>();
        e->SetVertex(0, v);
        e->SetMeasurement(0);
        e->SetInformation(Mat1d::Identity() / (options_.height_noise_ * options_.height_noise_));
        optimizer_->AddEdge(e);
    }
    if (!id || (candidates_.empty() && !(options_.with_height_ && options_.optimize_on_every_keyframe_))) return;

    const auto start = std::chrono::steady_clock::now();
    const auto resetMotion = [&](const Vec3d &axis) {
        for (const auto &edge : optimizer_->GetEdges())
            if (auto *motion=dynamic_cast<CalibratedMotion *>(edge.get())) motion->setAxis(axis);
    };
    bool changed=false;
    std::shared_ptr<RelativePoseEdge> trial;
    if (!candidates_.empty()) {
        const auto &c = candidates_.front();
        Vec3d next=previous;
        if (!options_.with_height_ && edge_loops_.empty() && info_loops_.topLeftCorner<3,3>().determinant()>1.) {
            next=estimateAxis(all_keyframes_,c.idx1_,id,c.Tij_);
            changed=!next.isZero(0.);
            if (changed) resetMotion(next);
        }
        trial = std::make_shared<AxisMeasurement>(next);
        trial->SetVertex(0, kf_vert_[c.idx1_]);
        trial->SetVertex(1, v);
        trial->SetMeasurement(c.Tij_);
        trial->SetInformation(info_loops_);
        optimizer_->AddEdge(trial);
    }

    std::vector<SE3> before;
    before.reserve(kf_vert_.size());
    for (const auto &vertex : kf_vert_) before.push_back(vertex->Estimate());
    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);
    const int steps = optimizer_->Optimize(12);

    // Solve a transaction. Never expose a provisional result to readers.
    // A contradiction with an earlier loop must not silently degrade it.
    bool valid = steps > 0;
    double worst = 0;
    for (const auto &vertex : kf_vert_) valid &= vertex->Estimate().matrix().allFinite();
    auto check = [&](const std::shared_ptr<miao::EdgeSE3> &e) {
        e->ComputeError();
        const double score = e->Chi2();
        valid &= std::isfinite(score) && score <= options_.max_loop_chi2_;
        worst = std::max(worst, score);
    };
    for (const auto &e : edge_loops_) check(e);
    if (trial) check(trial);
    std::vector<SE3> output;
    if (valid && trial && (changed || !previous.isZero(0.))) {
        valid=cycle_output::solve(all_keyframes_,edge_loops_,trial,info_motion_,options_.max_loop_chi2_,output);
    }
    if (!valid) {
        if (trial) trial->SetLevel(1);
        if (changed) resetMotion(previous);
        for (size_t i = 0; i < before.size(); ++i) kf_vert_[i]->SetEstimate(before[i]);
        LOG(INFO) << "LOOP_REJECT kf=" << id << " chi2=" << worst << " steps=" << steps;
        return;
    }
    if (trial) {
        edge_loops_.push_back(trial);
        // Record a committed edge regardless of which graph supplied the
        // published pose. Only a separate cycle solve reviews the prefix.
        // An ordinary (zero-axis) solve keeps its complete admission log
        // but cannot seed a map continuation or the no-admission fallback.
        if (history_.complete) {
            history_.accepted.emplace_back(candidates_.front().idx1_, id);
            if (!output.empty()) history_.reviewed = static_cast<int>(id);
        }
        last_verified_kf_ = cur_kf_;
    }
    for (const auto &vertex : kf_vert_) all_keyframes_[vertex->GetId()]->SetOptPose(vertex->Estimate());
    for (size_t i=0;i<all_keyframes_.size();++i)
        cycle_output::published(all_keyframes_[i])->SetOptPose(output.empty()?kf_vert_[i]->Estimate():output[i]);
    const SE3 final_pose=cycle_output::published(cur_kf_)->GetOptPose();
    const SE3 correction = final_pose * cur_kf_->GetLIOPose().inverse();
    {
        std::lock_guard<std::mutex> lock(correction_mutex_);
        map_from_odom_ = correction;
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (trial)
        LOG(INFO) << "LOOP_ACCEPT pair=" << candidates_.front().idx1_ << "," << id << " chi2=" << worst
                  << " steps=" << steps << " ms=" << ms
                  << " dpose=" << (final_pose.translation() - initial_output).transpose();
    if (loop_cb_) loop_cb_();
    LOG(INFO) << "optimize finished, loops: " << edge_loops_.size();
}

}  // namespace lightning
