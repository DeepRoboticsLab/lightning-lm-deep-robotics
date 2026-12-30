//
// Created by xiang on 25-4-21.
//

#ifndef LIGHTNING_LOOP_CLOSING_H
#define LIGHTNING_LOOP_CLOSING_H

#include "common/keyframe.h"
#include "core/loop_closing/crossing_review.h"
#include "common/loop_candidate.h"
#include "utils/async_message_process.h"

#include "core/graph/optimizer.h"
#include "core/types/edge_se3.h"

namespace lightning {

/**
 * Bounded submap verification and anchored pose graph
 */
class LoopClosing {
   public:
    struct Options {
        Options() {}

        bool verbose_ = true;       // 输出调试信息
        bool online_mode_ = false;  // 切换离线-在线模式

        int loop_kf_gap_ = 20;       // 每隔多少个关键帧检查一次
        int loop_retry_kf_gap_ = 5;  // Bounded retry after unsuccessful registration
        int min_id_interval_ = 20;   // 被检查的关键帧ID间隔
        int closest_id_th_ = 50;     // 历史关键帧与当前帧的ID间隔
        double max_range_ = 30.0;    // 候选帧的最大距离
        double ndt_score_th_ = 0.6;  // ndt位姿分值

        /// 图优化权重
        double motion_trans_noise_ = 0.052;              // 位移权重
        double motion_rot_noise_ = 0.20 * M_PI / 180.0;  // 旋转权重

        double loop_trans_noise_ = 0.04;               // 位移权重
        double loop_rot_noise_ = 0.16 * M_PI / 180.0;  // 旋转权重

        double max_loop_chi2_ = 25;  // whitened joint residual, six degrees of freedom

        bool with_height_ = true;
        bool optimize_on_every_keyframe_ = true;
        double height_noise_ = 0.1;
    };

    LoopClosing(Options options = Options()) { options_ = options; }
    ~LoopClosing();

    void Init(const std::string yaml_path);

    /// 向回环中添加一个关键帧
    void AddKF(Keyframe::Ptr kf);
    void WaitUntilIdle() { kf_thread_.WaitUntilIdle(); }

    // Read only after WaitUntilIdle, with no producer allowed to enqueue a new keyframe.
    bool ExportHistory(size_t frames, crossing::History& out) {
        const auto queue = kf_thread_.Statistics();
        LOG(INFO) << "LOOP_DRAIN submitted=" << queue.submitted << " finished=" << queue.finished
                  << " pending=" << queue.pending << " active=" << queue.active << " dropped=" << queue.dropped
                  << " peak=" << queue.peak << " completed_kf=" << completed_ << " frames=" << frames;
        if (queue.pending || queue.active || queue.dropped || completed_ != frames || all_keyframes_.size() != frames ||
            (options_.online_mode_ && (queue.submitted != frames || queue.finished != frames))) return false;
        out = history_;
        if (options_.with_height_ || out.accepted.size() != edge_loops_.size()) out.complete = false;
        return true;
    }

    // A single published map-from-odometry transform, even when newer keyframes
    // are still queued. No correction is fed into inertial propagation.
    SE3 MapFromOdometry() const {
        std::lock_guard<std::mutex> lock(correction_mutex_);
        return map_from_odom_;
    }

    /// 如果检测到新地回环并发生了优化，则调用回调
    using LoopClosedCallback = std::function<void()>;
    void SetLoopClosedCB(LoopClosedCallback cb) { loop_cb_ = cb; }

   protected:
    void HandleKF(Keyframe::Ptr kf);

    void DetectLoopCandidates();

    /// 计算回环候选位姿
    void ComputeLoopCandidates();

    /// 计算单个回环候选
    // Only a measured improvement may create a graph constraint.
    enum class Check { Inconclusive, Consistent, Correction };
    Check ComputeForCandidate(LoopCandidate& c);

    /// 优化位姿
    void PoseOptimization();

    Options options_;

    Keyframe::Ptr last_kf_ = nullptr;
    Keyframe::Ptr last_verified_kf_ = nullptr;
    Keyframe::Ptr last_attempt_kf_ = nullptr;
    Keyframe::Ptr cur_kf_ = nullptr;
    std::vector<Keyframe::Ptr> all_keyframes_;
    std::vector<LoopCandidate> candidates_;

    AsyncMessageProcess<Keyframe::Ptr> kf_thread_;

    std::shared_ptr<miao::Optimizer> optimizer_ = nullptr;

    Mat6d info_motion_ = Mat6d::Identity();  // 关键帧间的运动信息阵
    Mat6d info_loops_ = Mat6d::Identity();   // 回环帧的信息矩阵

    std::vector<std::shared_ptr<miao::VertexSE3>> kf_vert_;
    std::vector<std::shared_ptr<miao::EdgeSE3>> edge_loops_;

    std::vector<double> arc_length_;
    mutable std::mutex correction_mutex_;
    SE3 map_from_odom_;
    LoopClosedCallback loop_cb_;
    crossing::History history_;
    size_t completed_ = 0;
};

}  // namespace lightning

#endif  // LIGHTNING_LOOP_CLOSING_H
