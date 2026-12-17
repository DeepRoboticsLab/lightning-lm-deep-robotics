//
// Created by xiang on 25-4-21.
//

#ifndef LIGHTNING_LOOP_CLOSING_H
#define LIGHTNING_LOOP_CLOSING_H

#include <chrono>
#include <functional>
#include <set>
#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "utils/async_message_process.h"

#include "core/graph/optimizer.h"
#include "core/types/edge_se3.h"

namespace lightning {

/**
 * 基于grid ndt的回环检测
 */
class LoopClosing {
   public:
    struct Options {
        Options() {}

        std::function<double()> sensor_wait_ms_;
        bool verbose_ = true;       // 输出调试信息
        bool online_mode_ = false;  // 切换离线-在线模式

        int loop_kf_gap_ = 20;       // 每隔多少个关键帧检查一次
        int loop_retry_kf_gap_ = 5;  // Bounded retry after unsuccessful registration
        int min_id_interval_ = 20;   // 被检查的关键帧ID间隔
        int closest_id_th_ = 50;     // 历史关键帧与当前帧的ID间隔
        double max_range_ = 30.0;    // 候选帧的最大距离
        double ndt_score_th_ = 0.6;  // ndt位姿分值

        /// 图优化权重 (full 6-DoF inertial-LIO covariance: gravity constrains roll/pitch tighter than yaw)
        double motion_trans_noise_ = 0.08;                 // horizontal odometry translation sigma (m)
        double motion_trans_z_noise_ = 0.15;               // vertical odometry translation sigma (m)
        double motion_rp_noise_ = 0.20 * M_PI / 180.0;     // gravity-anchored roll/pitch sigma (rad)
        double motion_rot_noise_ = 0.75 * M_PI / 180.0;    // yaw odometry sigma (rad)

        double loop_trans_noise_ = 0.15;                   // loop translation sigma (m)
        double loop_rp_noise_ = 0.8 * M_PI / 180.0;        // loop roll/pitch sigma (rad)
        double loop_rot_noise_ = 1.5 * M_PI / 180.0;       // loop yaw sigma (rad)

        double rk_loop_th_ = 4.5;  // Huber robust kernel delta (sqrt chi2 units)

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
    void Finalize();

    /// 如果检测到新地回环并发生了优化，则调用回调
    using LoopClosedCallback = std::function<void()>;
    void SetLoopClosedCB(LoopClosedCallback cb) { loop_cb_ = cb; }

   protected:
    void HandleKF(Keyframe::Ptr kf);

    void DetectLoopCandidates();

    /// 计算回环候选位姿
    void ComputeLoopCandidates();

    /// 计算单个回环候选
    void ComputeForCandidate(LoopCandidate& c, const SE3* seed = nullptr);

    /// 优化位姿
    void PoseOptimization();
    void ApplyLoopConstraints(uint64_t query_id);
    void RefineDeferredLoops();
    void VerifyPendingRevisit();
    bool StopRegistration();
    bool Live() const { return options_.online_mode_ && !refining_; }

    using Clock = std::chrono::steady_clock;
    Clock::time_point deadline_ = Clock::time_point::max();
    std::set<std::pair<uint64_t, uint64_t>> deferred_;
    bool refining_ = false;
    bool backlogged_ = false;
    int threads_ = 1;

    double ComputeActiveQuadraticChi2() const;
    bool FindConsistentPendingPeer(const LoopCandidate& c, LoopCandidate* matched_peer) const;
    void SyncSubKeyframePoses();

    Options options_;

    Keyframe::Ptr last_kf_ = nullptr;
    Keyframe::Ptr last_loop_kf_ = nullptr;
    Keyframe::Ptr last_attempt_kf_ = nullptr;
    Keyframe::Ptr cur_kf_ = nullptr;
    std::vector<Keyframe::Ptr> all_keyframes_;         // backbone keyframes indexed by GetGraphID()
    std::vector<Keyframe::Ptr> trajectory_keyframes_;  // all keyframes (backbone + attitude sub-keyframes)
    std::vector<double> cum_path_len_;
    std::vector<LoopCandidate> candidates_;
    std::vector<LoopCandidate> pending_loops_;

    AsyncMessageProcess<Keyframe::Ptr> kf_thread_;

    std::shared_ptr<miao::Optimizer> optimizer_ = nullptr;

    Mat6d info_motion_ = Mat6d::Identity();  // 关键帧间的运动信息阵
    Mat6d info_loops_ = Mat6d::Identity();   // 回环帧的信息矩阵

    std::vector<std::shared_ptr<miao::VertexSE3>> kf_vert_;
    std::vector<std::shared_ptr<miao::EdgeSE3>> edge_odom_;
    std::vector<std::shared_ptr<miao::EdgeSE3>> edge_loops_;

    size_t finalized_kf_count_ = 0;
    LoopClosedCallback loop_cb_;
};

}  // namespace lightning

#endif  // LIGHTNING_LOOP_CLOSING_H
