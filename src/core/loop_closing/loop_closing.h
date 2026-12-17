//
// Created by xiang on 25-4-21.
//

#ifndef LIGHTNING_LOOP_CLOSING_H
#define LIGHTNING_LOOP_CLOSING_H

#include <mutex>
#include <set>
#include <utility>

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

        bool verbose_ = true;       // 输出调试信息
        bool online_mode_ = false;  // 切换离线-在线模式

        int loop_kf_gap_ = 20;       // 每隔多少个关键帧检查一次
        int loop_retry_kf_gap_ = 5;  // Bounded retry after unsuccessful registration
        int min_id_interval_ = 20;   // 被检查的关键帧ID间隔
        int closest_id_th_ = 50;     // 历史关键帧与当前帧的ID间隔
        double max_range_ = 30.0;    // 候选帧的最大距离
        double ndt_score_th_ = 0.6;  // ndt位姿分值

        /// 图优化权重
        double motion_trans_noise_ = 0.05;              // 关键帧相对位移噪声 (m)
        double motion_rot_noise_ = 0.3 * M_PI / 180.0;  // 关键帧相对旋转噪声 (rad)

        double loop_trans_noise_ = 0.25;              // 回环位移噪声 (m)
        double loop_rot_noise_ = 1.5 * M_PI / 180.0;  // 回环旋转噪声 (rad)

        // 6-DoF chi-squared robust threshold: redescending Cauchy delta = 3.5 (d^2 = 12.25 ≈ chi2_6(0.95)),
        // outlier chi2 gate = 25.0 (> chi2_6(0.999) = 22.46).
        double rk_loop_th_ = 3.5;
        double loop_outlier_chi2_th_ = 25.0;

        // Geometric verification thresholds after coarse-to-fine NDT + fine GICP
        double min_overlap_ratio_ = 0.65;
        double max_inlier_rmse_ = 0.30;
        double max_aligned_origin_dist_ = 20.0;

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
    /// Final full-convergence global pose-graph refinement before map export.
    void Finalize();

    /// 如果检测到新地回环并发生了优化，则调用回调
    using LoopClosedCallback = std::function<void()>;
    void SetLoopClosedCB(LoopClosedCallback cb) { loop_cb_ = cb; }

    using BackpressureFn = std::function<bool()>;
    void SetBackpressureFn(BackpressureFn fn) { backpressure_fn_ = std::move(fn); }
    bool ShouldYieldForBackpressure() const { return backpressure_fn_ && backpressure_fn_(); }

   protected:
    void HandleKF(Keyframe::Ptr kf);

    void DetectLoopCandidates();

    /// 计算回环候选位姿
    void ComputeLoopCandidates();

    /// 计算单个回环候选
    void ComputeForCandidate(LoopCandidate& c);

    /// 优化位姿
    void PoseOptimization(bool skip_periodic_opt = false);

    Options options_;

    Keyframe::Ptr last_kf_ = nullptr;
    Keyframe::Ptr last_loop_kf_ = nullptr;
    Keyframe::Ptr last_attempt_kf_ = nullptr;
    Keyframe::Ptr cur_kf_ = nullptr;
    std::vector<Keyframe::Ptr> all_keyframes_;
    std::vector<LoopCandidate> candidates_;

    AsyncMessageProcess<Keyframe::Ptr> kf_thread_;
    std::mutex graph_mutex_;  // serializes HandleKF (worker thread) and Finalize (map-save caller)

    std::shared_ptr<miao::Optimizer> optimizer_ = nullptr;

    Mat6d info_motion_ = Mat6d::Identity();  // 关键帧间的运动信息阵
    Mat6d info_loops_ = Mat6d::Identity();   // 回环帧的信息矩阵

    std::vector<std::shared_ptr<miao::VertexSE3>> kf_vert_;
    std::vector<std::shared_ptr<miao::EdgeSE3>> edge_loops_;
    std::vector<double> cumulative_path_len_;
    std::set<std::pair<uint64_t, uint64_t>> added_loop_pairs_;

    LoopClosedCallback loop_cb_;
    BackpressureFn backpressure_fn_;
    bool deferred_loop_check_ = false;
    int periodic_opt_counter_ = 0;
};

}  // namespace lightning

#endif  // LIGHTNING_LOOP_CLOSING_H
