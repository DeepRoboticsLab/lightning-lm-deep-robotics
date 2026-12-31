//
// Created by xiang on 25-4-21.
//

#ifndef LIGHTNING_LOOP_CLOSING_H
#define LIGHTNING_LOOP_CLOSING_H

#include <mutex>
#include <unordered_map>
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
        int loop_retry_kf_gap_ = 2;  // Bounded retry after unsuccessful registration
        int min_id_interval_ = 20;   // 被检查的关键帧ID间隔
        int closest_id_th_ = 50;     // 历史关键帧与当前帧的ID间隔
        double max_range_ = 30.0;    // 候选帧的最大距离
        double ndt_score_th_ = 0.6;  // ndt位姿分值

        /// 图优化权重
        double motion_trans_noise_ = 0.05;               // 洁净步位移噪声（保持刚性尺度，避免拉长长直路段）
        double motion_rot_noise_ = 0.35 * M_PI / 180.0;  // 洁净步旋转噪声

        double loop_trans_noise_ = 0.035;                // 位移权重
        double loop_rot_noise_ = 0.25 * M_PI / 180.0;    // 旋转权重

        double rk_loop_th_ = 25.0;  // 6-DoF 回环卡方检验阈值
        double gicp_max_corr_dist_ = 1.2;
        double loop_min_overlap_ = 0.62;
        double loop_max_rmse_ = 0.25;
        double loop_max_corr_trans_ = 22.0;
        double loop_max_corr_rot_deg_ = 8.0;
        double loop_max_rel_dist_ = 10.0;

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
    void FinalizeOptimization();

    /// 如果检测到新地回环并发生了优化，则调用回调
    using LoopClosedCallback = std::function<void()>;
    void SetLoopClosedCB(LoopClosedCallback cb) { loop_cb_ = cb; }

    /// Sensor-queue backpressure hook: returns true when front-end backlog is high.
    using BackpressureCallback = std::function<bool()>;
    void SetBackpressureCB(BackpressureCallback cb) { backpressure_cb_ = std::move(cb); }

   protected:
    void HandleKF(Keyframe::Ptr kf);

    double ComputeGraphArcDistance(int id1, int id2) const;

    void DetectLoopCandidates();

    /// 计算回环候选位姿
    void ComputeLoopCandidates();

    /// 计算单个回环候选
    void ComputeForCandidate(LoopCandidate& c);

    /// 位姿优化
    void PoseOptimization();

    /// 局部多帧跳过里程计的 GICP 几何约束（桥接冲击/楼梯/转角处的单步 LIO 误差）
    void AddSkipOdometryGICP();

    /// 回环后的局部走廊重访约束加密
    void DensifyRevisitConstraints(bool fine_polish_only = false);

    /// 离线多关键帧 BALM2 平面 Bundle Adjustment 联合精化
    void RefineMapWithPlanarBA();

    Options options_;

    Keyframe::Ptr last_kf_ = nullptr;
    Keyframe::Ptr last_loop_kf_ = nullptr;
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
    std::vector<std::shared_ptr<miao::EdgeSE3>> edge_odom_;
    std::vector<std::shared_ptr<miao::EdgeSE3>> edge_skip_;
    std::vector<double> odom_cum_arc_;
    std::unordered_map<uint64_t, double> loop_cand_quality_;
    bool lc_priority_lowered_ = false;

    std::mutex graph_mtx_;
    LoopClosedCallback loop_cb_;
    BackpressureCallback backpressure_cb_;
};

}  // namespace lightning

#endif  // LIGHTNING_LOOP_CLOSING_H
