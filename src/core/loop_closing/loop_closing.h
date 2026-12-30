//
// Created by xiang on 25-4-21.
//

#ifndef LIGHTNING_LOOP_CLOSING_H
#define LIGHTNING_LOOP_CLOSING_H

#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "utils/async_message_process.h"

#include "core/graph/optimizer.h"
#include "core/types/edge_se3.h"

#include <fstream>
#include <set>
#include <mutex>
#include <string>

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
        double motion_trans_noise_ = 0.1;               // 位移权重
        double motion_rot_noise_ = 3.0 * M_PI / 180.0;  // 旋转权重

        double loop_trans_noise_ = 0.2;               // 位移权重
        double loop_rot_noise_ = 3.0 * M_PI / 180.0;  // 旋转权重

        double rk_loop_th_ = 5.2 / 5;  // 回环的RK阈值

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

    /// Final batch optimization after online mapping (before SaveMap).
    void RunFinalOptimization();
    void RunSurfaceFinal();
    void RunRejectedQueueFinal();
    /// Apply the optional height-consistency constraint AFTER all loop acceptance
    /// and final loop optimization have finished with the default (unconstrained)
    /// loop geometry. This keeps loop detection/validation independent of z=0.
    void ApplyHeightConsistency();
    void RunOnlineWindowOptimization(int trigger_id, size_t new_edge_start = 0, bool do_outlier = false);

    /// 如果检测到新地回环并发生了优化，则调用回调
    using LoopClosedCallback = std::function<void()>;
    void SetLoopClosedCB(LoopClosedCallback cb) { loop_cb_ = cb; }

   protected:
    void HandleKF(Keyframe::Ptr kf);

    void DetectLoopCandidates();

    /// 计算回环候选位姿
    void ComputeLoopCandidates();

    /// 计算单个回环候选
    void ComputeForCandidate(LoopCandidate& c);

    /// 优化位姿
    void PoseOptimization();
    void ValidateSchemeQueueTail();

    Options options_;

    Keyframe::Ptr last_kf_ = nullptr;
    Keyframe::Ptr last_loop_kf_ = nullptr;
    Keyframe::Ptr last_attempt_kf_ = nullptr;
    Keyframe::Ptr cur_kf_ = nullptr;
    std::vector<Keyframe::Ptr> all_keyframes_;
    std::vector<LoopCandidate> candidates_;

    AsyncMessageProcess<Keyframe::Ptr> kf_thread_;
    bool kf_thread_started_ = false;
    bool async_loop_ = true;   // L27 default: offline runs HandleKF in kf_thread_

    std::shared_ptr<miao::Optimizer> optimizer_ = nullptr;

    Mat6d info_motion_ = Mat6d::Identity();  // 关键帧间的运动信息阵
    Mat6d info_loops_ = Mat6d::Identity();   // 回环帧的信息矩阵

    std::vector<std::shared_ptr<miao::VertexSE3>> kf_vert_;
    std::vector<std::shared_ptr<miao::EdgeSE3>> edge_loops_;

    // Loop edges accepted by RunRejectedQueueFinal(), kept for the optional
    // post-final height-consistency solve (they live in its local optimizer).
    struct HeightFinalLoopEdge {
        int a = -1;
        int q = -1;
        SE3 measurement;
        Mat6d information = Mat6d::Identity();
    };
    std::vector<HeightFinalLoopEdge> final_queue_height_edges_;

    LoopClosedCallback loop_cb_;

    // L0 all-keyframe loop matching diagnostics.
    bool diag_allkf_ = false;
    bool diag_shadow_ = false;
    std::string diag_csv_path_;
    std::ofstream diag_csv_;
    int diag_last_raw_ = 0;

    // L0 queue scheme: age>100, anchor gap>=10, score>0.6; queue3/cooldown5.
    struct SchemeQueueEntry {
        int query_id = -1;
        std::vector<LoopCandidate> candidates;
    };
    struct FinalQueueTrial {
        LoopCandidate c;
        SE3 gicp_T;
        bool has_gicp_T = false;
        bool gicp_converged = false;
        double gicp_inlier = 0.0, gicp_median = 1e9, gicp_p90 = 1e9;
        bool gicp_ok = false;
        bool tried = false;
        bool pass = false;
        int slot = -1;
    };
    struct FinalQueueRecord {
        int trigger_kf = -1;
        int span = 0;
        std::vector<int> frames;
        std::vector<FinalQueueTrial> trials;
        int chosen_q = -1;
        int accepted_edges = 0;
    };
    bool scheme_enabled_ = true;
    int scheme_queue_len_ = 3;
    int scheme_cooldown_kf_ = 20;        // cooldown after ACCEPTED online loop
    int scheme_reject_cooldown_kf_ = 5;  // cooldown after anchor=0 or REJECTED trigger
    double scheme_span_thresh_ = 4.5;
    int scheme_min_anchor_age_ = 100;
    int scheme_min_anchor_gap_ = 10;
    double scheme_score_th_ = 0.6;
    double scheme_gicp_inlier_ = 0.3;
    double scheme_gicp_median_ = 0.5;
    double scheme_gicp_p90_ = 3.0;  // online GICP p90 gate (m); final has its own max_p90
    double scheme_chi2_th_ = 1.04;
    bool scheme_direct_top2_ = false;
    bool scheme_bypass_outlier_ = false;
    bool scheme_gicp_and_ = true;
    bool scheme_event_quality_ = false;
    bool scheme_edge_weight_ = false;
    bool scheme_direct_full_weight_ = false;
    bool scheme_direct_full_ndt_ = false;
    bool scheme_queue_backtrack_ = true;
    bool scheme_backtrack_head_first_ = false;
    bool scheme_res_gate_ = false;
    bool scheme_backend_weight_ = false;
    bool scheme_no_raw_chi2_gate_ = true;
    bool scheme_enqueue_count1_ = true;
    bool scheme_reject_weight_ = false;
    bool scheme_queue_fallback_weight_ = false;
    double scheme_queue_fallback_wmax_ = 1.0;
    bool scheme_queue_fallback_chi2_ = false;
    std::vector<double> ndt_resolutions_{30.0, 10.0, 5.0, 2.0, 1.0};
    double ndt_coarse_step_ = 2.0;
    int ndt_coarse_iterations_ = 100;
    double scheme_res_t_max_ = 12.0;
    double scheme_res_r_max_ = 22.0;
    double scheme_edge_chi2_ref_ = 300.0;
    double scheme_quality_low_ = 0.30;
    double scheme_quality_high_ = 0.60;
    std::set<const miao::EdgeSE3*> scheme_trusted_edges_;
    std::set<int> scheme_selected_queries_;
    std::vector<LoopCandidate> scheme_history_edges_;
    std::vector<double> scheme_edge_gicp_q_;
    int online_window_kf_ = 0;
    bool final_opt_enabled_ = true;
    bool final_surface_enabled_ = false;
    bool final_queue_verify_enabled_ = true;
    std::vector<FinalQueueRecord> scheme_queue_records_;
    int final_surface_tail_n_ = 25;
    int final_surface_tail_topk_ = 2;
    double final_surface_res_t_max_ = 20.0;
    double final_surface_res_r_max_ = 60.0;
    double final_surface_max_dt_ = 0.85;
    double final_surface_max_dr_deg_ = 2.5;
    int final_tail_n_ = 12;
    int final_tail_top_k_ = 2;
    double final_tail_res_t_max_ = 20.0;
    double final_tail_res_r_max_ = 60.0;
    std::vector<SchemeQueueEntry> scheme_queue_;
    int scheme_next_detect_kf_ = 0;
    bool scheme_continuous_ = false;
};

}  // namespace lightning

#endif  // LIGHTNING_LOOP_CLOSING_H
