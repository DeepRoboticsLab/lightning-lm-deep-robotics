//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <vector>
#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "utils/pointcloud_utils.h"

#include <pcl/common/transforms.h>
#include <pcl/registration/ndt.h>

#include "core/opti_algo/algo_select.h"
#include "core/robust_kernel/cauchy.h"
#include "core/types/edge_se3.h"
#include "core/types/edge_se3_height_prior.h"
#include "core/loop_closing/L0_pc_loop_refiner.h"
#include "core/loop_closing/revisit_surface_final.h"
#include "core/loop_closing/rejected_queue_final.h"
#include "core/types/vertex_se3.h"
#include "io/yaml_io.h"

namespace lightning {

LoopClosing::~LoopClosing() {
    if (diag_csv_.is_open()) diag_csv_.close();
    if (kf_thread_started_) {
        kf_thread_.Quit();
    }
}

void LoopClosing::Init(const std::string yaml_path) {
    /// setup miao
    miao::OptimizerConfig config(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                 miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    config.incremental_mode_ = true;
    config.parallel_ = false;  // L27 default: serial miao for async loop closing
    if (const char* v = std::getenv("LIGHTNING_MIAO_PARALLEL")) {
        config.parallel_ = (std::atoi(v) != 0);
    }
    LOG(INFO) << "miao parallel_=" << config.parallel_ << " (default L27=false; env override allowed)";
    optimizer_ = miao::SetupOptimizer<6, 3>(config);

    info_motion_.setIdentity();
    info_motion_.block<3, 3>(0, 0) =
        Mat3d::Identity() * 1.0 / (options_.motion_trans_noise_ * options_.motion_trans_noise_);
    info_motion_.block<3, 3>(3, 3) =
        Mat3d::Identity() * 1.0 / (options_.motion_rot_noise_ * options_.motion_rot_noise_);

    info_loops_.setIdentity();
    info_loops_.block<3, 3>(0, 0) = Mat3d::Identity() * 1.0 / (options_.loop_trans_noise_ * options_.loop_trans_noise_);
    info_loops_.block<3, 3>(3, 3) = Mat3d::Identity() * 1.0 / (options_.loop_rot_noise_ * options_.loop_rot_noise_);
    // Optional per-axis Z translation scaling for loop information. Set
    // LIGHTNING_LOOP_Z_TRANS_WEIGHT=0 to exclude dz from all loop chi2 terms
    // (raw/candidate/post-opt/IRLS); X/Y translation and all rotations remain.
    // Odometry Z is kept by default so z-translation stays constrained.
    double loop_z_trans_weight = 1.0, motion_z_trans_weight = 1.0;
    if (const char* v = std::getenv("LIGHTNING_LOOP_Z_TRANS_WEIGHT")) loop_z_trans_weight = std::max(0.0, std::atof(v));
    if (const char* v = std::getenv("LIGHTNING_MOTION_Z_TRANS_WEIGHT")) motion_z_trans_weight = std::max(0.0, std::atof(v));
    info_loops_(2, 2) *= loop_z_trans_weight;
    info_motion_(2, 2) *= motion_z_trans_weight;
    LOG(INFO) << "INFO_Z_TRANS_WEIGHT loop=" << loop_z_trans_weight
              << " motion=" << motion_z_trans_weight
              << " loop_trans_xy=" << info_loops_(0, 0) << " loop_trans_z=" << info_loops_(2, 2)
              << " loop_rot_xyz=" << info_loops_(3, 3)
              << " motion_trans_z=" << info_motion_(2, 2);

    if (!yaml_path.empty()) {
        YAML_IO yaml(yaml_path);

        options_.loop_kf_gap_ = yaml.GetValue<int>("loop_closing", "loop_kf_gap");
        options_.loop_retry_kf_gap_ =
            YAML::LoadFile(yaml_path)["loop_closing"]["loop_retry_kf_gap"].as<int>(5);
        if (options_.loop_retry_kf_gap_ < 0) throw std::invalid_argument("loop_retry_kf_gap must be non-negative");
        options_.min_id_interval_ = yaml.GetValue<int>("loop_closing", "min_id_interval");
        options_.closest_id_th_ = yaml.GetValue<int>("loop_closing", "closest_id_th");
        options_.max_range_ = yaml.GetValue<double>("loop_closing", "max_range");
        options_.ndt_score_th_ = yaml.GetValue<double>("loop_closing", "ndt_score_th");
        options_.with_height_ = yaml.GetValue<bool>("loop_closing", "with_height");
        options_.optimize_on_every_keyframe_ =
            YAML::LoadFile(yaml_path)["loop_closing"]["optimize_on_every_keyframe"].as<bool>(true);
    }

    // L0 diagnostic overrides (non-invasive; only set via env).
    if (const char* v = std::getenv("LIGHTNING_L0_LOOP_GAP")) options_.loop_kf_gap_ = std::atoi(v);
    if (const char* v = std::getenv("LIGHTNING_L0_RETRY_GAP")) options_.loop_retry_kf_gap_ = std::atoi(v);
    if (const char* v = std::getenv("LIGHTNING_L0_MIN_ID_INTERVAL")) options_.min_id_interval_ = std::atoi(v);
    if (const char* v = std::getenv("LIGHTNING_L0_CLOSEST_ID_TH")) options_.closest_id_th_ = std::atoi(v);
    if (const char* v = std::getenv("LIGHTNING_L0_MAX_RANGE")) options_.max_range_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_DIAG")) diag_allkf_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_SHADOW")) diag_shadow_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_DIAG_CSV")) diag_csv_path_ = v;
    if (diag_allkf_ && !diag_csv_path_.empty()) {
        diag_csv_.open(diag_csv_path_, std::ios::out | std::ios::trunc);
        if (diag_csv_.is_open()) {
            diag_csv_ << "query_kf,anchor_kf,id_gap,xy_dist_m,query_candidate_count,anchor_rank,"
                         "ndt_score,ndt_score_th,res_t_m,res_r_deg,res_rx_deg,res_ry_deg,res_rz_deg,"
                         "dt_x_m,dt_y_m,dt_z_m,chi2_l0,chi2_so3,chi2_trans,chi2_rot,"
                         "odom_t_m,odom_r_deg,diag_valid,shadow_mode\n";
            diag_csv_.flush();
        } else {
            LOG(WARNING) << "L0_DIAG failed to open csv: " << diag_csv_path_;
        }
    }
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_SCHEME")) scheme_enabled_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_LEN")) scheme_queue_len_ = std::max(1, std::atoi(v));
    if (const char* v = std::getenv("LIGHTNING_L0_COOLDOWN_KF")) scheme_cooldown_kf_ = std::max(0, std::atoi(v));
    if (const char* v = std::getenv("LIGHTNING_L0_REJECT_COOLDOWN_KF")) scheme_reject_cooldown_kf_ = std::max(0, std::atoi(v));
    if (const char* v = std::getenv("LIGHTNING_L0_SPAN_THRESH")) scheme_span_thresh_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_MIN_ANCHOR_AGE")) scheme_min_anchor_age_ = std::atoi(v);
    if (const char* v = std::getenv("LIGHTNING_L0_MIN_ANCHOR_GAP")) scheme_min_anchor_gap_ = std::max(0, std::atoi(v));
    if (const char* v = std::getenv("LIGHTNING_L0_SCORE_TH")) scheme_score_th_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_GICP_INLIER")) scheme_gicp_inlier_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_GICP_MEDIAN")) scheme_gicp_median_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_GICP_P90")) scheme_gicp_p90_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_CHI2_TH")) scheme_chi2_th_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_DIRECT_TOP2")) scheme_direct_top2_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_BYPASS_OUTLIER")) scheme_bypass_outlier_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_EVENT_QUALITY")) scheme_event_quality_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_GICP_AND")) scheme_gicp_and_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_EDGE_WEIGHT")) scheme_edge_weight_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_DIRECT_FULL_WEIGHT")) scheme_direct_full_weight_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_DIRECT_FULL_NDT")) scheme_direct_full_ndt_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_BACKTRACK")) scheme_queue_backtrack_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_HEAD_FIRST")) scheme_backtrack_head_first_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_EDGE_RES_GATE")) scheme_res_gate_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_EDGE_RES_T_MAX")) scheme_res_t_max_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_EDGE_RES_R_MAX")) scheme_res_r_max_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_BACKEND_WEIGHT")) scheme_backend_weight_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_NO_RAW_CHI2_GATE")) scheme_no_raw_chi2_gate_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_ENQUEUE_COUNT1")) scheme_enqueue_count1_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_REJECT_WEIGHT")) scheme_reject_weight_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_FALLBACK")) scheme_queue_fallback_weight_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_FALLBACK_WMAX")) {
        scheme_queue_fallback_wmax_ = std::max(1e-4, std::min(1.0, std::atof(v)));
    }
    if (const char* v = std::getenv("LIGHTNING_L0_QUEUE_FALLBACK_CHI2")) scheme_queue_fallback_chi2_ = std::atoi(v) > 0;
    ndt_resolutions_.clear();
    if (const char* v = std::getenv("LIGHTNING_NDT_RESOLUTIONS")) {
        std::stringstream ss(v); std::string tok;
        while (std::getline(ss, tok, ',')) {
            try { const double r = std::stod(tok); if (r > 0.0) ndt_resolutions_.push_back(r); } catch (...) {}
        }
    }
    if (ndt_resolutions_.empty()) ndt_resolutions_ = {30.0, 10.0, 5.0, 2.0, 1.0};
    if (const char* v = std::getenv("LIGHTNING_NDT_COARSE_STEP")) ndt_coarse_step_ = std::max(0.05, std::atof(v));
    if (const char* v = std::getenv("LIGHTNING_NDT_COARSE_ITERS")) ndt_coarse_iterations_ = std::max(1, std::atoi(v));
    {
        std::stringstream res_ss;
        for (size_t i = 0; i < ndt_resolutions_.size(); ++i) res_ss << (i ? "," : "") << ndt_resolutions_[i];
        LOG(INFO) << "NDT resolutions (m): " << res_ss.str() << " coarse_step=" << ndt_coarse_step_
                  << " coarse_iters=" << ndt_coarse_iterations_;
    }
    if (const char* v = std::getenv("LIGHTNING_ONLINE_WINDOW_KF")) online_window_kf_ = std::max(0, std::atoi(v));
    if (const char* v = std::getenv("LIGHTNING_FINAL_OPT")) final_opt_enabled_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_FINAL_SURFACE")) final_surface_enabled_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_VERIFY")) final_queue_verify_enabled_ = std::atoi(v) > 0;
    if (const char* v = std::getenv("LIGHTNING_FINAL_SURFACE_TAIL_N")) final_surface_tail_n_ = std::max(0, std::atoi(v));
    if (const char* v = std::getenv("LIGHTNING_FINAL_SURFACE_TAIL_TOPK")) final_surface_tail_topk_ = std::max(1, std::atoi(v));
    if (const char* v = std::getenv("LIGHTNING_FINAL_SURFACE_RES_T_MAX")) final_surface_res_t_max_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_SURFACE_RES_R_MAX")) final_surface_res_r_max_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_SURFACE_MAX_DT")) final_surface_max_dt_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_SURFACE_MAX_DR")) final_surface_max_dr_deg_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_TAIL_N")) final_tail_n_ = std::max(0, std::atoi(v));
    if (const char* v = std::getenv("LIGHTNING_FINAL_TAIL_TOPK")) final_tail_top_k_ = std::max(1, std::atoi(v));
    if (const char* v = std::getenv("LIGHTNING_FINAL_TAIL_RES_T_MAX")) final_tail_res_t_max_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_TAIL_RES_R_MAX")) final_tail_res_r_max_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_EDGE_CHI2_REF")) scheme_edge_chi2_ref_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_Q_LOW")) scheme_quality_low_ = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_L0_Q_HIGH")) scheme_quality_high_ = std::atof(v);
    if (scheme_enabled_) options_.ndt_score_th_ = scheme_score_th_;
    if (scheme_enabled_) {
        LOG(INFO) << "L0_QUEUE_SCHEME enabled=1 queue_len=" << scheme_queue_len_
                  << " cooldown_kf=" << scheme_cooldown_kf_ << " span_thresh=" << scheme_span_thresh_
                  << " min_anchor_age=" << scheme_min_anchor_age_ << " min_anchor_gap=" << scheme_min_anchor_gap_
                  << " score_th=" << scheme_score_th_
                  << " gicp_inlier>=" << scheme_gicp_inlier_ << " gicp_median<=" << scheme_gicp_median_
                  << " gicp_p90<=" << scheme_gicp_p90_
                  << " chi2_th<" << scheme_chi2_th_ << " forced=OFF"
                  << " direct_top2=" << scheme_direct_top2_
                  << " bypass_outlier=" << scheme_bypass_outlier_
                  << " event_quality=" << scheme_event_quality_
                  << " Q_low=" << scheme_quality_low_ << " Q_high=" << scheme_quality_high_
                  << " gicp_and=" << scheme_gicp_and_
                  << " edge_weight=" << scheme_edge_weight_ << " direct_full_weight=" << scheme_direct_full_weight_
                  << " direct_full_ndt=" << scheme_direct_full_ndt_
                  << " queue_backtrack=" << scheme_queue_backtrack_
                  << " backtrack_head_first=" << scheme_backtrack_head_first_
                  << " res_gate=" << scheme_res_gate_ << " res_t_max=" << scheme_res_t_max_
                  << " res_r_max=" << scheme_res_r_max_
                  << " backend_weight=" << scheme_backend_weight_
                  << " no_raw_chi2_gate=" << scheme_no_raw_chi2_gate_
                  << " enqueue_count1=" << scheme_enqueue_count1_
                  << " reject_weight=" << scheme_reject_weight_
                  << " queue_fallback=" << scheme_queue_fallback_weight_
                  << " queue_fallback_wmax=" << scheme_queue_fallback_wmax_
                  << " queue_fallback_chi2=" << scheme_queue_fallback_chi2_
                  << " online_window_kf=" << online_window_kf_
                  << " final_opt=" << final_opt_enabled_ << " final_surface=" << final_surface_enabled_
                  << " final_queue_verify=" << final_queue_verify_enabled_
                  << " final_surface_tail_n=" << final_surface_tail_n_
                  << " final_surface_tail_topk=" << final_surface_tail_topk_
                  << " final_surface_res_t_max=" << final_surface_res_t_max_
                  << " final_surface_res_r_max=" << final_surface_res_r_max_
                  << " final_tail_n=" << final_tail_n_
                  << " final_tail_topk=" << final_tail_top_k_
                  << " final_tail_res_t_max=" << final_tail_res_t_max_
                  << " final_tail_res_r_max=" << final_tail_res_r_max_
                  << " chi2_ref=" << scheme_edge_chi2_ref_;
    }
    LOG(INFO) << "L0_DIAG enabled=" << diag_allkf_ << " shadow=" << diag_shadow_
              << " loop_gap=" << options_.loop_kf_gap_ << " retry_gap=" << options_.loop_retry_kf_gap_
              << " min_id_interval=" << options_.min_id_interval_ << " closest_id_th=" << options_.closest_id_th_
              << " max_range=" << options_.max_range_ << " ndt_score_th=" << options_.ndt_score_th_
              << " csv=" << diag_csv_path_;

    if (const char* v = std::getenv("LIGHTNING_LOOP_ASYNC")) async_loop_ = (std::atoi(v) != 0);
    if (options_.online_mode_ || async_loop_) {
        LOG(INFO) << "loop closing module is running in online mode=" << options_.online_mode_
                  << " async_loop=" << async_loop_ << " (kf_thread)";
        kf_thread_.SetProcFunc([this](Keyframe::Ptr kf) { HandleKF(kf); });
        kf_thread_.SetName("handle loop closure");
        kf_thread_.SetMaxSize(std::numeric_limits<size_t>::max());
        kf_thread_.Start();
        kf_thread_started_ = true;
    } else {
        LOG(INFO) << "loop closing module is running synchronously (no kf_thread)";
    }
}

void LoopClosing::AddKF(Keyframe::Ptr kf) {
    if (kf_thread_started_) {
        kf_thread_.AddMessage(kf);
    } else {
        HandleKF(kf);
    }
}

void LoopClosing::HandleKF(Keyframe::Ptr kf) {
    if (kf == last_kf_) {
        return;
    }

    // Async pipeline: new keyframes may have been created on the mapping thread while
    // the loop thread was finishing the previous trigger. Re-derive this keyframe's
    // opt pose from the last *committed* keyframe + LIO relative motion before any
    // detection/optimization, so pending keyframes after a loop correction are
    // re-anchored to the corrected tail instead of a stale pre-loop pose.
    if (kf_thread_started_ && last_kf_) {
        const SE3 lio_delta = last_kf_->GetLIOPose().inverse() * kf->GetLIOPose();
        kf->SetOptPose(last_kf_->GetOptPose() * lio_delta);
    }

    cur_kf_ = kf;
    all_keyframes_.emplace_back(kf);

    if (scheme_enabled_) {
        const int kid = static_cast<int>(cur_kf_->GetID());
        bool trigger_occurred = false;
        const size_t loop_edge_start_before = edge_loops_.size();
        const bool do_detect = (kid >= scheme_next_detect_kf_);
        if (do_detect) {
            DetectLoopCandidates();
            ComputeLoopCandidates();
            const int pass_count = static_cast<int>(candidates_.size());
            LOG(INFO) << "SCHEME_COUNT kf=" << kid << " detect=1 level_pass=" << pass_count
                      << " raw=" << diag_last_raw_ << " continuous_before=" << scheme_continuous_
                      << " queue=" << scheme_queue_.size() << " next_detect=" << scheme_next_detect_kf_;
            if (pass_count == 0) {
                scheme_queue_.clear();
                scheme_continuous_ = false;
                // anchor=0: clear queue and cool down 5 frames (user-specified L21
                // base cooldown; env LIGHTNING_L0_REJECT_COOLDOWN_KF, default 5).
                scheme_next_detect_kf_ = kid + scheme_reject_cooldown_kf_;
                candidates_.clear();
                LOG(INFO) << "SCHEME_COUNT_ZERO kf=" << kid << " -> clear_queue reject_cooldown_to=" << scheme_next_detect_kf_;
            } else if (pass_count == 1 && !scheme_enqueue_count1_) {
                // Original L03/L13 rule: do not enqueue a single-anchor pass.
                scheme_continuous_ = true;
                scheme_next_detect_kf_ = kid + 1;
                candidates_.clear();
                LOG(INFO) << "SCHEME_COUNT_ONE kf=" << kid << " -> not_enqueue continuous next=" << scheme_next_detect_kf_
                          << " queue_kept=" << scheme_queue_.size();
            } else {
                SchemeQueueEntry entry;
                entry.query_id = kid;
                entry.candidates = candidates_;
                scheme_queue_.push_back(std::move(entry));
                while (static_cast<int>(scheme_queue_.size()) > scheme_queue_len_) scheme_queue_.erase(scheme_queue_.begin());
                scheme_continuous_ = true;
                scheme_next_detect_kf_ = kid + 1;
                const bool span_ok = static_cast<double>(scheme_queue_.back().query_id - scheme_queue_.front().query_id) < scheme_span_thresh_;
                const bool trigger = static_cast<int>(scheme_queue_.size()) == scheme_queue_len_ && span_ok;
                LOG(INFO) << "SCHEME_ENQUEUE kf=" << kid << " queue=" << scheme_queue_.size()
                          << " head=" << scheme_queue_.front().query_id << " tail=" << scheme_queue_.back().query_id
                          << " span=" << (scheme_queue_.back().query_id - scheme_queue_.front().query_id)
                          << " trigger=" << (trigger ? 1 : 0);
                if (trigger) {
                    ValidateSchemeQueueTail();
                    const int accepted_edges_n = static_cast<int>(candidates_.size());
                    scheme_queue_.clear();
                    scheme_continuous_ = false;
                    // User-specified L21 cooldown: trigger -> online validation/processing;
                    // accepted loop => +20, rejected => +5. Acceptance is decided AFTER
                    // PoseOptimization/backend outlier (new Level0 loop edges), so keep a
                    // provisional next=kid+1 and set the real cooldown after PoseOptimization.
                    trigger_occurred = true;
                    scheme_next_detect_kf_ = kid + 1;
                    LOG(INFO) << "SCHEME_TRIGGER_DONE kf=" << kid << " accepted_edges=" << accepted_edges_n
                              << " -> pending_online_validation";
                } else {
                    candidates_.clear();
                }
            }
        } else {
            candidates_.clear();
        }
        if (diag_allkf_) {
            LOG(INFO) << "L0_DIAG_KF kf=" << cur_kf_->GetID()
                      << " raw_candidates=" << diag_last_raw_
                      << " pass_score=" << candidates_.size();
        }
        PoseOptimization();
        if (trigger_occurred) {
            bool online_accepted = false;
            for (size_t li = loop_edge_start_before; li < edge_loops_.size(); ++li) {
                if (edge_loops_[li] && edge_loops_[li]->Level() == 0) { online_accepted = true; break; }
            }
            scheme_next_detect_kf_ = kid + (online_accepted ? scheme_cooldown_kf_ : scheme_reject_cooldown_kf_);
            LOG(INFO) << "SCHEME_TRIGGER_RESULT kf=" << kid
                      << " online_accepted=" << (online_accepted ? 1 : 0)
                      << " revert=" << (online_accepted ? "no" : "online_rejected")
                      << " cooldown_to=" << scheme_next_detect_kf_
                      << " accepted_cooldown=" << scheme_cooldown_kf_
                      << " rejected_cooldown=" << scheme_reject_cooldown_kf_;
        }
        last_kf_ = kf;
        return;
    }

    // 检测回环候选
    DetectLoopCandidates();

    if (options_.verbose_) {
        LOG(INFO) << "lc: get kf " << cur_kf_->GetID() << " candi: " << candidates_.size();
    }

    // 计算回环位姿
    ComputeLoopCandidates();

    if (diag_allkf_) {
        LOG(INFO) << "L0_DIAG_KF kf=" << cur_kf_->GetID()
                  << " raw_candidates=" << diag_last_raw_
                  << " pass_score=" << candidates_.size();
    }
    if (diag_shadow_) {
        last_kf_ = kf;
        return;
    }

    // 位姿图优化
    PoseOptimization();

    last_kf_ = kf;
}

void LoopClosing::DetectLoopCandidates() {
    candidates_.clear();

    auto& kfs_mapping = all_keyframes_;
    Keyframe::Ptr check_first = nullptr;

    if (!scheme_enabled_) {
        if (last_loop_kf_ && (cur_kf_->GetID() - last_loop_kf_->GetID()) <= options_.loop_kf_gap_) {
            LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetID();
            return;
        }
        if (last_attempt_kf_ && cur_kf_->GetID() - last_attempt_kf_->GetID() < options_.loop_retry_kf_gap_) {
            return;
        }
    }

    int scheme_last_anchor = -1000000;
    for (auto kf : kfs_mapping) {
        const int aid = static_cast<int>(kf->GetID());
        const int qid = static_cast<int>(cur_kf_->GetID());
        if (scheme_enabled_) {
            // Scheme candidate requirements: age > 100 and candidate anchors separated >= 10.
            if (qid - aid <= scheme_min_anchor_age_) continue;
            if (scheme_last_anchor >= 0 && (aid - scheme_last_anchor) < scheme_min_anchor_gap_) continue;
        } else {
            if (check_first != nullptr && abs(int(kf->GetID() - check_first->GetID())) <= options_.min_id_interval_) {
                // 同条轨迹内，跳过一定的ID区间
                continue;
            }
            if (abs(int(kf->GetID() - cur_kf_->GetID())) < options_.closest_id_th_) {
                /// 在同一条轨迹中，如果间隔太近，就不考虑回环
                break;
            }
        }

        Vec3d dt = kf->GetOptPose().translation() - cur_kf_->GetOptPose().translation();
        double t2d = dt.head<2>().norm();  // x-y distance
        double range_th = options_.max_range_;

        if (t2d < range_th) {
            LoopCandidate c(kf->GetID(), cur_kf_->GetID());
            c.Tij_ = kf->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
            c.xy_dist_ = t2d;
            c.id_gap_ = static_cast<int>(cur_kf_->GetID() - kf->GetID());

            candidates_.emplace_back(c);
            if (scheme_enabled_) scheme_last_anchor = aid;
            else check_first = kf;
        }
    }

    if (!candidates_.empty()) {
        last_attempt_kf_ = cur_kf_;
    }

    if (options_.verbose_ && !candidates_.empty()) {
        LOG(INFO) << "lc candi: " << candidates_.size();
    }
}

void LoopClosing::ComputeLoopCandidates() {
    if (candidates_.empty()) {
        return;
    }

    // 执行计算 (OpenMP parallel when available; shadow diagnostic can be dense)
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic, 1)
#endif
    for (int ci = 0; ci < static_cast<int>(candidates_.size()); ++ci) {
        ComputeForCandidate(candidates_[ci]);
    }
    diag_last_raw_ = static_cast<int>(candidates_.size());
    if (diag_allkf_ && diag_csv_.is_open()) {
        std::vector<size_t> order(candidates_.size());
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            if (candidates_[a].ndt_score_ != candidates_[b].ndt_score_)
                return candidates_[a].ndt_score_ > candidates_[b].ndt_score_;
            return candidates_[a].idx1_ < candidates_[b].idx1_;
        });
        for (size_t r = 0; r < order.size(); ++r) {
            const auto& c = candidates_[order[r]];
            diag_csv_ << c.idx2_ << ',' << c.idx1_ << ',' << c.id_gap_ << ',' << c.xy_dist_ << ','
                      << candidates_.size() << ',' << (r + 1) << ',' << c.ndt_score_ << ','
                      << options_.ndt_score_th_ << ',' << c.res_t_ << ',' << c.res_r_deg_ << ','
                      << c.res_rx_deg_ << ',' << c.res_ry_deg_ << ',' << c.res_rz_deg_ << ','
                      << c.dt_x_ << ',' << c.dt_y_ << ',' << c.dt_z_ << ','
                      << c.chi2_l0_ << ',' << c.chi2_so3_ << ',' << c.chi2_trans_ << ',' << c.chi2_rot_ << ','
                      << c.odom_t_ << ',' << c.odom_r_deg_ << ',' << (c.diag_valid_ ? 1 : 0) << ','
                      << (diag_shadow_ ? 1 : 0) << '\n';
        }
        diag_csv_.flush();
    }

    // 保存成功的候选
    std::vector<LoopCandidate> succ_candidates;
    for (const auto& lc : candidates_) {
        LOG(INFO) << "candi " << lc.idx1_ << ", " << lc.idx2_ << " s: " << lc.ndt_score_;
        if (lc.ndt_score_ > options_.ndt_score_th_) {
            succ_candidates.emplace_back(lc);
        }
    }

    if (options_.verbose_) {
        LOG(INFO) << "success: " << succ_candidates.size() << "/" << candidates_.size();
    }

    candidates_.swap(succ_candidates);
}

void LoopClosing::ComputeForCandidate(lightning::LoopCandidate& c) {
    LOG(INFO) << "aligning " << c.idx1_ << " with " << c.idx2_;
    const int submap_idx_range = 40;
    auto kf1 = all_keyframes_.at(c.idx1_), kf2 = all_keyframes_.at(c.idx2_);

    auto build_submap = [this](int given_id, bool build_in_world) -> CloudPtr {
        CloudPtr submap(new PointCloudType);
        for (int idx = -submap_idx_range; idx < submap_idx_range; idx += 4) {
            int id = idx + given_id;
            if (id < 0 || id >= all_keyframes_.size()) {
                continue;
            }

            auto kf = all_keyframes_[id];
            CloudPtr cloud = kf->GetCloud();

            // RemoveGround(cloud, 0.1);

            if (cloud->empty()) {
                continue;
            }

            // 转到世界系下
            SE3 Twb = kf->GetLIOPose();

            if (!build_in_world) {
                Twb = all_keyframes_.at(given_id)->GetLIOPose().inverse() * Twb;
            }

            CloudPtr cloud_trans(new PointCloudType);
            pcl::transformPointCloud(*cloud, *cloud_trans, Twb.matrix());

            *submap += *cloud_trans;
        }
        return submap;
    };

    auto submap_kf1 = build_submap(kf1->GetID(), true);

    CloudPtr submap_kf2 = kf2->GetCloud();

    if (submap_kf1->empty() || submap_kf2->empty()) {
        c.ndt_score_ = 0;
        return;
    }

    Mat4f Tw2 = kf2->GetLIOPose().matrix().cast<float>();

    /// 不同分辨率下的匹配
    CloudPtr output(new PointCloudType);
    CloudPtr rough_map1, rough_map2;

    for (auto& r : ndt_resolutions_) {
        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        ndt.setTransformationEpsilon(0.05);
        const bool coarse = r > 10.0 + 1e-9;
        ndt.setStepSize(coarse ? ndt_coarse_step_ : 0.7);
        ndt.setMaximumIterations(coarse ? ndt_coarse_iterations_ : 40);

        ndt.setResolution(r);
        rough_map1 = VoxelGrid(submap_kf1, r * 0.1);
        rough_map2 = VoxelGrid(submap_kf2, r * 0.1);
        ndt.setInputTarget(rough_map1);
        ndt.setInputSource(rough_map2);

        ndt.align(*output, Tw2);
        Tw2 = ndt.getFinalTransformation();

        c.ndt_score_ = ndt.getTransformationProbability();
    }

    Mat4d T = Tw2.cast<double>();
    Quatd q(T.block<3, 3>(0, 0));
    q.normalize();
    Vec3d t = T.block<3, 1>(0, 3);

    c.Tij_ = kf1->GetLIOPose().inverse() * SE3(q, t);

    // Raw residual metrics against the current graph pose (in shadow mode the
    // graph pose is the LIO pose because loop updates are disabled).
    {
        const SE3 rel_opt = kf1->GetOptPose().inverse() * kf2->GetOptPose();
        const SE3 delta = c.Tij_.inverse() * rel_opt;
        Eigen::Matrix<double, 6, 1> err;
        err.head<3>() = delta.translation();
        err.tail<3>() = delta.so3().unit_quaternion().coeffs().head<3>();
        c.chi2_l0_ = err.dot(info_loops_ * err);
        const Vec3d rv = delta.so3().log();
        c.res_t_ = delta.translation().norm();
        c.dt_x_ = delta.translation().x();
        c.dt_y_ = delta.translation().y();
        c.dt_z_ = delta.translation().z();
        c.res_r_deg_ = rv.norm() * 180.0 / M_PI;
        c.res_rx_deg_ = rv.x() * 180.0 / M_PI;
        c.res_ry_deg_ = rv.y() * 180.0 / M_PI;
        c.res_rz_deg_ = rv.z() * 180.0 / M_PI;
        Eigen::Matrix<double, 6, 1> err_so3;
        err_so3.head<3>() = delta.translation();
        err_so3.tail<3>() = rv;
        c.chi2_so3_ = err_so3.dot(info_loops_ * err_so3);
        c.chi2_trans_ = c.dt_x_ * c.dt_x_ * info_loops_(0, 0) +
                        c.dt_y_ * c.dt_y_ * info_loops_(1, 1) +
                        c.dt_z_ * c.dt_z_ * info_loops_(2, 2);
        c.chi2_rot_ = rv.x() * rv.x() * info_loops_(3, 3) +
                      rv.y() * rv.y() * info_loops_(4, 4) +
                      rv.z() * rv.z() * info_loops_(5, 5);
        const SE3 odom = kf1->GetLIOPose().inverse() * kf2->GetLIOPose();
        c.odom_t_ = odom.translation().norm();
        c.odom_r_deg_ = odom.so3().log().norm() * 180.0 / M_PI;
        c.diag_valid_ = true;
    }

    // pcl::io::savePCDFileBinaryCompressed(
    //     "./data/lc_" + std::to_string(c.idx1_) + "_" + std::to_string(c.idx2_) + "_out.pcd", *output);
    // pcl::io::savePCDFileBinaryCompressed(
    //     "./data/lc_" + std::to_string(c.idx1_) + "_" + std::to_string(c.idx2_) + "_tgt.pcd", *rough_map1);
}


void LoopClosing::ValidateSchemeQueueTail() {
    if (scheme_queue_.empty()) {
        candidates_.clear();
        return;
    }
    const auto tail = scheme_queue_.back();
    FinalQueueRecord fqr;
    if (final_queue_verify_enabled_) {
        fqr.trigger_kf = tail.query_id;
        fqr.span = tail.query_id - scheme_queue_.front().query_id;
        for (const auto& en : scheme_queue_) {
            fqr.frames.push_back(en.query_id);
            for (const auto& c : en.candidates) {
                FinalQueueTrial tr;
                tr.c = c;
                fqr.trials.push_back(tr);
            }
        }
    }
    if (scheme_queue_backtrack_) {
        // Modified L03 query rule: queue full + span<4.5; search tail -> middle -> head.
        // First entry with at least one candidate passing the L03 gate is accepted;
        // stop immediately. If none passes, skip this queue.
        std::vector<LoopCandidate> accepted;
        int chosen_entry = -1;
        const int nq = static_cast<int>(scheme_queue_.size());
        for (int step = 0; step < nq; ++step) {
            const int qi = scheme_backtrack_head_first_ ? step : (nq - 1 - step);
            const auto& entry = scheme_queue_[qi];
            std::vector<LoopCandidate> entry_pass;
            for (const auto& c : entry.candidates) {
                const int a = static_cast<int>(c.idx1_), q = static_cast<int>(c.idx2_);
                const auto pc = l0_pc::RefineQueryToAnchor(all_keyframes_, q, a, c.Tij_, 5);
                const SE3 rel = all_keyframes_.at(a)->GetOptPose().inverse() * all_keyframes_.at(q)->GetOptPose();
                const SE3 delta = c.Tij_.inverse() * rel;
                Eigen::Matrix<double, 6, 1> err;
                err.head<3>() = delta.translation();
                err.tail<3>() = delta.so3().unit_quaternion().coeffs().head<3>();
                const double raw_chi2 = err.dot(info_loops_ * err);
                const bool gicp_p90_ok = pc.p90 <= scheme_gicp_p90_;
                const bool gicp_ok = pc.converged && gicp_p90_ok &&
                    (scheme_gicp_and_ ? (pc.inlier_ratio >= scheme_gicp_inlier_ && pc.median <= scheme_gicp_median_)
                                      : (pc.inlier_ratio >= scheme_gicp_inlier_ || pc.median <= scheme_gicp_median_));
                const bool chi2_ok = !scheme_no_raw_chi2_gate_ && (raw_chi2 < scheme_chi2_th_);
                const bool res_ok = !scheme_res_gate_ ||
                    (c.res_t_ <= scheme_res_t_max_ && c.res_r_deg_ <= scheme_res_r_max_);
                // Weighted-backtrack mode: GICP is the gate; raw_chi2 only enters
                // the edge weight below (no raw_chi2<1.04 gate).
                const bool pass = (scheme_edge_weight_ ? gicp_ok : (gicp_ok || chi2_ok)) && res_ok;
                double w = 0.0;
                double gicp_quality = 0.0;
                if (pass && (scheme_reject_weight_ || scheme_queue_fallback_weight_)) {
                    // GICP-only edge weight: GICP quality, normalized to the
                    // L14a gate (inlier>=0.3 && median<=0.5). No chi2 term.
                    const double q_in = std::max(0.0, std::min(1.0,
                        (pc.inlier_ratio - scheme_gicp_inlier_) /
                        std::max(1e-6, 0.5 - scheme_gicp_inlier_)));
                    const double q_med = std::max(0.0, std::min(1.0,
                        (scheme_gicp_median_ - pc.median) /
                        std::max(1e-6, scheme_gicp_median_ - 0.25)));
                    const double q_p90 = std::exp(-std::max(0.0, pc.p90 - 5.0) / 10.0);
                    gicp_quality = q_in * q_med * q_p90;
                }
                if (pass && scheme_edge_weight_) {
                    const double q_in = std::max(0.0, std::min(1.0, (pc.inlier_ratio - 0.5) / 0.4));
                    const double q_med = std::exp(-std::max(0.0, pc.median - 0.25) / 0.25);
                    const double q_p90 = std::exp(-std::max(0.0, pc.p90 - 5.0) / 10.0);
                    const double s = q_in * q_med * q_p90;
                    w = scheme_backend_weight_
                            ? s
                            : (s * scheme_edge_chi2_ref_ / (scheme_edge_chi2_ref_ + std::max(0.0, raw_chi2)));
                }
                if (final_queue_verify_enabled_) {
                    for (auto& tr : fqr.trials) {
                        if (!tr.tried && tr.c.idx1_ == c.idx1_ && tr.c.idx2_ == c.idx2_) {
                            tr.tried = true;
                            tr.slot = step;
                            tr.has_gicp_T = pc.converged;
                            tr.gicp_T = pc.T_refined;
                            tr.gicp_converged = pc.converged;
                            tr.gicp_inlier = pc.inlier_ratio;
                            tr.gicp_median = pc.median;
                            tr.gicp_p90 = pc.p90;
                            tr.gicp_ok = gicp_ok;
                            tr.pass = pass;
                            break;
                        }
                    }
                }
                LOG(INFO) << "SCHEME_BACKTRACK try q=" << q << " a=" << a
                          << " entry_slot=" << step
                          << " gicp_conv=" << (pc.converged ? 1 : 0)
                          << " inlier=" << pc.inlier_ratio << " median=" << pc.median
                          << " p90=" << pc.p90 << " gicp_ok=" << (gicp_ok ? 1 : 0)
                          << " raw_chi2=" << raw_chi2 << " chi2_ok=" << (chi2_ok ? 1 : 0)
                          << " res_t=" << c.res_t_ << " res_r=" << c.res_r_deg_ << " res_ok=" << (res_ok ? 1 : 0)
                          << " pass=" << (pass ? 1 : 0) << " w=" << w
                          << " gicp_q=" << gicp_quality;
                if (pass) {
                    LoopCandidate cc = c;
                    if (scheme_reject_weight_ || scheme_queue_fallback_weight_) {
                        cc.scheme_quality_ = gicp_quality;
                        cc.scheme_weight_ = 1.0;
                        cc.scheme_weighted_ = false;
                        cc.scheme_trusted_ = false;
                        LOG(INFO) << "SCHEME_GICP_QUALITY a=" << a << " q=" << q
                                  << " gicp_quality=" << gicp_quality;
                    }
                    if (scheme_edge_weight_) {
                        cc.scheme_weight_ = w;
                        cc.scheme_weighted_ = true;
                        cc.scheme_trusted_ = true;
                        LOG(INFO) << "SCHEME_BACKTRACK_WEIGHT a=" << a << " q=" << q
                                  << " w=" << w << " chi2_ref=" << scheme_edge_chi2_ref_
                                  << " raw_chi2=" << raw_chi2;
                        if (w <= 1e-6) {
                            LOG(INFO) << "SCHEME_BACKTRACK_SKIP a=" << a << " q=" << q << " w=" << w;
                            continue;
                        }
                    }
                    entry_pass.push_back(cc);
                }
            }
            LOG(INFO) << "SCHEME_BACKTRACK entry q=" << entry.query_id
                      << " slot=" << step
                      << " pass_edges=" << entry_pass.size();
            if (!entry_pass.empty()) {
                accepted = entry_pass;
                chosen_entry = qi;
                break;
            }
        }
        // backend chi2 fallback: only if NO frame had a GICP pass.
        // Trial-add all queue candidates with ORIGINAL info_loops_, optimize,
        // evaluate backend EdgeSE3 Chi2(); first frame (tail->head) with any
        // chi2 < 1.04 is selected; accepted edge weight = 1.04/max(chi2,1.04).
        if (accepted.empty() && scheme_backend_weight_) {
            std::vector<SE3> before_solve;
            before_solve.reserve(kf_vert_.size());
            for (const auto& v : kf_vert_) before_solve.push_back(v->Estimate());
            struct TrialEdge { LoopCandidate c; std::shared_ptr<miao::EdgeSE3> e; int step; int qi; double chi2; };
            std::vector<TrialEdge> trials;
            for (int step = 0; step < nq; ++step) {
                const int qi = scheme_backtrack_head_first_ ? step : (nq - 1 - step);
                for (const auto& c : scheme_queue_[qi].candidates) {
                    auto e = std::make_shared<miao::EdgeSE3>();
                    e->SetVertex(0, optimizer_->GetVertex(c.idx1_));
                    e->SetVertex(1, optimizer_->GetVertex(c.idx2_));
                    e->SetMeasurement(c.Tij_);
                    e->SetInformation(info_loops_);
                    e->SetRobustKernel(nullptr);
                    optimizer_->AddEdge(e);
                    trials.push_back({c, e, step, qi, 0.0});
                }
            }
            optimizer_->InitializeOptimization();
            optimizer_->SetVerbose(false);
            optimizer_->Optimize(20);
            for (auto& t : trials) {
                t.chi2 = t.e->Chi2();
                LOG(INFO) << "SCHEME_BACKEND_FALLBACK try q=" << t.c.idx2_ << " a=" << t.c.idx1_
                          << " step=" << t.step << " chi2_orig=" << t.chi2
                          << " pass=" << ((std::isfinite(t.chi2) && t.chi2 < scheme_chi2_th_) ? 1 : 0);
            }
            int chosen_step = -1;
            for (int step = 0; step < nq && chosen_step < 0; ++step) {
                for (const auto& t : trials) {
                    if (t.step == step && std::isfinite(t.chi2) && t.chi2 < scheme_chi2_th_) {
                        chosen_step = step;
                        break;
                    }
                }
            }
            if (chosen_step >= 0) {
                std::vector<LoopCandidate> fb_accepted;
                int fb_qi = -1;
                for (const auto& t : trials) {
                    if (t.step != chosen_step) continue;
                    if (!std::isfinite(t.chi2) || t.chi2 >= scheme_chi2_th_) continue;
                    fb_qi = t.qi;
                    LoopCandidate cc = t.c;
                    cc.scheme_weight_ = std::min(1.0, scheme_chi2_th_ / std::max(t.chi2, scheme_chi2_th_));
                    cc.scheme_weighted_ = true;
                    cc.scheme_trusted_ = true;
                    LOG(INFO) << "SCHEME_BACKEND_FALLBACK_ACCEPT q=" << cc.idx2_ << " a=" << cc.idx1_
                              << " chi2_orig=" << t.chi2 << " w=" << cc.scheme_weight_;
                    fb_accepted.push_back(cc);
                }
                accepted = fb_accepted;
                chosen_entry = fb_qi;
            }
            // Remove all trial edges and restore poses before normal PoseOptimization.
            for (auto& t : trials) optimizer_->RemoveEdge(t.e);
            for (size_t i = 0; i < kf_vert_.size() && i < all_keyframes_.size(); ++i) {
                kf_vert_[i]->SetEstimate(before_solve[i]);
                all_keyframes_[i]->SetOptPose(before_solve[i]);
            }
            LOG(INFO) << "SCHEME_BACKEND_FALLBACK_RESULT chosen_step=" << chosen_step
                      << " chosen_q=" << (chosen_entry >= 0 ? scheme_queue_[chosen_entry].query_id : -1)
                      << " accepted=" << accepted.size()
                      << " trials=" << trials.size();
        }
        if (final_queue_verify_enabled_) {
            fqr.chosen_q = (chosen_entry >= 0 ? scheme_queue_[chosen_entry].query_id : -1);
            fqr.accepted_edges = static_cast<int>(accepted.size());
            LOG(INFO) << "FINAL_QUEUE_RECORD trigger=" << fqr.trigger_kf
                      << " frames=" << fqr.frames.size() << " span=" << fqr.span
                      << " candidates=" << fqr.trials.size()
                      << " tried=" << std::count_if(fqr.trials.begin(), fqr.trials.end(),
                                                     [](const FinalQueueTrial& t) { return t.tried; })
                      << " chosen_q=" << fqr.chosen_q << " accepted_edges=" << fqr.accepted_edges;
            scheme_queue_records_.push_back(std::move(fqr));
        }
        candidates_ = accepted;
        if (chosen_entry >= 0 && !accepted.empty()) {
            scheme_selected_queries_.insert(scheme_queue_[chosen_entry].query_id);
        }
        LOG(INFO) << "SCHEME_BACKTRACK_RESULT tail_kf=" << tail.query_id
                  << " chosen_q=" << (chosen_entry >= 0 ? scheme_queue_[chosen_entry].query_id : -1)
                  << " accepted_edges=" << accepted.size()
                  << " search_order=" << (scheme_backtrack_head_first_ ? "head_to_tail" : "tail_to_head")
                  << (chosen_entry >= 0 ? " first_pass" : " all_fail_skip_queue");
        return;
    }
    if (scheme_direct_top2_) {
        // Direct variant: queue full -> take tail query's top-2 highest-NDT-score anchors immediately.
        std::vector<LoopCandidate> top = tail.candidates;
        std::sort(top.begin(), top.end(), [](const LoopCandidate& a, const LoopCandidate& b) {
            if (a.ndt_score_ != b.ndt_score_) return a.ndt_score_ > b.ndt_score_;
            return a.idx1_ < b.idx1_;
        });
        if (static_cast<int>(top.size()) > 2) top.resize(2);
        for (const auto& c : top) {
            LOG(INFO) << "SCHEME_DIRECT_TOP2 a=" << c.idx1_ << " q=" << c.idx2_
                      << " gap=" << c.id_gap_ << " score=" << c.ndt_score_
                      << " res_t=" << c.res_t_ << " res_r_deg=" << c.res_r_deg_
                      << " chi2_l0=" << c.chi2_l0_ << " rank_in_tail=top2";
        }
        candidates_ = top;
        LOG(INFO) << "SCHEME_TRIGGER tail_kf=" << tail.query_id << " candidates=" << tail.candidates.size()
                  << " accepted_edges=" << candidates_.size() << " direct_top2=1";
        return;
    }
    if (scheme_direct_full_ndt_) {
        // NDT-score-only direct variant: no GICP, no chi2 gate.
        // Queue full + span<4.5 -> tail top-2 by NDT score; weight by NDT score
        // normalized within the tail top-2 (sum w = 1).
        std::vector<LoopCandidate> top = tail.candidates;
        std::sort(top.begin(), top.end(), [](const LoopCandidate& a, const LoopCandidate& b) {
            if (a.ndt_score_ != b.ndt_score_) return a.ndt_score_ > b.ndt_score_;
            return a.idx1_ < b.idx1_;
        });
        if (static_cast<int>(top.size()) > 2) top.resize(2);
        double sum_score = 0.0;
        for (const auto& c : top) sum_score += std::max(0.0, c.ndt_score_);
        std::vector<LoopCandidate> accepted;
        for (auto& c : top) {
            const double w = sum_score > 1e-9 ? c.ndt_score_ / sum_score : 0.0;
            c.scheme_weight_ = w;
            c.scheme_weighted_ = true;
            c.scheme_trusted_ = true;
            LOG(INFO) << "SCHEME_DIRECT_NDT_WEIGHT a=" << c.idx1_ << " q=" << c.idx2_
                      << " gap=" << c.id_gap_ << " ndt_score=" << c.ndt_score_
                      << " w=" << w << " sum_score=" << sum_score;
            accepted.push_back(c);
        }
        candidates_ = accepted;
        LOG(INFO) << "SCHEME_TRIGGER tail_kf=" << tail.query_id << " candidates=" << tail.candidates.size()
                  << " accepted_edges=" << accepted.size() << " direct_full_ndt=1";
        return;
    }
    struct TailPass { LoopCandidate c; double s = 0.0; double raw_chi2 = 0.0; };
    std::vector<TailPass> passed;
    for (const auto& c : tail.candidates) {
        const int a = static_cast<int>(c.idx1_), q = static_cast<int>(c.idx2_);
        const auto pc = l0_pc::RefineQueryToAnchor(all_keyframes_, q, a, c.Tij_, 5);
        // Raw backend EdgeSE3 chi2 at current OptPose (before adding this loop).
        const SE3 rel = all_keyframes_.at(a)->GetOptPose().inverse() * all_keyframes_.at(q)->GetOptPose();
        const SE3 delta = c.Tij_.inverse() * rel;
        Eigen::Matrix<double, 6, 1> err;
        err.head<3>() = delta.translation();
        err.tail<3>() = delta.so3().unit_quaternion().coeffs().head<3>();
        const double raw_chi2 = err.dot(info_loops_ * err);
        const bool gicp_p90_ok = pc.p90 <= scheme_gicp_p90_;
        const bool gicp_ok = pc.converged && gicp_p90_ok &&
            (scheme_gicp_and_ ? (pc.inlier_ratio >= scheme_gicp_inlier_ && pc.median <= scheme_gicp_median_)
                              : (pc.inlier_ratio >= scheme_gicp_inlier_ || pc.median <= scheme_gicp_median_));
        const bool chi2_ok = !scheme_no_raw_chi2_gate_ && (raw_chi2 < scheme_chi2_th_);
        const bool pass = gicp_ok || chi2_ok;
        double s = 0.0;
        if (pass && (scheme_event_quality_ || scheme_edge_weight_)) {
            const double q_in = std::max(0.0, std::min(1.0, (pc.inlier_ratio - 0.5) / 0.4));
            const double q_med = std::exp(-std::max(0.0, pc.median - 0.25) / 0.25);
            const double q_p90 = std::exp(-std::max(0.0, pc.p90 - 5.0) / 10.0);
            s = q_in * q_med * q_p90;
        }
        LOG(INFO) << "SCHEME_TAIL a=" << a << " q=" << q
                  << " gap=" << c.id_gap_ << " score=" << c.ndt_score_
                  << " gicp_conv=" << (pc.converged ? 1 : 0)
                  << " inlier=" << pc.inlier_ratio << " median=" << pc.median
                  << " p90=" << pc.p90 << " inliers=" << pc.inliers << "/" << pc.source_points
                  << " gicp_ok=" << (gicp_ok ? 1 : 0) << " raw_chi2=" << raw_chi2
                  << " chi2_ok=" << (chi2_ok ? 1 : 0) << " pass=" << (pass ? 1 : 0)
                  << " s=" << s;
        if (pass) passed.push_back({c, s, raw_chi2});
    }
    std::vector<LoopCandidate> accepted;
    if (scheme_event_quality_) {
        double Q = 0.0, sum_s = 0.0;
        for (const auto& p : passed) { Q = std::max(Q, p.s); sum_s += p.s; }
        LOG(INFO) << "SCHEME_EVENT_QUALITY q=" << tail.query_id << " pass=" << passed.size()
                  << " Q=" << Q << " Q_low=" << scheme_quality_low_ << " Q_high=" << scheme_quality_high_;
        if (passed.empty() || Q < scheme_quality_low_ || sum_s <= 1e-12) {
            LOG(INFO) << "SCHEME_EVENT_DROP q=" << tail.query_id << " Q=" << Q
                      << " reason=below_Q_low_or_no_quality";
        } else {
            const bool trusted = Q >= scheme_quality_high_;
            for (auto& p : passed) {
                const double w = Q * p.s / sum_s;
                p.c.scheme_quality_ = p.s;
                p.c.scheme_weight_ = w;
                p.c.scheme_weighted_ = true;
                p.c.scheme_trusted_ = trusted;
                LOG(INFO) << "SCHEME_WEIGHT a=" << p.c.idx1_ << " q=" << p.c.idx2_
                          << " s=" << p.s << " Q=" << Q << " w=" << w
                          << " tier=" << (trusted ? "trusted_bypass" : "weighted_outlier");
                accepted.push_back(p.c);
            }
        }
    } else if (scheme_direct_full_weight_) {
        // Queue full direct variant: do NOT use GICP/chi2 as a gate.
        // Take the tail query's top-2 highest-NDT-score anchors; GICP is only
        // used to derive an edge quality weight, residual factor downweights
        // large raw chi2. Trigger still requires queue size==3 && span<4.5.
        std::vector<LoopCandidate> top = tail.candidates;
        std::sort(top.begin(), top.end(), [](const LoopCandidate& a, const LoopCandidate& b) {
            if (a.ndt_score_ != b.ndt_score_) return a.ndt_score_ > b.ndt_score_;
            return a.idx1_ < b.idx1_;
        });
        if (static_cast<int>(top.size()) > 2) top.resize(2);
        for (const auto& c0 : top) {
            const int a = static_cast<int>(c0.idx1_), q = static_cast<int>(c0.idx2_);
            const auto pc = l0_pc::RefineQueryToAnchor(all_keyframes_, q, a, c0.Tij_, 5);
            const SE3 rel = all_keyframes_.at(a)->GetOptPose().inverse() * all_keyframes_.at(q)->GetOptPose();
            const SE3 delta = c0.Tij_.inverse() * rel;
            Eigen::Matrix<double, 6, 1> err;
            err.head<3>() = delta.translation();
            err.tail<3>() = delta.so3().unit_quaternion().coeffs().head<3>();
            const double raw_chi2 = err.dot(info_loops_ * err);
            const double q_in = std::max(0.0, std::min(1.0, (pc.inlier_ratio - 0.5) / 0.4));
            const double q_med = std::exp(-std::max(0.0, pc.median - 0.25) / 0.25);
            const double q_p90 = std::exp(-std::max(0.0, pc.p90 - 5.0) / 10.0);
            const double s = q_in * q_med * q_p90;
            const double w = s * scheme_edge_chi2_ref_ / (scheme_edge_chi2_ref_ + std::max(0.0, raw_chi2));
            LOG(INFO) << "SCHEME_DIRECT_FULL_WEIGHT a=" << a << " q=" << q
                      << " gap=" << c0.id_gap_ << " score=" << c0.ndt_score_
                      << " gicp_conv=" << (pc.converged ? 1 : 0)
                      << " inlier=" << pc.inlier_ratio << " median=" << pc.median
                      << " p90=" << pc.p90 << " raw_chi2=" << raw_chi2
                      << " s=" << s << " w=" << w;
            if (w <= 1e-6) {
                LOG(INFO) << "SCHEME_DIRECT_FULL_SKIP a=" << a << " q=" << q << " w=" << w;
                continue;
            }
            LoopCandidate c = c0;
            c.scheme_quality_ = s;
            c.scheme_weight_ = w;
            c.scheme_weighted_ = true;
            c.scheme_trusted_ = true;
            accepted.push_back(c);
        }
    } else if (scheme_edge_weight_) {
        for (auto& p : passed) {
            const double w = p.s * scheme_edge_chi2_ref_ / (scheme_edge_chi2_ref_ + std::max(0.0, p.raw_chi2));
            p.c.scheme_quality_ = p.s;
            p.c.scheme_weight_ = w;
            p.c.scheme_weighted_ = true;
            p.c.scheme_trusted_ = false;
            LOG(INFO) << "SCHEME_EDGE_WEIGHT a=" << p.c.idx1_ << " q=" << p.c.idx2_
                      << " s=" << p.s << " raw_chi2=" << p.raw_chi2
                      << " w=" << w << " info_scale=" << w;
            accepted.push_back(p.c);
        }
    } else {
        for (const auto& p : passed) accepted.push_back(p.c);
    }
    candidates_ = accepted;
    LOG(INFO) << "SCHEME_TRIGGER tail_kf=" << tail.query_id << " candidates=" << tail.candidates.size()
              << " accepted_edges=" << accepted.size();
}

void LoopClosing::RunSurfaceFinal() {
    if (!final_surface_enabled_ || !scheme_enabled_) return;
    const int n = static_cast<int>(all_keyframes_.size());
    if (n < 25 || kf_vert_.size() != all_keyframes_.size() || edge_loops_.empty()) {
        LOG(WARNING) << "FINAL_SURFACE skip n=" << n << " verts=" << kf_vert_.size()
                     << " loops=" << edge_loops_.size();
        return;
    }
    LOG(INFO) << "FINAL_SURFACE start kfs=" << n << " tail_n=" << final_surface_tail_n_
              << " topk=" << final_surface_tail_topk_ << " res_t_max=" << final_surface_res_t_max_
              << " res_r_max=" << final_surface_res_r_max_;

    std::vector<std::pair<int, int>> seeds;
    std::set<std::pair<int, int>> seen_seed;
    auto add_seed = [&](int a, int q) {
        if (a < 0 || q < 0 || a >= n || q >= n || q - a < 20) return;
        if (seen_seed.emplace(a, q).second) seeds.emplace_back(a, q);
    };

    // A) all GICP-pass candidates added online (accepted + backend rejected).
    for (const auto& c : scheme_history_edges_) {
        add_seed(static_cast<int>(c.idx1_), static_cast<int>(c.idx2_));
    }
    LOG(INFO) << "FINAL_SURFACE seed_source=online_history count=" << seeds.size()
              << " history=" << scheme_history_edges_.size();

    // A2) Explicitly include loop edges rejected by the backend chi2 outlier test.
    //     They are GICP-pass candidates but were set Level1 by PoseOptimization;
    //     keep them as final point-cloud surface seeds (they are excluded from the
    //     Level0 pose-graph prior factors, but used for surface evidence/re-check).
    int rejected_pairs_n = 0, rejected_added = 0;
    for (const auto& e : edge_loops_) {
        if (!e || e->Level() == 0) continue;
        const int a = static_cast<int>(e->GetVertex(0)->GetId());
        const int q = static_cast<int>(e->GetVertex(1)->GetId());
        ++rejected_pairs_n;
        const int before = static_cast<int>(seeds.size());
        add_seed(a, q);
        if (static_cast<int>(seeds.size()) > before) ++rejected_added;
        LOG(INFO) << "FINAL_SURFACE_SEED_BACKEND_REJECTED q=" << q << " a=" << a
                  << " added=" << (static_cast<int>(seeds.size()) > before ? 1 : 0);
    }
    LOG(INFO) << "FINAL_SURFACE seed_source=backend_rejected pairs=" << rejected_pairs_n
              << " added=" << rejected_added;

    // B) final tail all-anchor NDT+GICP re-detection for unselected tail queries.
    int tail_tried = 0, tail_pass = 0, tail_added = 0;
    if (final_surface_tail_n_ > 0) {
        const int qlo = std::max(0, n - final_surface_tail_n_);
        for (int qi = qlo; qi < n; ++qi) {
            if (scheme_selected_queries_.count(qi)) continue;
            ++tail_tried;
            auto qkf = all_keyframes_[qi];
            struct FC { LoopCandidate c; double s = 0.0; };
            std::vector<FC> fcs;
            for (int ai = 0; ai < qi - 100; ++ai) {
                auto akf = all_keyframes_[ai];
                Vec3d dt = akf->GetOptPose().translation() - qkf->GetOptPose().translation();
                const double t2d = dt.head<2>().norm();
                if (t2d >= options_.max_range_) continue;
                LoopCandidate c(akf->GetID(), qkf->GetID());
                c.xy_dist_ = t2d;
                c.id_gap_ = qi - ai;
                c.Tij_ = akf->GetLIOPose().inverse() * qkf->GetLIOPose();
                ComputeForCandidate(c);
                if (c.ndt_score_ <= options_.ndt_score_th_) continue;
                const auto pc = l0_pc::RefineQueryToAnchor(all_keyframes_, qi, ai, c.Tij_, 5);
                const SE3 rel = akf->GetOptPose().inverse() * qkf->GetOptPose();
                const SE3 delta = c.Tij_.inverse() * rel;
                c.res_t_ = delta.translation().norm();
                c.res_r_deg_ = delta.so3().log().norm() * 180.0 / M_PI;
                const bool gicp_ok = pc.converged &&
                    (scheme_gicp_and_ ? (pc.inlier_ratio >= scheme_gicp_inlier_ && pc.median <= scheme_gicp_median_)
                                      : (pc.inlier_ratio >= scheme_gicp_inlier_ || pc.median <= scheme_gicp_median_));
                const bool res_ok = c.res_t_ <= final_surface_res_t_max_ && c.res_r_deg_ <= final_surface_res_r_max_;
                if (!gicp_ok || !res_ok) continue;
                const double q_in = std::max(0.0, std::min(1.0, (pc.inlier_ratio - 0.5) / 0.4));
                const double q_med = std::exp(-std::max(0.0, pc.median - 0.25) / 0.25);
                const double q_p90 = std::exp(-std::max(0.0, pc.p90 - 5.0) / 10.0);
                const double ss = q_in * q_med * q_p90;
                if (ss < 1e-6) continue;
                LOG(INFO) << "FINAL_SURFACE_TAIL_PASS q=" << qi << " a=" << ai
                          << " score=" << c.ndt_score_ << " s=" << ss
                          << " inlier=" << pc.inlier_ratio << " median=" << pc.median
                          << " p90=" << pc.p90 << " res_t=" << c.res_t_ << " res_r=" << c.res_r_deg_;
                fcs.push_back({c, ss});
                ++tail_pass;
            }
            std::sort(fcs.begin(), fcs.end(), [](const FC& x, const FC& y) {
                if (x.s != y.s) return x.s > y.s;
                return x.c.idx1_ < y.c.idx1_;
            });
            if (static_cast<int>(fcs.size()) > final_surface_tail_topk_) fcs.resize(final_surface_tail_topk_);
            for (const auto& f : fcs) {
                const int before = static_cast<int>(seeds.size());
                add_seed(static_cast<int>(f.c.idx1_), static_cast<int>(f.c.idx2_));
                if (static_cast<int>(seeds.size()) > before) {
                    ++tail_added;
                    LOG(INFO) << "FINAL_SURFACE_SEED tail q=" << qi << " a=" << f.c.idx1_
                              << " s=" << f.s << " res_t=" << f.c.res_t_ << " res_r=" << f.c.res_r_deg_;
                }
            }
        }
    }
    LOG(INFO) << "FINAL_SURFACE seeds=" << seeds.size() << " tail_tried=" << tail_tried
              << " tail_pass=" << tail_pass << " tail_added=" << tail_added;

    if (seeds.empty()) {
        LOG(WARNING) << "FINAL_SURFACE no seeds -> skip";
        return;
    }

    std::vector<SE3> before;
    before.reserve(n);
    for (int i = 0; i < n; ++i) before.push_back(all_keyframes_[i]->GetOptPose());

    revisit_surface_final::Settings cfg;
    cfg.ground_only = false;   // wall + ground + all surfaces
    cfg.full_6dof = true;      // full 6DoF odom/loop info
    cfg.max_pair_dist = 26.0;
    cfg.max_pair_dz = 2.5;
    cfg.max_median = 0.35;
    cfg.max_p90 = 1.20;
    cfg.corridor_offset = 6;
    cfg.max_anchors_per_query = 3;
    cfg.min_matches_per_pair = 25;
    cfg.min_total_factors = 100;
    cfg.max_round_dt = final_surface_max_dt_;
    cfg.max_round_dr_deg = final_surface_max_dr_deg_;

    const auto result = revisit_surface_final::RefineScenes(
        all_keyframes_, edge_loops_, seeds, info_motion_, info_loops_, cfg);

    if (result.changed) {
        for (size_t i = 0; i < kf_vert_.size() && i < all_keyframes_.size(); ++i) {
            kf_vert_[i]->SetEstimate(all_keyframes_[i]->GetOptPose());
        }
    }
    double sum_t = 0.0, max_t = 0.0, max_r = 0.0;
    for (int i = 0; i < n; ++i) {
        const SE3 d = before[i].inverse() * all_keyframes_[i]->GetOptPose();
        sum_t += d.translation().norm();
        max_t = std::max(max_t, d.translation().norm());
        max_r = std::max(max_r, d.so3().log().norm() * 180.0 / M_PI);
    }
    LOG(INFO) << "FINAL_SURFACE done changed=" << (result.changed ? "true" : "false")
              << " rounds=" << result.rounds << " pairs=" << result.pairs
              << " factors=" << result.factors
              << " mean_shift_t=" << (sum_t / std::max(1, n))
              << " max_shift_t=" << max_t << " max_shift_r_deg=" << max_r;
}

void LoopClosing::RunRejectedQueueFinal() {
    final_queue_height_edges_.clear();
    const int n = static_cast<int>(all_keyframes_.size());
    LOG(INFO) << "FINAL_QUEUE_VERIFY start kfs=" << n
              << " queue_records=" << scheme_queue_records_.size()
              << " span_thresh=" << scheme_span_thresh_;
    if (n < 25 || kf_vert_.size() != all_keyframes_.size()) {
        LOG(WARNING) << "FINAL_QUEUE_VERIFY skip: kf count mismatch";
        return;
    }
    std::set<int> accepted_queries;
    for (const auto& e : edge_loops_) {
        if (e && e->Level() == 0) accepted_queries.insert(static_cast<int>(e->GetVertex(1)->GetId()));
    }
    std::vector<rejected_queue_final::Job> jobs;
    int accepted_queues = 0, rejected_queues = 0, skipped_shape = 0;
    for (int qi = 0; qi < static_cast<int>(scheme_queue_records_.size()); ++qi) {
        const auto& rec = scheme_queue_records_[qi];
        if (rec.frames.size() != 3 || rec.span >= scheme_span_thresh_) {
            ++skipped_shape;
            continue;
        }
        const bool accepted = (rec.chosen_q >= 0 && accepted_queries.count(rec.chosen_q) > 0);
        if (accepted) { ++accepted_queues; continue; }
        ++rejected_queues;
        LOG(INFO) << "FINAL_QUEUE_VERIFY rejected trigger=" << rec.trigger_kf
                  << " span=" << rec.span << " chosen=" << rec.chosen_q
                  << " accepted_edges=" << rec.accepted_edges << " -> validating";
        for (int fi = 0; fi < static_cast<int>(rec.frames.size()); ++fi) {
            const int frame = rec.frames[fi];
            for (const auto& tr : rec.trials) {
                if (static_cast<int>(tr.c.idx2_) != frame) continue;
                rejected_queue_final::Job job;
                job.queue_id = qi;
                job.frame_idx = fi;
                job.a = static_cast<int>(tr.c.idx1_);
                job.q = static_cast<int>(tr.c.idx2_);
                job.ndt_T = tr.c.Tij_;
                job.has_gicp_T = tr.has_gicp_T;
                job.gicp_T = tr.gicp_T;
                jobs.push_back(job);
            }
        }
    }
    LOG(INFO) << "FINAL_QUEUE_VERIFY queues_total=" << scheme_queue_records_.size()
              << " accepted=" << accepted_queues << " rejected=" << rejected_queues
              << " skipped_shape=" << skipped_shape << " jobs=" << jobs.size();
    if (jobs.empty()) {
        LOG(INFO) << "FINAL_QUEUE_VERIFY done changed=false valid_edges=0 reason=no_jobs";
        return;
    }
    rejected_queue_final::Settings cfg;
    // L27 final-queue validation defaults (single source of truth; env override allowed).
    cfg.min_inlier_ratio = 0.34;
    cfg.max_median = 0.25;
    cfg.max_p90 = 0.80;
    cfg.min_matches = 25;
    cfg.min_overlap_q = 0.40;
    cfg.min_overlap_t = 0.005;
    cfg.min_frame_support = 2;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_MIN_INLIER")) cfg.min_inlier_ratio = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_MAX_MEDIAN")) cfg.max_median = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_MAX_P90")) cfg.max_p90 = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_MIN_MATCHES")) cfg.min_matches = std::atoi(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_MIN_OVERLAP_Q")) cfg.min_overlap_q = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_MIN_OVERLAP_T")) cfg.min_overlap_t = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_MIN_FRAMES")) cfg.min_frame_support = std::atoi(v);
    const double min_region_overlap = 0.10;
    LOG(INFO) << "FINAL_QUEUE_VERIFY thresholds min_inlier=" << cfg.min_inlier_ratio
              << " max_median=" << cfg.max_median << " max_p90=" << cfg.max_p90
              << " min_matches=" << cfg.min_matches
              << " min_overlap_q=" << cfg.min_overlap_q
              << " min_overlap_t=" << cfg.min_overlap_t
              << " min_frames=" << cfg.min_frame_support
              << " min_region=" << min_region_overlap;
    const auto all_results = rejected_queue_final::ValidateAndRefine(all_keyframes_, jobs, cfg);
    struct FrameChoice {
        bool has = false;
        rejected_queue_final::Result r;
        double score = -1e9;
        bool ov_ok = false;
    };
    std::vector<std::vector<FrameChoice>> choices(scheme_queue_records_.size(), std::vector<FrameChoice>(3));
    for (const auto& r : all_results) {
        if (r.queue_id < 0 || r.queue_id >= static_cast<int>(choices.size())) continue;
        if (r.frame_idx < 0 || r.frame_idx >= 3) continue;
        const bool ov_ok = (r.overlap_q >= cfg.min_overlap_q &&
                            r.overlap_t >= cfg.min_overlap_t &&
                            r.region_overlap >= min_region_overlap &&
                            r.frame_support >= cfg.min_frame_support);
        const double score = 0.55 * r.overlap_q + 0.20 * r.overlap_t +
                             0.15 * r.region_overlap +
                             0.10 * std::min(1.0, r.inlier_ratio / std::max(1e-6, cfg.min_inlier_ratio)) +
                             0.002 * std::min(10, r.frame_support);
        auto& c = choices[r.queue_id][r.frame_idx];
        if (!c.has || score > c.score) {
            c.has = true; c.r = r; c.score = score; c.ov_ok = ov_ok;
        }
    }

    auto ov_ok_of = [&](const rejected_queue_final::Result& r) {
        return (r.overlap_q >= cfg.min_overlap_q &&
                r.overlap_t >= cfg.min_overlap_t &&
                r.region_overlap >= min_region_overlap &&
                r.frame_support >= cfg.min_frame_support);
    };
    auto result_score_of = [&](const rejected_queue_final::Result& r) {
        return 0.55 * r.overlap_q + 0.20 * r.overlap_t + 0.15 * r.region_overlap +
               0.10 * std::min(1.0, r.inlier_ratio / std::max(1e-6, cfg.min_inlier_ratio)) +
               0.002 * std::min(10, r.frame_support);
    };

    // Multi-hypothesis queue verification. The previous version chose the
    // single highest local-overlap candidate T as seed. In repetitive corridors
    // that can choose the wrong anchor (high overlap, inconsistent implied
    // relative motion), hiding the true loop. Here we propagate the top-K seed
    // candidates of every rejected queue through LIO to all three frames,
    // re-validate against the seed anchor +/-40 submap, and select the seed
    // whose three-frame solution has the best coverage + all-pairs LIO
    // consistency. This does not hardcode any region/anchor/query.
    int max_hyps = 12;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_HYPS")) max_hyps = std::max(1, std::atoi(v));
    struct SeedHyp {
        int queue_id = -1;
        int seed_a = -1, seed_q = -1;
        SE3 seed_T;
        double seed_score = 0.0;
        bool coarse = false;
        int kind = 0;   // 0=online candidate T, 1=spatial current-relative coarse, 2=spatial NDT
    };
    int last_online_accepted_trigger = 0;
    for (const auto& rec : scheme_queue_records_) {
        if (rec.frames.size() != 3 || rec.span >= scheme_span_thresh_) continue;
        if (rec.chosen_q >= 0 && accepted_queries.count(rec.chosen_q) > 0)
            last_online_accepted_trigger = std::max(last_online_accepted_trigger, rec.trigger_kf);
    }
    int spatial_top = 4;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_SPATIAL_TOP")) spatial_top = std::max(0, std::atoi(v));
    double spatial_radius = 25.0;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_SPATIAL_RADIUS")) spatial_radius = std::atof(v);
    int local_ndt_enable = 0;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_LOCAL_NDT")) local_ndt_enable = std::atoi(v);
    LOG(INFO) << "FINAL_QUEUE_SPATIAL config last_online_accepted_trigger=" << last_online_accepted_trigger
              << " top=" << spatial_top << " radius=" << spatial_radius
              << " local_ndt=" << local_ndt_enable;
    std::vector<SeedHyp> seed_hyps;
    for (int qi = 0; qi < static_cast<int>(scheme_queue_records_.size()); ++qi) {
        const auto& rec = scheme_queue_records_[qi];
        if (rec.frames.size() != 3 || rec.span >= scheme_span_thresh_) continue;
        if (rec.chosen_q >= 0 && accepted_queries.count(rec.chosen_q) > 0) continue;
        struct Cand { rejected_queue_final::Result r; double score; };
        std::vector<Cand> cands;
        for (const auto& r : all_results) {
            if (r.queue_id != qi) continue;
            cands.push_back({r, 0.60 * r.overlap_q + 0.25 * r.inlier_ratio + 0.15 * r.region_overlap});
        }
        std::sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) {
            if (x.score != y.score) return x.score > y.score;
            if (x.r.frame_idx != y.r.frame_idx) return x.r.frame_idx < y.r.frame_idx;
            return x.r.a < y.r.a;
        });
        int kept = 0;
        std::set<std::pair<int, int>> used_seed;
        for (const auto& c : cands) {
            if (kept >= max_hyps) break;
            if (!used_seed.insert({c.r.a, c.r.q}).second) continue;
            SeedHyp h;
            h.queue_id = qi;
            h.seed_a = c.r.a;
            h.seed_q = c.r.q;
            h.seed_T = c.r.T_refined;
            h.seed_score = c.score;
            seed_hyps.push_back(h);
            ++kept;
        }
        // Tail spatial-anchor search: online NDT top-K can miss the true
        // revisit anchor in repetitive corridors. For queues after the last
        // online-accepted loop, propose nearby early anchors using the current
        // trajectory pose and re-register them coarse-to-fine against the
        // anchor +/-40 submap.
        if (spatial_top > 0 && rec.trigger_kf > last_online_accepted_trigger) {
            const int q_tail = rec.frames.back();
            const Vec3d qp = all_keyframes_[q_tail]->GetOptPose().translation();
            struct ANear { double d; int a; };
            std::vector<ANear> near;
            for (int a = 0; a < q_tail; ++a) {
                if (q_tail - a < 100) continue;
                const Vec3d ap = all_keyframes_[a]->GetOptPose().translation();
                const double d = (ap - qp).norm();
                if (d <= spatial_radius) near.push_back({d, a});
            }
            std::sort(near.begin(), near.end(), [](const ANear& x, const ANear& y) {
                if (x.d != y.d) return x.d < y.d;
                return x.a < y.a;
            });
            int added = 0;
            for (const auto& nb : near) {
                if (added >= spatial_top) break;
                SeedHyp h;
                h.queue_id = qi;
                h.seed_a = nb.a;
                h.seed_q = q_tail;
                h.seed_T = all_keyframes_[nb.a]->GetOptPose().inverse() * all_keyframes_[q_tail]->GetOptPose();
                h.seed_score = -nb.d;
                h.coarse = true;
                h.kind = 1;
                seed_hyps.push_back(h);
                // Also try local multi-resolution NDT against this spatially
                // proposed anchor, initialized from the current relative pose
                // (wide basin for 5-15m accumulated drift).
                if (local_ndt_enable) {
                    SeedHyp hnd = h;
                    hnd.kind = 3;
                    hnd.coarse = false;
                    hnd.seed_score = -nb.d;
                    seed_hyps.push_back(hnd);
                }
                ++added;
                LOG(INFO) << "FINAL_QUEUE_SPATIAL_SEED queue=" << qi
                          << " trigger=" << rec.trigger_kf << " seed_q=" << q_tail
                          << " seed_a=" << nb.a << " dist_cur=" << nb.d;
            }
        }
    }
    std::vector<rejected_queue_final::Job> prop_jobs;
    for (int hi = 0; hi < static_cast<int>(seed_hyps.size()); ++hi) {
        const auto& h = seed_hyps[hi];
        const auto& rec = scheme_queue_records_[h.queue_id];
        for (int fi = 0; fi < 3; ++fi) {
            const int q = rec.frames[fi];
            const SE3 rel_lio = all_keyframes_[h.seed_q]->GetLIOPose().inverse() *
                                all_keyframes_[q]->GetLIOPose();
            rejected_queue_final::Job job;
            job.queue_id = h.queue_id;
            job.frame_idx = fi;
            job.hyp_id = hi;
            job.a = h.seed_a;
            job.q = q;
            job.ndt_T = h.seed_T * rel_lio;   // anchor <- seed_query * seed_query <- q
            job.has_gicp_T = false;
            job.coarse = (h.kind == 1);
            job.local_ndt = (h.kind == 3);
            prop_jobs.push_back(job);
        }
        LOG(INFO) << "FINAL_QUEUE_HYP_SEED queue=" << h.queue_id
                  << " trigger=" << rec.trigger_kf
                  << " seed_q=" << h.seed_q << " seed_a=" << h.seed_a
                  << " seed_score=" << h.seed_score
                  << " kind=" << h.kind;
    }
    // Tail relaxation: after the last online-accepted/strong loop, the tail
    // accumulates the most drift and has no other correction. For queues in
    // that trailing segment only, allow a wider sequence-consistency tolerance
    // (still requiring all adjacent pairs + high overlap); earlier queues keep
    // the strict gate. This is based on trigger order, not hardcoded IDs.
    double tail_dt = 4.5, tail_dr = 16.5, tail_min_ov = 0.55;
    double corr_t_max = 12.0, corr_r_max = 25.0;
    int tail_relax_enable = 1;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_TAIL_RELAX")) tail_relax_enable = std::atoi(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_TAIL_DT")) tail_dt = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_TAIL_DR")) tail_dr = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_TAIL_MIN_OV")) tail_min_ov = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_CORR_T_MAX")) corr_t_max = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_CORR_R_MAX")) corr_r_max = std::atof(v);
    LOG(INFO) << "FINAL_QUEUE_CORR_GATE corr_t_max=" << corr_t_max << " corr_r_max=" << corr_r_max;
    int tail_direct_enable = 1;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_TAIL_ACCEPT")) tail_direct_enable = std::atoi(v);
    std::set<int> tail_relaxed_queues;
    std::set<int> tail_queues;
    int tail_cut_global = 0;
    int updated = 0, strong_hyp_count = 0, relaxed_hyp_count = 0;
    if (!prop_jobs.empty()) {
        const auto prop_results = rejected_queue_final::ValidateAndRefine(all_keyframes_, prop_jobs, cfg);
        std::vector<std::vector<rejected_queue_final::Result>> hyp_res(seed_hyps.size());
        for (const auto& r : prop_results) {
            if (r.hyp_id >= 0 && r.hyp_id < static_cast<int>(hyp_res.size())) hyp_res[r.hyp_id].push_back(r);
        }
        std::vector<int> best_hyp(choices.size(), -1);
        std::vector<double> best_hyp_score(choices.size(), -1e9);
        std::vector<int> best_relaxed_hyp(choices.size(), -1);
        std::vector<double> best_relaxed_score(choices.size(), -1e9);
        for (int hi = 0; hi < static_cast<int>(hyp_res.size()); ++hi) {
            auto& rs = hyp_res[hi];
            if (rs.size() != 3) continue;
            std::sort(rs.begin(), rs.end(), [](const rejected_queue_final::Result& x,
                                                const rejected_queue_final::Result& y) {
                return x.frame_idx < y.frame_idx;
            });
            int ovn = 0;
            double sum_ov = 0.0, sum_inl = 0.0;
            std::vector<int> good;
            for (const auto& r : rs) {
                if (ov_ok_of(r)) { ++ovn; sum_ov += r.overlap_q; sum_inl += r.inlier_ratio; good.push_back(r.frame_idx); }
            }
            int pairs = 0, consistent = 0, consistent_relaxed = 0;
            double max_dt = 0.0, max_dr = 0.0;
            for (size_t k = 0; k + 1 < good.size(); ++k) {
                if (good[k + 1] != good[k] + 1) continue;
                const auto& r1 = rs[good[k]];
                const auto& r2 = rs[good[k + 1]];
                const SE3 P1 = all_keyframes_[r1.a]->GetOptPose() * r1.T_refined;
                const SE3 P2 = all_keyframes_[r2.a]->GetOptPose() * r2.T_refined;
                const SE3 rel_loop = P1.inverse() * P2;
                const int q1 = r1.q, q2 = r2.q;
                const SE3 rel_lio = all_keyframes_[q1]->GetLIOPose().inverse() * all_keyframes_[q2]->GetLIOPose();
                const SE3 d = rel_lio.inverse() * rel_loop;
                const double dt = d.translation().norm();
                const double dr = d.so3().log().norm() * 180.0 / M_PI;
                ++pairs;
                max_dt = std::max(max_dt, dt);
                max_dr = std::max(max_dr, dr);
                if (dt <= 1.50 && dr <= 8.0) ++consistent;
                if (dt <= tail_dt && dr <= tail_dr) ++consistent_relaxed;
            }
            const double avg_ov = ovn > 0 ? sum_ov / ovn : 0.0;
            const double avg_inl = rs.empty() ? 0.0 : sum_inl / 3.0;
            double corr_t_avg = 0.0, corr_r_avg = 0.0;
            for (const auto& r : rs) {
                const SE3 Pimp = all_keyframes_[r.a]->GetOptPose() * r.T_refined;
                const SE3 delta_corr = all_keyframes_[r.q]->GetOptPose().inverse() * Pimp;
                corr_t_avg += delta_corr.translation().norm();
                corr_r_avg += delta_corr.so3().log().norm() * 180.0 / M_PI;
            }
            corr_t_avg /= 3.0;
            corr_r_avg /= 3.0;
            const bool corr_ok = (corr_t_avg <= corr_t_max && corr_r_avg <= corr_r_max);
            // Prefer geometrically supported hypotheses with a plausible implied
            // pose correction (small drift), not merely max overlap on a
            // repetitive wrong anchor.
            const double hs = avg_ov + 0.10 * avg_inl -
                              0.005 * corr_t_avg - 0.0015 * corr_r_avg;
            const bool strong = (corr_ok && ovn >= 2 && pairs >= 1 &&
                                 consistent == pairs && avg_ov >= 0.55);
            const bool relaxed_match = (corr_ok && ovn >= 2 && pairs >= 1 &&
                                        consistent_relaxed == pairs && avg_ov >= tail_min_ov);
            const auto& h = seed_hyps[hi];
            LOG(INFO) << "FINAL_QUEUE_HYP queue=" << h.queue_id
                      << " trigger=" << scheme_queue_records_[h.queue_id].trigger_kf
                      << " seed_q=" << h.seed_q << " seed_a=" << h.seed_a
                      << " ov_ok=" << ovn << " avg_ov=" << avg_ov
                      << " avg_inl=" << avg_inl << " pairs=" << pairs
                      << " consistent=" << consistent
                      << " consistent_relaxed=" << consistent_relaxed
                      << " max_dt=" << max_dt << " max_dr=" << max_dr
                      << " corr_t=" << corr_t_avg << " corr_r=" << corr_r_avg
                      << " corr_ok=" << (corr_ok ? 1 : 0)
                      << " kind=" << h.kind
                      << " strong=" << (strong ? 1 : 0)
                      << " relaxed=" << (relaxed_match ? 1 : 0);
            if (strong) {
                ++strong_hyp_count;
                if (hs > best_hyp_score[h.queue_id]) {
                    best_hyp_score[h.queue_id] = hs;
                    best_hyp[h.queue_id] = hi;
                }
            }
            if (relaxed_match) {
                ++relaxed_hyp_count;
                if (hs > best_relaxed_score[h.queue_id]) {
                    best_relaxed_score[h.queue_id] = hs;
                    best_relaxed_hyp[h.queue_id] = hi;
                }
            }
        }
        int tail_cut = 0;
        for (int qi = 0; qi < static_cast<int>(scheme_queue_records_.size()); ++qi) {
            const auto& rec = scheme_queue_records_[qi];
            if (rec.frames.size() != 3 || rec.span >= scheme_span_thresh_) continue;
            // Tail cut is the last ONLINE-ACCEPTED loop trigger. A strict
            // confident candidate inside the tail must not move the cut past
            // itself (otherwise the tail would exclude its own tail queues).
            const bool acc = (rec.chosen_q >= 0 && accepted_queries.count(rec.chosen_q) > 0);
            if (acc) tail_cut = std::max(tail_cut, rec.trigger_kf);
        }
        tail_cut_global = tail_cut;
        LOG(INFO) << "FINAL_QUEUE_TAIL tail_cut=" << tail_cut
                  << " relaxed_thresholds dt<=" << tail_dt << " dr<=" << tail_dr
                  << " min_ov=" << tail_min_ov;
        for (int qi = 0; qi < static_cast<int>(choices.size()); ++qi) {
            const int hi = best_hyp[qi];
            if (hi < 0) continue;
            for (const auto& r : hyp_res[hi]) {
                if (r.frame_idx < 0 || r.frame_idx >= 3) continue;
                auto& c = choices[qi][r.frame_idx];
                c.has = true; c.r = r; c.ov_ok = ov_ok_of(r); c.score = result_score_of(r);
                ++updated;
            }
            const auto& h = seed_hyps[hi];
            LOG(INFO) << "FINAL_QUEUE_PROP_CHOSEN queue=" << qi
                      << " trigger=" << scheme_queue_records_[qi].trigger_kf
                      << " seed_q=" << h.seed_q << " seed_a=" << h.seed_a
                      << " avg_ov=" << (best_hyp_score[qi] > 0 ? (best_hyp_score[qi] - 0.10 * 0.0) : 0.0)
                      << " hyp=" << hi;
        }
        for (int qi = 0; qi < static_cast<int>(choices.size()); ++qi) {
            if (!tail_relax_enable) break;
            if (best_hyp[qi] >= 0) continue;
            const auto& rec = scheme_queue_records_[qi];
            if (rec.frames.size() != 3 || rec.span >= scheme_span_thresh_) continue;
            if (rec.trigger_kf <= tail_cut) continue;
            const int hi = best_relaxed_hyp[qi];
            if (hi < 0) continue;
            for (const auto& r : hyp_res[hi]) {
                if (r.frame_idx < 0 || r.frame_idx >= 3) continue;
                auto& c = choices[qi][r.frame_idx];
                c.has = true; c.r = r; c.ov_ok = ov_ok_of(r); c.score = result_score_of(r);
                ++updated;
            }
            tail_relaxed_queues.insert(qi);
            const auto& h = seed_hyps[hi];
            LOG(INFO) << "FINAL_QUEUE_PROP_TAIL_RELAX queue=" << qi
                      << " trigger=" << rec.trigger_kf << " tail_cut=" << tail_cut
                      << " seed_q=" << h.seed_q << " seed_a=" << h.seed_a
                      << " relaxed_score=" << best_relaxed_score[qi] << " hyp=" << hi;
        }
        LOG(INFO) << "FINAL_QUEUE_PROP done hypotheses=" << seed_hyps.size()
                  << " jobs=" << prop_jobs.size()
                  << " strong_hypotheses=" << strong_hyp_count
                  << " relaxed_hypotheses=" << relaxed_hyp_count
                  << " tail_relaxed_queues=" << tail_relaxed_queues.size()
                  << " updated=" << updated;
    }

    struct ConfEdge { int queue_id; int a, q; SE3 T; double overlap_q, inlier; };
    std::vector<ConfEdge> conf_edges;
    std::vector<int> conf_queues;
    std::vector<int> conf_ovn(choices.size(), 0);
    for (int qi = 0; qi < static_cast<int>(scheme_queue_records_.size()); ++qi) {
        if (choices[qi].size() != 3) continue;
        const auto& rec = scheme_queue_records_[qi];
        int ovn = 0, n_has = 0;
        std::vector<int> good_frames;
        double sum_ov = 0.0;
        for (int fi = 0; fi < 3; ++fi) {
            const auto& c = choices[qi][fi];
            if (!c.has) continue;
            ++n_has;
            if (!c.ov_ok) continue;
            ++ovn;
            good_frames.push_back(fi);
            sum_ov += c.r.overlap_q;
        }
        const bool shape_ok = rec.frames.size() == 3 && rec.span < scheme_span_thresh_;
        if (!shape_ok || n_has < 2 || ovn < 2) {
            LOG(INFO) << "FINAL_QUEUE_CONFIDENCE trigger=" << rec.trigger_kf
                      << " has=" << n_has << " ov_ok=" << ovn << " confident=0 reason=coverage";
            continue;
        }
        // Multi-frame sequence consistency: implied query poses from the loop
        // transforms must preserve the small LIO relative motion between the
        // consecutive queue frames.
        int pairs = 0, consistent_pairs = 0;
        double max_pair_dt = 0.0, max_pair_dr = 0.0;
        for (size_t k = 0; k + 1 < good_frames.size(); ++k) {
            const int fi = good_frames[k], fj = good_frames[k + 1];
            if (fj != fi + 1) continue;
            const auto& ci = choices[qi][fi];
            const auto& cj = choices[qi][fj];
            const int qa = rec.frames[fi], qb = rec.frames[fj];
            const SE3 Pa = all_keyframes_[ci.r.a]->GetOptPose() * ci.r.T_refined;
            const SE3 Pb = all_keyframes_[cj.r.a]->GetOptPose() * cj.r.T_refined;
            const SE3 rel_loop = Pa.inverse() * Pb;
            const SE3 rel_lio = all_keyframes_[qa]->GetLIOPose().inverse() * all_keyframes_[qb]->GetLIOPose();
            const SE3 d = rel_lio.inverse() * rel_loop;
            const double dt = d.translation().norm();
            const double dr = d.so3().log().norm() * 180.0 / M_PI;
            ++pairs;
            max_pair_dt = std::max(max_pair_dt, dt);
            max_pair_dr = std::max(max_pair_dr, dr);
            if (dt <= 1.50 && dr <= 8.0) ++consistent_pairs;
            LOG(INFO) << "FINAL_QUEUE_SEQ queue=" << qi << " pair=" << qa << "->" << qb
                      << " a=" << ci.r.a << "," << cj.r.a
                      << " rel_dt=" << dt << " rel_dr=" << dr
                      << " consistent=" << ((dt <= 1.50 && dr <= 8.0) ? 1 : 0);
        }
        const double avg_ov = sum_ov / std::max(1, ovn);
        const bool tail_relaxed = tail_relaxed_queues.count(qi) > 0;
        const bool confident = tail_relaxed
                                   ? (ovn >= 2 && pairs >= 1 && avg_ov >= tail_min_ov)
                                   : (ovn >= 2 && pairs >= 1 && consistent_pairs == pairs && avg_ov >= 0.55);
        LOG(INFO) << "FINAL_QUEUE_CONFIDENCE trigger=" << rec.trigger_kf
                  << " has=" << n_has << " ov_ok=" << ovn << " avg_ov=" << avg_ov
                  << " pairs=" << pairs << " consistent_pairs=" << consistent_pairs
                  << " max_pair_dt=" << max_pair_dt << " max_pair_dr=" << max_pair_dr
                  << " tail_relaxed=" << (tail_relaxed ? 1 : 0)
                  << " confident=" << (confident ? 1 : 0);
        if (!confident) continue;
        conf_queues.push_back(qi);
        conf_ovn[qi] = ovn;
        if (rec.trigger_kf > tail_cut_global) tail_queues.insert(qi);
        for (int fi : good_frames) {
            const auto& c = choices[qi][fi];
            conf_edges.push_back({qi, c.r.a, c.r.q, c.r.T_refined, c.r.overlap_q, c.r.inlier_ratio});
            LOG(INFO) << "FINAL_QUEUE_CONF_EDGE queue=" << qi << " trigger=" << rec.trigger_kf
                      << " frame=" << fi << " a=" << c.r.a << " q=" << c.r.q
                      << " src=" << c.r.source << " inl=" << c.r.inlier_ratio
                      << " ovq=" << c.r.overlap_q << " ovt=" << c.r.overlap_t
                      << " region=" << c.r.region_overlap << " frames=" << c.r.frame_support
                      << " median=" << c.r.median << " p90=" << c.r.p90;
        }
    }
    LOG(INFO) << "FINAL_QUEUE_VERIFY confident_queues=" << conf_queues.size()
              << " confident_edges=" << conf_edges.size();
    if (conf_edges.empty()) {
        LOG(INFO) << "FINAL_QUEUE_VERIFY done changed=false confident_queues=0";
        return;
    }

    // Adaptive final Z weighting: decide whether the loop anchors are on one
    // height level (single-layer/2D-like map) or on clearly different levels
    // (multi-layer/3D map). Criterion: relative anchor-query z offset
    // dz = z(anchor)-z(query) over online-accepted loops + final confident edges;
    // if dz span <= sep -> single-level -> remove the Z-translation term from
    // FINAL new-edge information/weights only (online edges, motion edges and
    // baseline graph keep full Z). If multi-level -> keep full 6D info. Absolute
    // anchor z span is also logged for diagnosis (may include odometry z drift).
    bool adaptive_z_weight = true;
    double adaptive_z_sep = 2.0;
    std::string adaptive_z_criterion = "rel";
    if (const char* v = std::getenv("LIGHTNING_FINAL_ADAPTIVE_Z_WEIGHT")) adaptive_z_weight = (std::atoi(v) > 0);
    if (const char* v = std::getenv("LIGHTNING_FINAL_ADAPTIVE_Z_SEP")) adaptive_z_sep = std::max(0.1, std::atof(v));
    if (const char* v = std::getenv("LIGHTNING_FINAL_ADAPTIVE_Z_CRITERION")) adaptive_z_criterion = v;
    std::vector<double> adaptive_dz;
    std::set<int> adaptive_anchors;
    auto add_z_pair = [&](int a, int q) {
        if (a < 0 || q < 0 || a >= n || q >= n) return;
        const double za = all_keyframes_[a]->GetOptPose().translation().z();
        const double zq = all_keyframes_[q]->GetOptPose().translation().z();
        adaptive_dz.push_back(za - zq);
        adaptive_anchors.insert(a);
    };
    for (const auto& ce : conf_edges) add_z_pair(ce.a, ce.q);
    for (const auto& le : edge_loops_) {
        if (!le || le->Level() != 0) continue;
        add_z_pair(static_cast<int>(le->GetVertex(0)->GetId()), static_cast<int>(le->GetVertex(1)->GetId()));
    }
    double dz_lo = 0.0, dz_hi = 0.0, anz_lo = 0.0, anz_hi = 0.0;
    if (!adaptive_dz.empty()) {
        dz_lo = *std::min_element(adaptive_dz.begin(), adaptive_dz.end());
        dz_hi = *std::max_element(adaptive_dz.begin(), adaptive_dz.end());
        anz_lo = 1e18; anz_hi = -1e18;
        for (int a : adaptive_anchors) {
            const double z = all_keyframes_[a]->GetOptPose().translation().z();
            anz_lo = std::min(anz_lo, z); anz_hi = std::max(anz_hi, z);
        }
    }
    const double dz_span = adaptive_dz.empty() ? 0.0 : (dz_hi - dz_lo);
    const double anchor_z_span = adaptive_dz.empty() ? 0.0 : (anz_hi - anz_lo);
    const bool multi_rel = (!adaptive_dz.empty() && dz_span > adaptive_z_sep);
    const bool multi_abs = (!adaptive_dz.empty() && anchor_z_span > adaptive_z_sep);
    const bool multi_level = (adaptive_z_criterion == "abs") ? multi_abs : multi_rel;
    const bool single_level_z = (adaptive_z_weight && !multi_level);
    Mat6d final_loop_info = info_loops_;
    if (single_level_z) final_loop_info(2, 2) = 0.0;
    LOG(INFO) << "FINAL_ADAPTIVE_Z enabled=" << (adaptive_z_weight ? 1 : 0)
              << " criterion=" << adaptive_z_criterion
              << " sep=" << adaptive_z_sep
              << " pairs=" << adaptive_dz.size()
              << " anchors=" << adaptive_anchors.size()
              << " dz_range=[" << dz_lo << "," << dz_hi << "] dz_span=" << dz_span
              << " anchor_z_range=[" << anz_lo << "," << anz_hi << "] anchor_z_span=" << anchor_z_span
              << " multi_rel=" << (multi_rel ? 1 : 0) << " multi_abs=" << (multi_abs ? 1 : 0)
              << " mode=" << (multi_level ? "multi_level" : "single_level")
              << " final_edge_z_weight=" << (single_level_z ? 0 : 1);

    // Final optimization: confident queues are inserted directly, one queue at a
    // time, in confidence order. No pre-optimization outlier-chi2 / max_dt gate
    // (accumulated drift makes those large); post-optimization cost and chi2 are
    // reported as diagnostics. A queue is kept only if the solve is finite and
    // lowers the current graph cost; otherwise that queue is rolled back.
    auto queue_strength = [&](int qi) {
        const auto& rec = scheme_queue_records_[qi];
        (void)rec;
        double avg = 0.0; int n = 0;
        for (int fi = 0; fi < 3; ++fi) {
            const auto& c = choices[qi][fi];
            if (c.has && c.ov_ok) { avg += c.r.overlap_q; ++n; }
        }
        return (n > 0 ? avg / n : 0.0);
    };
    // Cooldown config is read before ordering: with cooldown enabled trial order
    // is chronological (trigger ascending), so the earlier queue in a pair wins;
    // with cooldown disabled (weighted mode), use the original L18 confidence order.
    // Weighted final-edge scheme: cooldown off by default (enable explicitly to
    // use the optional final loop cooldown experiment).
    int final_cooldown_kf = 0;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_COOLDOWN_KF")) final_cooldown_kf = std::max(0, std::atoi(v));
    const bool chronological_trial = (final_cooldown_kf > 0);
    if (chronological_trial) {
        std::sort(conf_queues.begin(), conf_queues.end(), [&](int a, int b) {
            if (scheme_queue_records_[a].trigger_kf != scheme_queue_records_[b].trigger_kf)
                return scheme_queue_records_[a].trigger_kf < scheme_queue_records_[b].trigger_kf;
            return queue_strength(a) > queue_strength(b);
        });
    } else {
        std::sort(conf_queues.begin(), conf_queues.end(), [&](int a, int b) {
            return queue_strength(a) > queue_strength(b);
        });
    }
    LOG(INFO) << "FINAL_QUEUE_ORDER " << (chronological_trial ? "trigger_ascending" : "confidence_strength");
    std::vector<SE3> before(n);
    for (int i = 0; i < n; ++i) before[i] = all_keyframes_[i]->GetOptPose();
    miao::OptimizerConfig oc(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                             miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    oc.incremental_mode_ = false;
    oc.parallel_ = false;
    auto opt = miao::SetupOptimizer<6, 3>(oc);
    // Final correction window: only the most recent W keyframes are free;
    // the older prefix is fixed so tail corrections cannot warp earlier map.
    int final_window_kf = 100;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_WINDOW_KF")) final_window_kf = std::max(0, std::atoi(v));
    const int final_free_start = (final_window_kf > 0 ? std::max(0, n - final_window_kf) : 0);
    LOG(INFO) << "FINAL_QUEUE_WINDOW kf=" << final_window_kf
              << " free_start=" << final_free_start << " free_n=" << (n - final_free_start);
    std::vector<std::shared_ptr<miao::VertexSE3>> verts(n);
    for (int i = 0; i < n; ++i) {
        auto v = std::make_shared<miao::VertexSE3>();
        v->SetId(i);
        v->SetEstimate(all_keyframes_[i]->GetOptPose());
        if (i == 0 || i < final_free_start) v->SetFixed(true);
        opt->AddVertex(v);
        verts[i] = v;
    }
    for (int i = 1; i < n; ++i) {
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, verts[i - 1]);
        e->SetVertex(1, verts[i]);
        e->SetMeasurement(all_keyframes_[i - 1]->GetLIOPose().inverse() * all_keyframes_[i]->GetLIOPose());
        e->SetInformation(info_motion_);
        opt->AddEdge(e);
    }
    for (const auto& le : edge_loops_) {
        if (!le || le->Level() != 0) continue;
        const int a = static_cast<int>(le->GetVertex(0)->GetId());
        const int q = static_cast<int>(le->GetVertex(1)->GetId());
        if (a < 0 || q < 0 || a >= n || q >= n) continue;
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, verts[a]);
        e->SetVertex(1, verts[q]);
        e->SetMeasurement(le->GetMeasurement());
        e->SetInformation(le->Information());
        auto rk = std::make_shared<miao::RobustKernelCauchy>();
        rk->SetDelta(options_.rk_loop_th_);
        e->SetRobustKernel(rk);
        opt->AddEdge(e);
    }
    opt->InitializeOptimization();
    opt->Optimize(20);
    double current_cost = opt->ActiveChi2();
    const double base_cost = current_cost;
    LOG(INFO) << "FINAL_QUEUE_VERIFY baseline cost=" << base_cost;

    double tail_weight = 1.0;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_TAIL_WEIGHT")) tail_weight = std::max(0.0, std::atof(v));
    bool tail_require_full3 = true;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_TAIL_REQUIRE_FULL3")) tail_require_full3 = (std::atoi(v) > 0);
    // Post-optimization robustness gates (not pre-optimization chi2/max_dt):
    // 1) tail queue shift sanity; 2) multi-queue tail requires all 3 frames;
    // 3) every accepted queue's post-opt edge chi2 must be finite and bounded.
    double tail_shift_dt_max = 15.0, tail_shift_dr_max = 25.0, post_chi2_max = 150.0;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_TAIL_SHIFT_DT_MAX")) tail_shift_dt_max = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_TAIL_SHIFT_DR_MAX")) tail_shift_dr_max = std::atof(v);
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_POST_CHI2_MAX")) post_chi2_max = std::atof(v);
    LOG(INFO) << "FINAL_QUEUE_ROBUST weight=" << tail_weight
              << " tail_shift_dt_max=" << tail_shift_dt_max
              << " tail_shift_dr_max=" << tail_shift_dr_max
              << " post_chi2_max=" << post_chi2_max
              << " tail_require_full3=" << (tail_require_full3 ? 1 : 0);
    int accepted_queues_n = 0, rejected_queues_n = 0, accepted_edges_n = 0, cooldown_skipped_n = 0;
    struct FinalWeightEdge {
        std::shared_ptr<miao::EdgeSE3> e;
        int queue_id = -1, a = -1, q = -1;
        double base_w = 1.0;
        double last_factor = 1.0;
    };
    std::vector<FinalWeightEdge> final_weight_edges;
    // Final loop acceptance cooldown (history based): before accepting candidate
    // queue qi, inspect the cooldown_kf keyframes immediately preceding the queue's
    // first query frame (qhead-cooldown_kf .. qhead-1). If any ONLINE-accepted loop
    // query or previously FINAL-accepted loop query falls in that window, skip the
    // candidate (cooldown). This makes final respect both online and final loop
    // reception history, matching the online cooldown_kf=20 requirement.
    std::set<int> final_accepted_qids;
    int last_accepted_trigger = -1000000;
    LOG(INFO) << "FINAL_QUEUE_COOLDOWN cooldown_kf=" << final_cooldown_kf
              << " online_scheme_cooldown=" << scheme_cooldown_kf_
              << " rule=history(qhead-cooldown_kf..qhead-1; online_accepted+final_accepted)"
              << " online_accepted_queries=" << accepted_queries.size();
    for (int qi : conf_queues) {
        const int trig = scheme_queue_records_[qi].trigger_kf;
        int qhead = trig;
        if (!scheme_queue_records_[qi].frames.empty())
            qhead = *std::min_element(scheme_queue_records_[qi].frames.begin(), scheme_queue_records_[qi].frames.end());
        const int win_lo = qhead - final_cooldown_kf;
        const int win_hi = qhead - 1;
        std::vector<int> online_hits, final_hits;
        if (final_cooldown_kf > 0) {
            for (int id : accepted_queries) if (id >= win_lo && id <= win_hi) online_hits.push_back(id);
            for (int id : final_accepted_qids) if (id >= win_lo && id <= win_hi) final_hits.push_back(id);
        }
        const bool cooldown_blocked = (final_cooldown_kf > 0 && (!online_hits.empty() || !final_hits.empty()));
        if (cooldown_blocked) {
            ++cooldown_skipped_n;
            std::ostringstream oh, fh;
            for (size_t k = 0; k < online_hits.size(); ++k) oh << (k ? "," : "") << online_hits[k];
            for (size_t k = 0; k < final_hits.size(); ++k) fh << (k ? "," : "") << final_hits[k];
            LOG(INFO) << "FINAL_QUEUE_VERIFY cooldown_skip queue=" << qi
                      << " trigger=" << trig << " qhead=" << qhead
                      << " window=[" << win_lo << "," << win_hi << "]"
                      << " online_hits=[" << oh.str() << "] final_hits=[" << fh.str() << "]"
                      << " cooldown_kf=" << final_cooldown_kf;
            continue;
        }
        std::vector<SE3> pre(n);
        for (int i = 0; i < n; ++i) pre[i] = verts[i]->Estimate();
        std::vector<std::shared_ptr<miao::EdgeSE3>> qedges;
        std::vector<double> qbase_weights;
        int cnt = 0;
        for (const auto& ce : conf_edges) if (ce.queue_id == qi) ++cnt;
        cnt = std::max(1, cnt);
        for (const auto& ce : conf_edges) {
            if (ce.queue_id != qi) continue;
            auto e = std::make_shared<miao::EdgeSE3>();
            e->SetVertex(0, verts[ce.a]);
            e->SetVertex(1, verts[ce.q]);
            e->SetMeasurement(ce.T);
            const bool edge_is_tail = tail_queues.count(qi) > 0;
            const double w = (edge_is_tail ? tail_weight : 1.0) / static_cast<double>(cnt);
            e->SetInformation(final_loop_info * w);
            // confident loop: no robust kernel; post-opt chi2 is diagnostic only
            e->SetRobustKernel(nullptr);
            opt->AddEdge(e);
            qedges.push_back(e);
            qbase_weights.push_back(w);
        }
        opt->InitializeOptimization();
        const double cost0 = opt->ActiveChi2();
        const int ret = opt->Optimize(80);
        const double cost1 = opt->ActiveChi2();
        double dt = 0.0, dr = 0.0;
        for (int i = 0; i < n; ++i) {
            const SE3 d = pre[i].inverse() * verts[i]->Estimate();
            dt = std::max(dt, d.translation().norm());
            dr = std::max(dr, d.so3().log().norm() * 180.0 / M_PI);
        }
        // A single confident queue is accepted directly by the confidence
        // gate (no chi2/max_dt); with multiple confident queues, a trial must
        // improve on the baseline global cost (cluster validation is still TODO).
        const bool is_tail_relaxed = tail_relaxed_queues.count(qi) > 0;
        const bool is_tail = tail_queues.count(qi) > 0;
        double max_post_chi2 = 0.0;
        for (auto& e : qedges) {
            // Fixed-window trials whose both endpoints are fixed are not in the
            // optimizer's active set, so their cached error_ was never initialized.
            // Recompute explicitly before reading Chi2 (and before accepting/rejecting).
            e->ComputeError();
            const double c = e->Chi2();
            if (!std::isfinite(c) || c > max_post_chi2) max_post_chi2 = c;
        }
        const bool shift_ok = !is_tail || (dt <= tail_shift_dt_max && dr <= tail_shift_dr_max);
        const bool multi_tail_frames_ok = !(is_tail && tail_require_full3 && conf_queues.size() > 1 && conf_ovn[qi] < 3);
        const bool post_ok = std::isfinite(max_post_chi2) && max_post_chi2 <= post_chi2_max;
        // Confident tail queues (after the last online-accepted loop) are
        // accepted directly (no baseline-cost / pre-chi2 veto), but still need
        // post-optimization robustness: bounded shift, full 3-frame support for
        // multi-queue tails, and bounded post-opt chi2.
        const bool base_accept = std::isfinite(cost1) && ret >= 0 &&
                                 ((is_tail && tail_direct_enable) || conf_queues.size() == 1 ||
                                  cost1 < base_cost);
        const bool accept = base_accept && shift_ok && multi_tail_frames_ok && post_ok;
        LOG(INFO) << "FINAL_QUEUE_VERIFY try_queue=" << qi
                  << " trigger=" << scheme_queue_records_[qi].trigger_kf
                  << " edges=" << qedges.size() << " strength=" << queue_strength(qi)
                  << " tail=" << (is_tail ? 1 : 0)
                  << " tail_relaxed=" << (is_tail_relaxed ? 1 : 0)
                  << " tail_ok_frames=" << (multi_tail_frames_ok ? 1 : 0)
                  << " frames=" << conf_ovn[qi]
                  << " ret=" << ret << " cost=" << cost0 << "->" << cost1
                  << " dt=" << dt << " dr=" << dr
                  << " max_post_chi2=" << max_post_chi2
                  << " shift_ok=" << (shift_ok ? 1 : 0)
                  << " post_ok=" << (post_ok ? 1 : 0)
                  << " accept=" << (accept ? 1 : 0);
        if (accept) {
            current_cost = cost1;
            ++accepted_queues_n;
            accepted_edges_n += static_cast<int>(qedges.size());
            last_accepted_trigger = std::max(last_accepted_trigger, trig);
            for (const auto& ce : conf_edges) if (ce.queue_id == qi) final_accepted_qids.insert(ce.q);
            for (size_t k = 0; k < qedges.size(); ++k)
                LOG(INFO) << "FINAL_QUEUE_EDGE_CHI2 queue=" << qi << " idx=" << k
                          << " post=" << qedges[k]->Chi2();
            size_t qk = 0;
            for (const auto& ce : conf_edges) {
                if (ce.queue_id != qi) continue;
                if (qk < qedges.size())
                    final_weight_edges.push_back({qedges[qk], qi, ce.a, ce.q, qbase_weights[qk]});
                ++qk;
                LOG(INFO) << "FINAL_QUEUE_EDGE_ACCEPT q=" << ce.q << " a=" << ce.a
                          << " queue=" << qi
                          << " tier=" << (tail_queues.count(qi) > 0
                                              ? (tail_relaxed_queues.count(qi) > 0 ? "tail_relaxed"
                                                                                    : "tail_strict")
                                              : "strict")
                          << " ovq=" << ce.overlap_q
                          << " inl=" << ce.inlier;
            }
        } else {
            ++rejected_queues_n;
            for (int i = 0; i < n; ++i) verts[i]->SetEstimate(pre[i]);
            for (auto& e : qedges) opt->RemoveEdge(e);
            opt->InitializeOptimization();
            opt->Optimize(20);  // restore the accepted baseline state after a rejected queue trial
            current_cost = opt->ActiveChi2();
            LOG(INFO) << "FINAL_QUEUE_EDGE_REJECT queue=" << qi
                      << " restored_cost=" << current_cost;
        }
    }
    // All-final-accepted-edge weighting (IRLS on post-opt chi2). All accepted
    // loop edges (strict + tail) keep their base queue weight, multiplied by
    // f = min(1, ref / chi2) clamped at min_w. Re-optimize after each reweight.
    bool all_weight = true;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_ALL_WEIGHT")) all_weight = (std::atoi(v) > 0);
    double weight_ref = 20.0, weight_min = 0.05;
    int weight_iters = 2;
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_WEIGHT_REF")) weight_ref = std::max(1e-6, std::atof(v));
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_WEIGHT_MIN")) weight_min = std::max(0.0, std::atof(v));
    if (const char* v = std::getenv("LIGHTNING_FINAL_QUEUE_WEIGHT_ITERS")) weight_iters = std::max(0, std::atoi(v));
    LOG(INFO) << "FINAL_QUEUE_WEIGHT_MODE all_weight=" << (all_weight ? 1 : 0)
              << " ref_chi2=" << weight_ref << " min_w=" << weight_min
              << " iters=" << weight_iters << " edges=" << final_weight_edges.size();
    if (all_weight && !final_weight_edges.empty()) {
        for (int it = 0; it < weight_iters; ++it) {
            for (auto& rec : final_weight_edges) {
                const double chi = rec.e->Chi2();
                double factor = 1.0;
                if (!std::isfinite(chi)) factor = weight_min;
                else if (chi > weight_ref) factor = std::max(weight_min, weight_ref / std::max(chi, 1e-12));
                rec.last_factor = factor;
                rec.e->SetInformation(final_loop_info * rec.base_w * factor);
                LOG(INFO) << "FINAL_QUEUE_WEIGHT_EDGE iter=" << it
                          << " queue=" << rec.queue_id << " q=" << rec.q << " a=" << rec.a
                          << " base_w=" << rec.base_w << " chi=" << chi
                          << " factor=" << factor << " w=" << (rec.base_w * factor);
            }
            opt->InitializeOptimization();
            const int retw = opt->Optimize(80);
            current_cost = opt->ActiveChi2();
            LOG(INFO) << "FINAL_QUEUE_WEIGHT iter=" << it << " ret=" << retw
                      << " cost=" << current_cost << " edges=" << final_weight_edges.size();
        }
        for (const auto& rec : final_weight_edges) {
            LOG(INFO) << "FINAL_QUEUE_WEIGHT_FINAL queue=" << rec.queue_id
                      << " q=" << rec.q << " a=" << rec.a
                      << " chi=" << rec.e->Chi2() << " factor=" << rec.last_factor
                      << " w=" << (rec.base_w * rec.last_factor);
        }
    }

    double max_t = 0.0, max_r = 0.0;
    for (int i = 0; i < n; ++i) {
        const SE3 d = before[i].inverse() * verts[i]->Estimate();
        max_t = std::max(max_t, d.translation().norm());
        max_r = std::max(max_r, d.so3().log().norm() * 180.0 / M_PI);
    }
    if (options_.with_height_) {
        final_queue_height_edges_.clear();
        for (const auto& rec : final_weight_edges) {
            HeightFinalLoopEdge e;
            e.a = rec.a; e.q = rec.q;
            e.measurement = rec.e->GetMeasurement();
            e.information = rec.e->Information();
            final_queue_height_edges_.push_back(e);
        }
    }
    const bool changed = accepted_queues_n > 0;
    if (changed) {
        for (int i = 0; i < n; ++i) {
            const SE3 p = verts[i]->Estimate();
            all_keyframes_[i]->SetOptPose(p);
            if (i < static_cast<int>(kf_vert_.size())) kf_vert_[i]->SetEstimate(p);
        }
    }
    LOG(INFO) << "FINAL_QUEUE_VERIFY done changed=" << (changed ? "true" : "false")
              << " confident_queues=" << conf_queues.size()
              << " accepted_queues=" << accepted_queues_n
              << " rejected_queues=" << rejected_queues_n
              << " accepted_edges=" << accepted_edges_n
              << " cooldown_skipped=" << cooldown_skipped_n
              << " base_cost=" << base_cost << " final_cost=" << current_cost
              << " max_shift_t=" << max_t << " max_shift_r_deg=" << max_r;
}

void LoopClosing::RunOnlineWindowOptimization(int trigger_id, size_t new_edge_start, bool do_outlier) {
    const int n_all = static_cast<int>(kf_vert_.size());
    const int W = std::max(1, online_window_kf_);
    const int free_start = std::max(0, trigger_id - W + 1);
    const int free_end = std::min(trigger_id, n_all - 1);
    LOG(INFO) << "ONLINE_WINDOW begin: trigger=" << trigger_id << " W=" << W
              << " free=[" << free_start << "," << free_end << "]"
              << " free_n=" << (free_end - free_start + 1)
              << " fixed_prefix=" << free_start;

    std::map<int, std::shared_ptr<miao::VertexSE3>> old_verts;
    std::map<int, SE3> base_pose;
    for (const auto& v : kf_vert_) {
        old_verts[v->GetId()] = v;
        base_pose[v->GetId()] = v->Estimate();
    }

    miao::OptimizerConfig config(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                 miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    config.incremental_mode_ = false;
    auto win_opt = miao::SetupOptimizer<6, 3>(config);
    std::vector<std::shared_ptr<miao::VertexSE3>> wverts(n_all, nullptr);
    for (int id = 0; id <= free_end; ++id) {
        if (!old_verts.count(id)) continue;
        auto v = std::make_shared<miao::VertexSE3>();
        v->SetId(id);
        v->SetEstimate(base_pose[id]);
        v->SetFixed(id < free_start);
        win_opt->AddVertex(v);
        wverts[id] = v;
    }

    int active_motion = 0;
    for (int id = 1; id <= free_end; ++id) {
        for (int lag = 1; lag <= 2; ++lag) {
            const int prev = id - lag;
            if (prev < 0 || !wverts[id] || !wverts[prev]) continue;
            if (prev < free_start && id < free_start) continue;
            auto e = std::make_shared<miao::EdgeSE3>();
            e->SetVertex(0, wverts[prev]);
            e->SetVertex(1, wverts[id]);
            e->SetMeasurement(all_keyframes_.at(prev)->GetLIOPose().inverse() *
                              all_keyframes_.at(id)->GetLIOPose());
            e->SetInformation(info_motion_);
            win_opt->AddEdge(e);
            ++active_motion;
        }
    }
    // with_height is deliberately NOT applied to loop/window geometry. It is
    // solved once after all loop acceptance in ApplyHeightConsistency().

    int active_loops = 0, skipped_fixed_loops = 0;
    std::vector<std::shared_ptr<miao::EdgeSE3>> win_loop_edges(edge_loops_.size(), nullptr);
    for (size_t li = 0; li < edge_loops_.size(); ++li) {
        const auto& e = edge_loops_[li];
        if (!e || e->Level() != 0) continue;
        const int a = static_cast<int>(e->GetVertex(0)->GetId());
        const int q = static_cast<int>(e->GetVertex(1)->GetId());
        if (a < 0 || q < 0 || a >= static_cast<int>(wverts.size()) || q >= static_cast<int>(wverts.size())) continue;
        if (!wverts[a] || !wverts[q]) continue;
        if (a < free_start && q < free_start) { ++skipped_fixed_loops; continue; }
        auto ne = std::make_shared<miao::EdgeSE3>();
        ne->SetVertex(0, wverts[a]);
        ne->SetVertex(1, wverts[q]);
        ne->SetMeasurement(e->GetMeasurement());
        ne->SetInformation(e->Information());
        if (do_outlier && li >= new_edge_start) {
            // Preserve L0/L13 backend outlier semantics: the newly added loop
            // edges get the same Cauchy kernel for the window solve.
            auto rk = std::make_shared<miao::RobustKernelCauchy>();
            rk->SetDelta(options_.rk_loop_th_);
            ne->SetRobustKernel(rk);
        } else {
            ne->SetRobustKernel(nullptr);
        }
        win_opt->AddEdge(ne);
        win_loop_edges[li] = ne;
        ++active_loops;
    }
    LOG(INFO) << "ONLINE_WINDOW edges: active_motion=" << active_motion
              << " active_loop=" << active_loops
              << " skipped_fixed_loop=" << skipped_fixed_loops;
    win_opt->InitializeOptimization();
    const int ret = win_opt->Optimize(30);
    LOG(INFO) << "ONLINE_WINDOW optimize: ret=" << ret << " chi2=" << win_opt->ActiveChi2()
              << " robust_chi2=" << win_opt->ActiveRobustChi2();

    int window_rejected_new = 0;
    if (do_outlier && scheme_queue_fallback_weight_ && scheme_queue_fallback_chi2_) {
        // Window + queue-level rule:
        //   - queue has any backend-accepted edge -> normal accept/reject, no weighting
        //   - queue has NO accepted edge -> weight chosen-query edges by
        //     GICP_quality * min(1, 1.04 / mean_chi2), keep them Level0
        int new_pass = 0, new_fail = 0, finite_n = 0;
        double sum_chi2 = 0.0;
        for (size_t li = new_edge_start; li < edge_loops_.size(); ++li) {
            auto& ge = edge_loops_[li];
            auto& we = win_loop_edges[li];
            if (!ge || ge->Level() != 0 || !we || we->Level() != 0) continue;
            if (!ge->GetRobustKernel()) continue;
            const double chi2 = we->Chi2();
            const double delta = ge->GetRobustKernel()->Delta();
            if (std::isfinite(chi2)) { sum_chi2 += chi2; ++finite_n; }
            if (std::isfinite(chi2) && chi2 <= delta) ++new_pass;
            else ++new_fail;
        }
        if (new_pass == 0 && new_fail > 0) {
            const double mean_chi2 = (finite_n > 0 ? sum_chi2 / finite_n : 1e9);
            const double w_queue = std::min(1.0, 1.04 / std::max(mean_chi2, 1.04));
            int weighted = 0;
            for (size_t li = new_edge_start; li < edge_loops_.size(); ++li) {
                auto& ge = edge_loops_[li];
                auto& we = win_loop_edges[li];
                if (!ge || ge->Level() != 0 || !we || we->Level() != 0) continue;
                if (!ge->GetRobustKernel()) continue;
                const double chi2 = we->Chi2();
                const double gq = (li < scheme_edge_gicp_q_.size() ? scheme_edge_gicp_q_[li] : 1.0);
                const double w = std::max(1e-4, std::min(1.0, gq) * w_queue);
                const Mat6d base_info = ge->Information();
                ge->SetInformation(base_info * w);
                ge->SetRobustKernel(nullptr);
                we->SetInformation(ge->Information());
                we->SetRobustKernel(nullptr);
                ++weighted;
                LOG(INFO) << "ONLINE_WINDOW_QUEUE_FALLBACK_WEIGHT q=" << ge->GetVertex(1)->GetId()
                          << " a=" << ge->GetVertex(0)->GetId()
                          << " chi2=" << chi2 << " gicp_q=" << gq
                          << " mean_chi2=" << mean_chi2 << " w_queue=" << w_queue
                          << " w=" << w;
            }
            for (int id = 0; id <= free_end; ++id) {
                if (wverts[id] && id >= free_start) wverts[id]->SetEstimate(base_pose[id]);
            }
            win_opt->InitializeOptimization();
            const int ret2 = win_opt->Optimize(30);
            LOG(INFO) << "ONLINE_WINDOW_QUEUE_FALLBACK done q=" << trigger_id
                      << " accepted=" << new_pass << " rejected=" << new_fail
                      << " mean_chi2=" << mean_chi2 << " w_queue=" << w_queue
                      << " weighted=" << weighted << " ret=" << ret2
                      << " chi2=" << win_opt->ActiveChi2();
        } else if (new_pass > 0) {
            std::vector<int> rej_idx;
            for (size_t li = new_edge_start; li < edge_loops_.size(); ++li) {
                auto& ge = edge_loops_[li];
                auto& we = win_loop_edges[li];
                if (!ge || ge->Level() != 0 || !we || we->Level() != 0) continue;
                if (!ge->GetRobustKernel()) continue;
                const double chi2 = we->Chi2();
                const double delta = ge->GetRobustKernel()->Delta();
                if (!std::isfinite(chi2) || chi2 > delta) rej_idx.push_back(static_cast<int>(li));
            }
            for (int li : rej_idx) {
                edge_loops_[li]->SetLevel(1);
                if (win_loop_edges[li]) win_loop_edges[li]->SetLevel(1);
                LOG(INFO) << "ONLINE_WINDOW outlier reject li=" << li
                          << " q=" << edge_loops_[li]->GetVertex(1)->GetId()
                          << " a=" << edge_loops_[li]->GetVertex(0)->GetId()
                          << " chi2=" << win_loop_edges[li]->Chi2();
            }
            for (size_t li = new_edge_start; li < edge_loops_.size(); ++li) {
                auto& ge = edge_loops_[li];
                if (ge && ge->Level() == 0 && ge->GetRobustKernel() != nullptr) ge->SetRobustKernel(nullptr);
                if (win_loop_edges[li] && win_loop_edges[li]->Level() == 0) win_loop_edges[li]->SetRobustKernel(nullptr);
            }
            if (!rej_idx.empty()) {
                for (int id = 0; id <= free_end; ++id) {
                    if (wverts[id] && id >= free_start) wverts[id]->SetEstimate(base_pose[id]);
                }
                win_opt->InitializeOptimization();
                const int ret2 = win_opt->Optimize(30);
                LOG(INFO) << "ONLINE_WINDOW reoptimize after outlier: ret=" << ret2
                          << " chi2=" << win_opt->ActiveChi2();
                window_rejected_new = static_cast<int>(rej_idx.size());
            }
            LOG(INFO) << "ONLINE_WINDOW outlier done: rejected=" << window_rejected_new
                      << " new_edges=" << (edge_loops_.size() - new_edge_start);
        }
    } else if (do_outlier) {
        std::vector<int> rej_idx;
        for (size_t li = new_edge_start; li < edge_loops_.size(); ++li) {
            auto& ge = edge_loops_[li];
            auto& we = win_loop_edges[li];
            if (!ge || ge->Level() != 0 || !we || we->Level() != 0) continue;
            if (!ge->GetRobustKernel()) continue;
            const double chi2 = we->Chi2();
            const double delta = ge->GetRobustKernel()->Delta();
            if (!std::isfinite(chi2) || chi2 > delta) {
                rej_idx.push_back(static_cast<int>(li));
            }
        }
        if (!rej_idx.empty()) {
            // Roll back the window solve, mark rejected edges Level1, and re-solve
            // the same last-W window with only accepted edges.
            for (int li : rej_idx) {
                edge_loops_[li]->SetLevel(1);
                if (win_loop_edges[li]) win_loop_edges[li]->SetLevel(1);
                LOG(INFO) << "ONLINE_WINDOW outlier reject li=" << li
                          << " q=" << edge_loops_[li]->GetVertex(1)->GetId()
                          << " a=" << edge_loops_[li]->GetVertex(0)->GetId()
                          << " chi2=" << win_loop_edges[li]->Chi2();
            }
            for (int id = 0; id <= free_end; ++id) {
                if (wverts[id] && id >= free_start) wverts[id]->SetEstimate(base_pose[id]);
            }
            win_opt->InitializeOptimization();
            const int ret2 = win_opt->Optimize(30);
            LOG(INFO) << "ONLINE_WINDOW reoptimize after outlier: ret=" << ret2
                      << " chi2=" << win_opt->ActiveChi2();
            window_rejected_new = static_cast<int>(rej_idx.size());
        }
        // Accepted new edges are Level0; finalize them like L0 PoseOptimization.
        for (size_t li = new_edge_start; li < edge_loops_.size(); ++li) {
            auto& ge = edge_loops_[li];
            if (ge && ge->Level() == 0 && ge->GetRobustKernel() != nullptr) {
                ge->SetRobustKernel(nullptr);
            }
        }
        int new_count = 0;
        for (size_t li = new_edge_start; li < edge_loops_.size(); ++li) if (edge_loops_[li]) ++new_count;
        LOG(INFO) << "ONLINE_WINDOW outlier done: rejected=" << window_rejected_new
                  << " new_edges=" << new_count;
    }

    int free_changed = 0, prefix_changed = 0;
    double max_trans = 0.0, max_rot = 0.0;
    for (int id = 0; id <= free_end; ++id) {
        if (!wverts[id]) continue;
        if (id < free_start) {
            const SE3 rel = base_pose[id].inverse() * wverts[id]->Estimate();
            if (rel.translation().norm() > 1e-7 || rel.so3().log().norm() > 1e-7) ++prefix_changed;
            continue;
        }
        const SE3 updated = wverts[id]->Estimate();
        const SE3 delta = base_pose[id].inverse() * updated;
        if (delta.translation().norm() > 1e-7 || delta.so3().log().norm() > 1e-7) ++free_changed;
        max_trans = std::max(max_trans, delta.translation().norm());
        max_rot = std::max(max_rot, delta.so3().log().norm() * 180.0 / M_PI);
        all_keyframes_.at(id)->SetOptPose(updated);
        if (old_verts.count(id)) old_verts[id]->SetEstimate(updated);
    }
    LOG(INFO) << "ONLINE_WINDOW done: free=[" << free_start << "," << free_end
              << "] free_changed=" << free_changed << " prefix_changed=" << prefix_changed
              << " max_trans=" << max_trans << " max_rot_deg=" << max_rot;
}

void LoopClosing::ApplyHeightConsistency() {
    if (!options_.with_height_ || all_keyframes_.size() < 2) return;
    const int n = static_cast<int>(all_keyframes_.size());
    miao::OptimizerConfig oc(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                             miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    oc.incremental_mode_ = false;
    oc.parallel_ = false;
    auto opt = miao::SetupOptimizer<6, 3>(oc);
    std::vector<std::shared_ptr<miao::VertexSE3>> verts(n);
    for (int i = 0; i < n; ++i) {
        auto v = std::make_shared<miao::VertexSE3>();
        v->SetId(i);
        v->SetEstimate(all_keyframes_[i]->GetOptPose());
        if (i == 0) v->SetFixed(true);
        opt->AddVertex(v);
        verts[i] = v;
    }
    int motion_n = 0, online_loop_n = 0, stored_loop_n = 0, height_n = 0;
    for (int i = 1; i < n; ++i) {
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, verts[i - 1]);
        e->SetVertex(1, verts[i]);
        e->SetMeasurement(all_keyframes_[i - 1]->GetLIOPose().inverse() * all_keyframes_[i]->GetLIOPose());
        e->SetInformation(info_motion_);
        opt->AddEdge(e);
        ++motion_n;
    }
    // Online-accepted (and, in the generic final path, final-accepted) loop edges.
    for (const auto& le : edge_loops_) {
        if (!le || le->Level() != 0) continue;
        const int a = static_cast<int>(le->GetVertex(0)->GetId());
        const int q = static_cast<int>(le->GetVertex(1)->GetId());
        if (a < 0 || q < 0 || a >= n || q >= n) continue;
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, verts[a]);
        e->SetVertex(1, verts[q]);
        e->SetMeasurement(le->GetMeasurement());
        e->SetInformation(le->Information());
        auto rk = std::make_shared<miao::RobustKernelCauchy>();
        rk->SetDelta(options_.rk_loop_th_);
        e->SetRobustKernel(rk);
        opt->AddEdge(e);
        ++online_loop_n;
    }
    // Final-queue accepted edges (stored with their final IRLS information).
    for (const auto& fe : final_queue_height_edges_) {
        if (fe.a < 0 || fe.q < 0 || fe.a >= n || fe.q >= n) continue;
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, verts[fe.a]);
        e->SetVertex(1, verts[fe.q]);
        e->SetMeasurement(fe.measurement);
        e->SetInformation(fe.information);
        opt->AddEdge(e);
        ++stored_loop_n;
    }
    // Same absolute z=0 prior as before, but now applied only after all loop
    // acceptance and final loop optimization completed.
    const double height_info = 1.0 / (options_.height_noise_ * options_.height_noise_);
    for (int i = 1; i < n; ++i) {
        auto e = std::make_shared<miao::EdgeHeightPrior>();
        e->SetVertex(0, verts[i]);
        e->SetMeasurement(0);
        e->SetInformation(Mat1d::Identity() * height_info);
        opt->AddEdge(e);
        ++height_n;
    }
    std::vector<SE3> before(n);
    for (int i = 0; i < n; ++i) before[i] = all_keyframes_[i]->GetOptPose();
    opt->InitializeOptimization();
    opt->SetVerbose(false);
    const int ret = opt->Optimize(100);
    double max_t = 0.0, max_r = 0.0, sum_t = 0.0;
    for (int i = 0; i < n; ++i) {
        const SE3 p = verts[i]->Estimate();
        const SE3 d = before[i].inverse() * p;
        max_t = std::max(max_t, d.translation().norm());
        max_r = std::max(max_r, d.so3().log().norm() * 180.0 / M_PI);
        sum_t += d.translation().norm();
        all_keyframes_[i]->SetOptPose(p);
        if (i < static_cast<int>(kf_vert_.size()) && kf_vert_[i]) kf_vert_[i]->SetEstimate(p);
        if (optimizer_) {
            if (auto ov = std::dynamic_pointer_cast<miao::VertexSE3>(optimizer_->GetVertex(i))) ov->SetEstimate(p);
        }
    }
    LOG(INFO) << "HEIGHT_FINAL done ret=" << ret << " kfs=" << n
              << " motion_edges=" << motion_n << " online_loops=" << online_loop_n
              << " final_loops=" << stored_loop_n << " height_priors=" << height_n
              << " height_noise=" << options_.height_noise_
              << " mean_shift_t=" << (sum_t / std::max(1, n))
              << " max_shift_t=" << max_t << " max_shift_r_deg=" << max_r;
}

void LoopClosing::RunFinalOptimization() {
    if (!final_opt_enabled_ || !scheme_enabled_) return;
    if (final_queue_verify_enabled_) {
        RunRejectedQueueFinal();
        if (options_.with_height_) ApplyHeightConsistency();
        return;
    }
    if (final_surface_enabled_) {
        RunSurfaceFinal();
        if (options_.with_height_) ApplyHeightConsistency();
        return;
    }
    if (kf_vert_.empty() || kf_vert_.size() != all_keyframes_.size()) {
        LOG(WARNING) << "FINAL_OPT skip: vertex/keyframe size mismatch verts=" << kf_vert_.size()
                     << " kfs=" << all_keyframes_.size();
        return;
    }
    const int n = static_cast<int>(all_keyframes_.size());
    LOG(INFO) << "FINAL_OPT start kfs=" << n << " tail_n=" << final_tail_n_
              << " topk=" << final_tail_top_k_ << " res_t_max=" << final_tail_res_t_max_
              << " res_r_max=" << final_tail_res_r_max_;

    // 1) Re-detect final tail queries that were not selected online, using ALL
    // old anchors (no anchor spacing filter) so a missed tail loop like q716
    // can be recovered.
    std::vector<LoopCandidate> final_edges;
    if (final_tail_n_ > 0) {
        const int qlo = std::max(0, n - final_tail_n_);
        for (int qi = qlo; qi < n; ++qi) {
            if (scheme_selected_queries_.count(qi)) {
                LOG(INFO) << "FINAL_TAIL skip signed_q=" << qi << " reason=already_selected_online";
                continue;
            }
            auto qkf = all_keyframes_[qi];
            struct FinalCand { LoopCandidate c; double s; double raw_chi2; };
            std::vector<FinalCand> fcs;
            for (int ai = 0; ai < qi - 100; ++ai) {
                auto akf = all_keyframes_[ai];
                Vec3d dt = akf->GetOptPose().translation() - qkf->GetOptPose().translation();
                const double t2d = dt.head<2>().norm();
                if (t2d >= options_.max_range_) continue;
                LoopCandidate c(akf->GetID(), qkf->GetID());
                c.xy_dist_ = t2d;
                c.id_gap_ = qi - ai;
                c.Tij_ = akf->GetLIOPose().inverse() * qkf->GetLIOPose();
                // NDT-refined candidate Tij is essential for a valid GICP init
                // (same as online ComputeLoopCandidates -> ValidateSchemeQueueTail).
                ComputeForCandidate(c);
                if (c.ndt_score_ <= options_.ndt_score_th_) continue;
                const auto pc = l0_pc::RefineQueryToAnchor(all_keyframes_, qi, ai, c.Tij_, 5);
                const SE3 rel = akf->GetOptPose().inverse() * qkf->GetOptPose();
                const SE3 delta = c.Tij_.inverse() * rel;
                Eigen::Matrix<double, 6, 1> err;
                err.head<3>() = delta.translation();
                err.tail<3>() = delta.so3().unit_quaternion().coeffs().head<3>();
                const double raw_chi2 = err.dot(info_loops_ * err);
                c.res_t_ = delta.translation().norm();
                c.res_r_deg_ = delta.so3().log().norm() * 180.0 / M_PI;
                c.chi2_l0_ = raw_chi2;
                const bool gicp_ok = pc.converged && (pc.inlier_ratio >= scheme_gicp_inlier_ || pc.median <= scheme_gicp_median_);
                const bool res_ok = c.res_t_ <= final_tail_res_t_max_ && c.res_r_deg_ <= final_tail_res_r_max_;
                const bool pass = gicp_ok && res_ok;
                LOG(INFO) << "FINAL_TAIL try q=" << qi << " a=" << ai
                          << " xy=" << t2d << " gicp_conv=" << (pc.converged ? 1 : 0)
                          << " inlier=" << pc.inlier_ratio << " median=" << pc.median
                          << " p90=" << pc.p90 << " raw_chi2=" << raw_chi2
                          << " res_t=" << c.res_t_ << " res_r=" << c.res_r_deg_
                          << " gicp_ok=" << (gicp_ok ? 1 : 0) << " pass=" << (pass ? 1 : 0);
                if (!pass) continue;
                const double q_in = std::max(0.0, std::min(1.0, (pc.inlier_ratio - 0.5) / 0.4));
                const double q_med = std::exp(-std::max(0.0, pc.median - 0.25) / 0.25);
                const double q_p90 = std::exp(-std::max(0.0, pc.p90 - 5.0) / 10.0);
                const double s = q_in * q_med * q_p90;
                if (s < 1e-6) continue;
                fcs.push_back({c, s, raw_chi2});
            }
            std::sort(fcs.begin(), fcs.end(), [](const FinalCand& a, const FinalCand& b) {
                if (a.s != b.s) return a.s > b.s;
                return a.c.idx1_ < b.c.idx1_;
            });
            if (static_cast<int>(fcs.size()) > final_tail_top_k_) fcs.resize(final_tail_top_k_);
            double sum_s = 0.0;
            for (const auto& f : fcs) sum_s += f.s;
            for (auto& f : fcs) {
                f.c.scheme_weight_ = sum_s > 1e-9 ? f.s / sum_s : 0.0;
                f.c.scheme_weighted_ = true;
                f.c.scheme_trusted_ = true;
                LOG(INFO) << "FINAL_TAIL_EDGE q=" << qi << " a=" << f.c.idx1_
                          << " score=" << f.c.ndt_score_ << " s=" << f.s
                          << " raw_chi2=" << f.raw_chi2 << " res_t=" << f.c.res_t_
                          << " res_r=" << f.c.res_r_deg_ << " w=" << f.c.scheme_weight_;
                final_edges.push_back(f.c);
            }
        }
    }

    // 1b) Residual-aware final reweighting of ONLINE loop edges only.
    //     Edges whose current residual/rotation are large (e.g. right-top wrong
    //     matches q495/q580) are strongly downweighted before the final solve.
    const size_t n_online_edges = std::min(edge_loops_.size(), scheme_history_edges_.size());
    int reweighted = 0;
    for (size_t i = 0; i < n_online_edges; ++i) {
        const auto& c = scheme_history_edges_[i];
        if (c.idx1_ >= all_keyframes_.size() || c.idx2_ >= all_keyframes_.size()) continue;
        const SE3 rel = all_keyframes_[c.idx1_]->GetOptPose().inverse() * all_keyframes_[c.idx2_]->GetOptPose();
        const SE3 delta = c.Tij_.inverse() * rel;
        const double rt = delta.translation().norm();
        const double rr = delta.so3().log().norm() * 180.0 / M_PI;
        const double ft = std::exp(-std::max(0.0, rt - 10.0) / 5.0);
        const double fr = std::exp(-std::max(0.0, rr - 20.0) / 10.0);
        const double factor = ft * fr;
        const double base_w = c.scheme_weighted_ ? c.scheme_weight_ : 1.0;
        edge_loops_[i]->SetInformation(info_loops_ * base_w * factor);
        if (factor < 0.999) ++reweighted;
        LOG(INFO) << "FINAL_REWEIGHT q=" << c.idx2_ << " a=" << c.idx1_
                  << " res_t=" << rt << " res_r=" << rr << " base_w=" << base_w
                  << " factor=" << factor << " final_w=" << (base_w * factor);
    }
    LOG(INFO) << "FINAL_REWEIGHT done online_edges=" << n_online_edges << " reweighted=" << reweighted;

    // 2) Add final tail edges to the existing full pose graph.
    int added = 0;
    for (auto& c : final_edges) {
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(c.idx1_));
        e->SetVertex(1, optimizer_->GetVertex(c.idx2_));
        e->SetMeasurement(c.Tij_);
        e->SetInformation(info_loops_ * c.scheme_weight_);
        // Final trusted edges: no Cauchy, normalized event weight.
        optimizer_->AddEdge(e);
        edge_loops_.emplace_back(e);
        scheme_edge_gicp_q_.emplace_back(1.0);
        scheme_trusted_edges_.insert(e.get());
        ++added;
    }
    LOG(INFO) << "FINAL_OPT edges_added=" << added << " total_loop_edges=" << edge_loops_.size();

    // 3) Final global optimization over ALL keyframes and all (online + final) edges.
    std::vector<SE3> before;
    before.reserve(kf_vert_.size());
    for (const auto& v : kf_vert_) before.push_back(v->Estimate());
    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);
    optimizer_->Optimize(100);
    double sum_t = 0.0, max_t = 0.0, sum_r = 0.0, max_r = 0.0;
    for (size_t i = 0; i < kf_vert_.size() && i < all_keyframes_.size(); ++i) {
        const SE3 d = before[i].inverse() * kf_vert_[i]->Estimate();
        const double dt = d.translation().norm();
        const double dr = d.so3().log().norm() * 180.0 / M_PI;
        sum_t += dt; max_t = std::max(max_t, dt);
        sum_r += dr; max_r = std::max(max_r, dr);
        all_keyframes_[i]->SetOptPose(kf_vert_[i]->Estimate());
    }
    LOG(INFO) << "FINAL_OPT done edges=" << edge_loops_.size() << " added=" << added
              << " mean_shift_t=" << (sum_t / std::max<size_t>(1, kf_vert_.size()))
              << " max_shift_t=" << max_t
              << " mean_shift_r_deg=" << (sum_r / std::max<size_t>(1, kf_vert_.size()))
              << " max_shift_r_deg=" << max_r;
    if (options_.with_height_) ApplyHeightConsistency();
}

void LoopClosing::PoseOptimization() {
    auto v = std::make_shared<miao::VertexSE3>();
    v->SetId(cur_kf_->GetID());
    v->SetEstimate(cur_kf_->GetOptPose());

    optimizer_->AddVertex(v);
    kf_vert_.emplace_back(v);

    /// 上一个关键帧的运动约束
    /// TODO 3D激光最好是跟前面多个帧都有关联

    for (int i = 1; i < 3; i++) {
        int id = cur_kf_->GetID() - i;
        if (id >= 0) {
            auto last_kf = all_keyframes_[id];
            auto e = std::make_shared<miao::EdgeSE3>();
            e->SetVertex(0, optimizer_->GetVertex(last_kf->GetID()));
            e->SetVertex(1, v);

            SE3 motion = last_kf->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
            e->SetMeasurement(motion);
            e->SetInformation(info_motion_);
            optimizer_->AddEdge(e);
        }
    }

    // with_height is intentionally decoupled from online loop geometry: the
    // online pose graph and loop acceptance use the same geometry as the default
    // L27 mode. Height consistency is enforced in ApplyHeightConsistency() after
    // final loop acceptance (see RunFinalOptimization()).

    /// 回环的约束
    const size_t loop_edge_start = edge_loops_.size();
    for (auto& c : candidates_) {
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(c.idx1_));
        e->SetVertex(1, optimizer_->GetVertex(c.idx2_));
        e->SetMeasurement(c.Tij_);
        e->SetInformation(info_loops_);
        if (scheme_enabled_ && c.scheme_weighted_) {
            e->SetInformation(info_loops_ * c.scheme_weight_);
        }

        auto rk = std::make_shared<miao::RobustKernelCauchy>();
        rk->SetDelta(options_.rk_loop_th_);
        e->SetRobustKernel(rk);

        optimizer_->AddEdge(e);
        edge_loops_.emplace_back(e);
        scheme_edge_gicp_q_.emplace_back((scheme_reject_weight_ || scheme_queue_fallback_weight_)
                                         ? std::max(1e-6, c.scheme_quality_) : 1.0);
        scheme_history_edges_.push_back(c);
        if (scheme_enabled_ && c.scheme_trusted_) scheme_trusted_edges_.insert(e.get());
    }

    if (scheme_enabled_ && online_window_kf_ > 0) {
        // Per-loop correction restricted to the most recent W keyframes;
        // earlier prefix is fixed. Run on every keyframe so new odometry can
        // align to the corrected window; only new loop edges are outlier-tested.
        RunOnlineWindowOptimization(static_cast<int>(cur_kf_->GetID()), loop_edge_start,
                                    !scheme_bypass_outlier_);
        return;
    }

    if (optimizer_->GetEdges().empty()) {
        return;
    }

    // Odometry-only vertices already start at the relative-pose solution.
    if (!options_.optimize_on_every_keyframe_ && candidates_.empty()) {
        return;
    }

    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);

    std::vector<SE3> before_solve;
    before_solve.reserve(kf_vert_.size());
    for (const auto& vertex : kf_vert_) before_solve.push_back(vertex->Estimate());
    optimizer_->Optimize(20);
    /// remove outliers
    int cnt_outliers = 0;
    bool rejected = false;
    if (scheme_enabled_ && scheme_bypass_outlier_) {
        // All gate-passed edges kept Level0 (legacy bypass mode).
        for (auto& e : edge_loops_) {
            if (!e) continue;
            if (e->Level() != 0) { ++cnt_outliers; continue; }
            if (e->GetRobustKernel() != nullptr) e->SetRobustKernel(nullptr);
        }
        LOG(INFO) << "SCHEME_BACKEND_OUTLIER_BYPASS edges=" << edge_loops_.size()
                  << " (gate-passed edges kept Level0)";
    } else if (scheme_enabled_ && scheme_event_quality_) {
        int trusted_kept = 0;
        for (auto& e : edge_loops_) {
            if (!e) continue;
            if (e->Level() != 0) { ++cnt_outliers; continue; }
            if (scheme_trusted_edges_.count(e.get())) {
                if (e->GetRobustKernel() != nullptr) e->SetRobustKernel(nullptr);
                ++trusted_kept;
                continue;
            }
            if (e->GetRobustKernel() == nullptr) continue;
            if (!std::isfinite(e->Chi2()) || e->Chi2() > e->GetRobustKernel()->Delta()) {
                e->SetLevel(1);
                rejected = true;
                cnt_outliers++;
            } else {
                e->SetRobustKernel(nullptr);
            }
        }
        LOG(INFO) << "SCHEME_EVENT_QUALITY_BACKEND trusted_kept=" << trusted_kept
                  << " trusted_total=" << scheme_trusted_edges_.size()
                  << " outliers=" << cnt_outliers << "/" << edge_loops_.size();
    } else if (scheme_enabled_ && scheme_queue_fallback_weight_) {
        // Queue-level rule (user-specified):
        //   - if this trigger/queue has ANY backend-accepted edge -> normal L14a
        //     (accepted edges kept, failed edges rejected; no weighting);
        //   - if this queue has NO backend-accepted edge -> weight ONLY this
        //     trigger's chosen query edges (the first GICP-pass query) by GICP
        //     quality and keep them in the graph.
        int new_pass = 0, new_fail = 0;
        for (size_t li = loop_edge_start; li < edge_loops_.size(); ++li) {
            auto& e = edge_loops_[li];
            if (!e || e->Level() != 0 || e->GetRobustKernel() == nullptr) continue;
            const double chi2 = e->Chi2();
            const double delta = e->GetRobustKernel()->Delta();
            if (std::isfinite(chi2) && chi2 <= delta) ++new_pass;
            else ++new_fail;
        }
        if (new_pass == 0 && new_fail > 0) {
            // Queue-level chi2 weight: aggregate backend chi2 over this trigger's
            // chosen-query edges (all new edges), shared by all edges of the queue.
            double sum_chi2 = 0.0;
            int chi2_n = 0;
            for (size_t li = loop_edge_start; li < edge_loops_.size(); ++li) {
                auto& e = edge_loops_[li];
                if (!e || e->Level() != 0 || e->GetRobustKernel() == nullptr) continue;
                const double chi2 = e->Chi2();
                if (std::isfinite(chi2)) { sum_chi2 += chi2; ++chi2_n; }
            }
            const double mean_chi2 = (chi2_n > 0 ? sum_chi2 / chi2_n : 1e9);
            const double w_queue = std::min(1.0, 1.04 / std::max(mean_chi2, 1.04));
            int weighted = 0;
            for (size_t li = loop_edge_start; li < edge_loops_.size(); ++li) {
                auto& e = edge_loops_[li];
                if (!e || e->Level() != 0 || e->GetRobustKernel() == nullptr) continue;
                const double chi2 = e->Chi2();
                const double delta = e->GetRobustKernel()->Delta();
                const double gq = (li < scheme_edge_gicp_q_.size() ? scheme_edge_gicp_q_[li] : 1.0);
                double w = std::min(1.0, std::max(0.0, gq));
                if (scheme_queue_fallback_chi2_) {
                    w = std::min(1.0, std::max(0.0, gq) * w_queue);
                    w = std::max(1e-4, w);
                } else {
                    w = std::max(1e-4, std::min(scheme_queue_fallback_wmax_, w));
                }
                const Mat6d base_info = e->Information();
                e->SetInformation(base_info * w);
                e->SetRobustKernel(nullptr);
                ++weighted;
                LOG(INFO) << "SCHEME_QUEUE_FALLBACK_WEIGHT q=" << e->GetVertex(1)->GetId()
                          << " a=" << e->GetVertex(0)->GetId()
                          << " chi2=" << chi2 << " delta=" << delta
                          << " gicp_q=" << gq << " mean_chi2=" << mean_chi2
                          << " w_queue=" << w_queue << " w=" << w;
            }
            rejected = true;  // restore before_solve and re-optimize weighted edges
            LOG(INFO) << "SCHEME_QUEUE_FALLBACK done q=" << cur_kf_->GetID()
                      << " accepted=" << new_pass << " rejected=" << new_fail
                      << " mean_chi2=" << mean_chi2 << " w_queue=" << w_queue
                      << " weighted=" << weighted;
        } else {
            for (auto& e : edge_loops_) {
                if (!e) continue;
                if (e->Level() != 0) { ++cnt_outliers; continue; }
                if (e->GetRobustKernel() == nullptr) continue;
                const double chi2 = e->Chi2();
                const double delta = e->GetRobustKernel()->Delta();
                if (!std::isfinite(chi2) || chi2 > delta) {
                    e->SetLevel(1);
                    rejected = true;
                    ++cnt_outliers;
                } else {
                    e->SetRobustKernel(nullptr);
                }
            }
            if (new_fail > 0) {
                LOG(INFO) << "SCHEME_QUEUE_FALLBACK skip_weight q=" << cur_kf_->GetID()
                          << " new_pass=" << new_pass << " new_fail=" << new_fail
                          << " (queue accepted)";
            }
        }
    } else if (scheme_enabled_ && scheme_reject_weight_) {
        // GICP + backend chi2 pass -> full-weight edge.
        // GICP only (backend chi2 > 1.04) -> keep Level0 but downweight by
        // w = min(1, chi2_th / chi2) instead of rejecting it as an outlier.
        int weighted = 0, full_kept = 0, nonfinite = 0;
        for (size_t li = 0; li < edge_loops_.size(); ++li) {
            auto& e = edge_loops_[li];
            if (!e) continue;
            if (e->Level() != 0) { ++cnt_outliers; continue; }
            if (e->GetRobustKernel() == nullptr) { ++full_kept; continue; }
            const double chi2 = e->Chi2();
            const double delta = e->GetRobustKernel()->Delta();
            if (std::isfinite(chi2) && chi2 > delta) {
                // GICP-only edge (backend chi2 fails): weight by GICP quality only.
                const double gq = (li < scheme_edge_gicp_q_.size() ? scheme_edge_gicp_q_[li] : 1.0);
                const double w = std::max(1e-4, std::min(1.0, gq));
                const Mat6d base_info = e->Information();
                e->SetInformation(base_info * w);
                e->SetRobustKernel(nullptr);
                ++weighted; ++cnt_outliers;
                LOG(INFO) << "SCHEME_REJECT_WEIGHT q=" << e->GetVertex(1)->GetId()
                          << " a=" << e->GetVertex(0)->GetId()
                          << " chi2=" << chi2 << " delta=" << delta
                          << " gicp_q=" << gq << " w=" << w;
            } else if (std::isfinite(chi2)) {
                e->SetRobustKernel(nullptr);
                ++full_kept;
            } else {
                // Cannot construct a finite weight for a non-finite residual.
                e->SetLevel(1);
                rejected = true;
                ++nonfinite; ++cnt_outliers;
                LOG(INFO) << "SCHEME_REJECT_WEIGHT_NONFINITE q=" << e->GetVertex(1)->GetId()
                          << " a=" << e->GetVertex(0)->GetId();
            }
        }
        LOG(INFO) << "SCHEME_REJECT_WEIGHT_DONE full=" << full_kept
                  << " weighted=" << weighted << " nonfinite=" << nonfinite
                  << " total=" << edge_loops_.size();
        if (weighted > 0 || nonfinite > 0) rejected = true;
    } else {
        for (auto& e : edge_loops_) {
            if (e->Level() != 0) {
                ++cnt_outliers;
                continue;
            }
            if (e->GetRobustKernel() == nullptr) {
                continue;
            }

            if (!std::isfinite(e->Chi2()) || e->Chi2() > e->GetRobustKernel()->Delta()) {
                e->SetLevel(1);
                rejected = true;
                cnt_outliers++;
            } else {
                e->SetRobustKernel(nullptr);
            }
        }
    }

    // Publish/export a solution that no longer contains the rejected constraints.
    if (rejected) {
        // Avoid retaining the free graph's gauge shift from a rejected solve.
        for (size_t i = 0; i < kf_vert_.size(); ++i) kf_vert_[i]->SetEstimate(before_solve[i]);
        optimizer_->InitializeOptimization();
        optimizer_->Optimize(20);
    }
    for (const auto& e : edge_loops_) {
        if (e->Level() == 0 && e->GetVertex(1)->GetId() == cur_kf_->GetID()) {
            last_loop_kf_ = cur_kf_;
            break;
        }
    }

    if (options_.verbose_) {
        LOG(INFO) << "loop outliers: " << cnt_outliers << "/" << edge_loops_.size();
    }

    /// get results
    for (auto& vert : kf_vert_) {
        SE3 pose = vert->Estimate();
        all_keyframes_[vert->GetId()]->SetOptPose(pose);
    }

    if (loop_cb_) {
        loop_cb_();
    }

    LOG(INFO) << "optimize finished, loops: " << edge_loops_.size();

    // LOG(INFO) << "lc: cur kf " << cur_kf_->GetID() << ", opt: " << cur_kf_->GetOptPose().translation().transpose()
    //           << ", lio: " << cur_kf_->GetLIOPose().translation().transpose();
}

}  // namespace lightning
