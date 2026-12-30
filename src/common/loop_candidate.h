//
// Created by xiang on 25-3-12.
//

#ifndef LIGHTNING_LOOP_CANDIDATE_H
#define LIGHTNING_LOOP_CANDIDATE_H

#include "common/eigen_types.h"

namespace lightning {

/**
 * 回环检测候选帧
 */
struct LoopCandidate {
    LoopCandidate() {}
    LoopCandidate(uint64_t id1, uint64_t id2) : idx1_(id1), idx2_(id2) {}

    uint64_t idx1_ = 0;
    uint64_t idx2_ = 0;
    SE3 Tij_;

    double ndt_score_ = 0.0;

    // L0 all-keyframe loop-matching diagnostics (filled in shadow mode).
    double xy_dist_ = 0.0;
    int id_gap_ = 0;
    double res_t_ = 0.0;
    double res_r_deg_ = 0.0;
    double res_rx_deg_ = 0.0;
    double res_ry_deg_ = 0.0;
    double res_rz_deg_ = 0.0;
    double dt_x_ = 0.0, dt_y_ = 0.0, dt_z_ = 0.0;
    double chi2_l0_ = 0.0;
    double chi2_so3_ = 0.0;
    double chi2_trans_ = 0.0;
    double chi2_rot_ = 0.0;
    double odom_t_ = 0.0;
    double odom_r_deg_ = 0.0;
    bool diag_valid_ = false;

    // L03 event-quality weighting (tail gate-pass candidates).
    double scheme_quality_ = 0.0;
    double scheme_weight_ = 1.0;
    bool scheme_weighted_ = false;
    bool scheme_trusted_ = false;
};

}  // namespace lightning

#endif  // LIGHTNING_LOOP_CANDIDATE_H
