#include "pgo.h"
#include "common/options.h"
#include "core/lio/imu_processing.hpp"
#include "pgo_impl.h"

#include <algorithm>
#include <boost/format.hpp>
#include <iterator>

#include <glog/logging.h>

namespace lightning::loc {

namespace {
// Samples in a DR queue share one origin. Query only inside its support.
// Using the actual previous output time also handles scans between IMU ticks.
bool MotionToLatest(const std::deque<NavState>& path, double start, SE3& delta) {
    if (path.empty() || start < path.front().timestamp_ || start > path.back().timestamp_) return false;
    const auto next = std::lower_bound(path.begin(), path.end(), start,
                                       [](const NavState& x, double t) { return x.timestamp_ < t; });
    SE3 reference = next->GetPose();
    if (next->timestamp_ > start) {
        const auto& prev = *std::prev(next);
        const double u = (start - prev.timestamp_) / (next->timestamp_ - prev.timestamp_);
        const SE3 a = prev.GetPose();
        reference = SE3(a.unit_quaternion().slerp(u, reference.unit_quaternion()),
                        (1. - u) * a.translation() + u * reference.translation());
    }
    delta = reference.inverse() * path.back().GetPose();
    return true;
}
}  // namespace

PGO::PGO() : impl_(new PGOImpl), pose_extrapolator_(new PoseExtrapolator) {
    smoother_ = std::make_shared<PoseSmoother>(pgo::pgo_smooth_factor);
    LOG(INFO) << "smoother factor: " << pgo::pgo_smooth_factor;
}

PGO::~PGO() = default;

void PGO::SetGlobalOutputHandleFunction(PGO::GlobalOutputHandleFunction handle) {
    impl_->output_func_ = std::move(handle);
}

void PGO::SetHighFrequencyGlobalOutputHandleFunction(PGO::GlobalOutputHandleFunction handle) {
    high_freq_output_func_ = std::move(handle);
}

void PGO::PubResult() {
    // 在有需要时，高频外推然后向外发送数据
    if (high_freq_output_func_ && impl_->result_.valid_) {
        // 检查激光定位分值情况
        if (last_lidar_loc_time_ > 0 && impl_->result_.timestamp_ > last_lidar_loc_time_) {
            if (impl_->result_.confidence_ < lidar_loc_score_thd_) {
                localization_unusual_count_++;
                LOG(INFO) << "当前lidar_loc分值较低: " << impl_->result_.confidence_
                          << " , 当前次数: " << localization_unusual_count_;
            } else {
                localization_unusual_count_ = 0;
            }
        }

        last_lidar_loc_time_ = impl_->result_.timestamp_;

        if (localization_unusual_count_ > localization_unusual_thd_ && last_lidar_loc_time_ > 0) {
            localization_unusual_tag_ = true;
            // LOG(INFO) << "连续多次匹配分值过低, 需检查定位精度";
        } else {
            localization_unusual_tag_ = false;
        }

        auto result = impl_->result_;
        if (!ExtrapolateLocResult(result)) return;
        auto& history = impl_->output_pose_queue_;
        if (!history.empty() && result.timestamp_ <= history.back().timestamp_) return;

        // Predict the smoothed pose over the same physical interval. A stale
        // DR sample must not impose zero motion on a newer LiDAR prediction.
        const auto& dr = impl_->dr_pose_queue_;
        const auto& lo = impl_->lidar_odom_pose_queue_;
        SE3 motion;
        bool supported = false;
        if (!history.empty()) {
            const double previous = history.back().timestamp_;
            if (!dr.empty() && dr.back().timestamp_ == result.timestamp_) {
                supported = MotionToLatest(dr, previous, motion);
            } else if (!lo.empty() && lo.back().timestamp_ == result.timestamp_ &&
                       lo.back().lidar_odom_reliable_ && impl_->lidar_odom_valid_ &&
                       result.timestamp_ - previous <= ImuProcess::max_sample_gap_) {
                supported = MotionToLatest(lo, previous, motion);
            }
        }
        smoother_->PushPose(result.pose_, supported ? &motion : nullptr);
        result.pose_ = smoother_->GetPose();
        high_freq_output_func_(result);
        history.emplace_back(result.timestamp_, result.pose_);
        if (history.size() > 1000) history.pop_front();
    }
}

bool PGO::ProcessDR(const NavState& dr_result) {
    UL lock(impl_->data_mutex_);
    /// 假定DR定位是按时间顺序到达的
    double delta_timestamp = 0;
    if (!impl_->dr_pose_queue_.empty()) {
        const double last_stamp = impl_->dr_pose_queue_.back().timestamp_;
        delta_timestamp = dr_result.timestamp_ - last_stamp;
        if (dr_result.timestamp_ < last_stamp) {
            LOG(WARNING) << "当前DR定位的结果的时间戳应当比上一个时间戳数值大，实际相减得"
                         << dr_result.timestamp_ - last_stamp;
            return false;
        }
    }

    // LIO invalidates its predictor at the same sample gap. The next
    // posterior starts a fresh DR coordinate system.
    if (delta_timestamp > ImuProcess::max_sample_gap_) impl_->dr_pose_queue_.clear();
    impl_->dr_pose_queue_.emplace_back(dr_result);
    while (impl_->dr_pose_queue_.size() >= pgo::PGO_MAX_SIZE_OF_RELATIVE_POSE_QUEUE) {
        impl_->dr_pose_queue_.pop_front();
    }
    if (!impl_->dr_pose_queue_.empty() && !is_parking_) {
        PubResult();
    } else if (is_parking_ && high_freq_output_func_) {
        parking_result_.timestamp_ = dr_result.timestamp_;
        high_freq_output_func_(parking_result_);
    }

    return true;
}

bool PGO::ProcessLidarOdom(const NavState& lio_result) {
    UL lock(impl_->data_mutex_);
    /// 假定LidarOdom定位是按时间顺序到达的
    if (!impl_->lidar_odom_pose_queue_.empty()) {
        const double last_stamp = impl_->lidar_odom_pose_queue_.back().timestamp_;
        if (lio_result.timestamp_ < last_stamp) {
            LOG(WARNING) << "当前LidarOdom定位时间戳回退，实际相减得" << lio_result.timestamp_ - last_stamp;
            return false;
        }
    }

    // 保存lidarOdom帧
    impl_->lidar_odom_pose_queue_.emplace_back(lio_result);
    if (impl_->lidar_odom_pose_queue_.size() > 1) {
        auto curr_it = impl_->lidar_odom_pose_queue_.rbegin();
        auto last_it = curr_it;
        ++last_it;
        // curr_it->delta_t_ = curr_it->timestamp_ - last_it->timestamp_;
    }

    while (impl_->lidar_odom_pose_queue_.size() >= pgo::PGO_MAX_SIZE_OF_RELATIVE_POSE_QUEUE) {
        impl_->lidar_odom_pose_queue_.pop_front();
    }

    if (!lio_result.lidar_odom_reliable_) {
        impl_->lidar_odom_conflict_with_dr_ = true;
        impl_->lidar_odom_conflict_with_dr_cnt_ = 200;
    } else {
        if (impl_->lidar_odom_conflict_with_dr_cnt_ > 0) {
            impl_->lidar_odom_conflict_with_dr_cnt_--;
        } else {
            impl_->lidar_odom_conflict_with_dr_ = false;
        }
    }

    /// 如果LO的时间比DR更新，则发布LO的递推结果
    if ((impl_->dr_pose_queue_.empty() || lio_result.timestamp_ >= impl_->dr_pose_queue_.back().timestamp_) &&
        !is_parking_) {
        PubResult();
    } else if (is_parking_ && high_freq_output_func_) {
        parking_result_.timestamp_ = lio_result.timestamp_;
        high_freq_output_func_(parking_result_);
    }

    return true;
}

bool PGO::ProcessLidarLoc(const LocalizationResult& loc_result) {
    UL lock(impl_->data_mutex_);
    is_parking_ = loc_result.is_parking_;
    if (is_parking_ && high_freq_output_func_) {
        parking_result_ = loc_result;
        high_freq_output_func_(loc_result);
        return true;
    }

    // 如果相对位姿(DR和LidarOdom有一个即可)还没来，也退出
    if (RelativePoseQueueEmpty()) {
        LOG(WARNING) << "PGO received LidarLoc, but is waiting for LO or DR ... ";
        return false;
    }

    if (!loc_result.lidar_loc_valid_) {
        return false;
    }

    // 不允许时间回退
    // Different instances and new recordings do not share a clock. Only
    // successfully inserted frames may advance this session's watermark.
    const auto& last = impl_->last_frame_;
    const double lidar_loc_delta_t = last ? loc_result.timestamp_ - last->timestamp_ : 0.;
    if (lidar_loc_delta_t < 0.) {
        LOG(ERROR) << "lidar loc time rollback: " << lidar_loc_delta_t;
        return false;
    }

    auto new_frame = std::make_shared<PGOFrame>();
    new_frame->timestamp_ = loc_result.timestamp_;
    new_frame->opti_pose_ = loc_result.pose_;
    new_frame->last_opti_pose_ = loc_result.pose_;
    new_frame->lidar_loc_set_ = true;
    new_frame->lidar_loc_valid_ = loc_result.lidar_loc_valid_;
    new_frame->lidar_loc_pose_ = loc_result.pose_;
    new_frame->lidar_loc_delta_t_ = lidar_loc_delta_t;

    // 捕获lidarLoc给出的置信度
    new_frame->confidence_ = loc_result.confidence_;
    if (loc_result.confidence_ > 0.6) {
        new_frame->lidar_loc_normalized_weight_ = Vec6d::Ones();
    } else {
        const double clap_weight = std::max(loc_result.confidence_, 0.5);
        new_frame->lidar_loc_normalized_weight_ = clap_weight * Vec6d::Ones();
    }

    const bool previous_odom = impl_->result_.lidar_loc_odom_error_normal_;
    const bool previous_smooth = impl_->result_.lidar_loc_smooth_flag_;
    const bool previous_valid = impl_->lidar_odom_valid_;
    const int previous_count = impl_->lidar_odom_valid_cnt_;
    impl_->result_.lidar_loc_odom_error_normal_ = loc_result.lidar_loc_odom_error_normal_;
    impl_->result_.lidar_loc_smooth_flag_ = loc_result.lidar_loc_smooth_flag_;

    if (!loc_result.lidar_loc_odom_error_normal_) {
        // LOG(WARNING) << "PGO接收到LO失效";
        impl_->lidar_odom_valid_ = false;
        impl_->lidar_odom_valid_cnt_ = 10;
    } else {
        /// 如果Odom有效，也需要累计一段时间
        if (impl_->lidar_odom_valid_cnt_ > 0) {
            impl_->lidar_odom_valid_cnt_--;
        } else {
            // LOG(INFO) << "PGO认为LO生效";
            impl_->lidar_odom_valid_ = true;
        }
    }

    LOG(INFO) << std::setprecision(14) << std::fixed << "PGO received LidarLoc ["
              << new_frame->lidar_loc_pose_.translation().transpose() << "], t=" << new_frame->timestamp_;
    if (ProcessPGOFrame(new_frame)) return true;
    impl_->result_.lidar_loc_odom_error_normal_ = previous_odom;
    impl_->result_.lidar_loc_smooth_flag_ = previous_smooth;
    impl_->lidar_odom_valid_ = previous_valid;
    impl_->lidar_odom_valid_cnt_ = previous_count;
    return false;
}

bool PGO::ProcessPGOFrame(std::shared_ptr<PGOFrame> frame) {
    impl_->AddPGOFrame(frame);
    if (impl_->current_frame_ != frame) return false;

    impl_->lidar_loc_pose_queue_.emplace_back(impl_->result_.timestamp_, impl_->result_.pose_);
    while (impl_->lidar_loc_pose_queue_.size() > 50) {
        impl_->lidar_loc_pose_queue_.pop_front();
    }

    if (impl_->dr_pose_queue_.empty() || frame->timestamp_ >= impl_->dr_pose_queue_.back().timestamp_) {
        PubResult();
    }

    return true;
}

std::shared_ptr<PGOFrame> PGO::GetCurrentPGOFrame() const { return impl_->current_frame_; }

bool PGO::Reset() {
    UL lock(impl_->data_mutex_);
    smoother_ = std::make_shared<PoseSmoother>(pgo::pgo_smooth_factor);
    last_lidar_loc_time_ = 0.;
    localization_unusual_count_ = 0;
    localization_unusual_tag_ = false;
    imu_interruption_tag_ = false;
    is_parking_ = false;
    parking_result_ = LocalizationResult{};
    return impl_->Reset();
}

void PGO::SetDebug(bool debug) { impl_->SetDebug(debug); }

void PGO::LogWindowState() {
    UL lock(impl_->data_mutex_);
    // 显示最近5个PGOFrame的信息
    auto& window = impl_->frames_;
    int idx1 = (window.size() - 5) >= 0 ? (window.size() - 5) : -1;
    int idx2 = (window.size() - 4) >= 0 ? (window.size() - 4) : -1;
    int idx3 = (window.size() - 3) >= 0 ? (window.size() - 3) : -1;
    int idx4 = (window.size() - 2) >= 0 ? (window.size() - 2) : -1;
    int idx5 = (window.size() - 1) >= 0 ? (window.size() - 1) : -1;
    boost::format fmt("--- %c --- %c --- %c --- %c --- %c ---");
    std::string lidar_info = idx1 >= 0 ? "info" : "empty";
    LOG(INFO) << "Show PGO window state: \n"
              << " ************************************************** \n"
              << " ** index    : --- 1st --- 2nd --- 3rd --- 4th --- 5th \n"
              << " ** lidar loc:"
              << " **   rtk loc:"
              << " **   rel loc:"
              << " ** "
              << " ** // + is valid/good, ? is invalid/bad, W is wrong, G is good \n"
              << " ************************************************** ";

    // LOG(INFO) << "PGO received lidar loc ["
    //     << new_frame->lidar_loc_pose_.translation().transpose() << "], let's go for one shot! ||||||||||||||||| \n"
    //     << "   ********* PGO status ********* \n"
    //     << "   ** current window size : " << impl_->frames_.size() << "\n"
    //     << "   ** gps      queue size : " << impl_->gps_queue_.size() << "\n"
    //     << "   ** LO       queue size : " << impl_->lidar_odom_pose_queue_.size() << "\n"
    //     << "   ** DR       queue size : " << impl_->dr_pose_queue_.size() << "\n"
    //     << "   ********* ********** ********* \n";
}

bool PGO::ExtrapolateLocResult(LocalizationResult& result) {
    if (!result.valid_) return false;
    const auto& dr = impl_->dr_pose_queue_;
    const auto& lo = impl_->lidar_odom_pose_queue_;
    const auto& frame = impl_->current_frame_;
    const double stamp = std::max(result.timestamp_, lo.empty() ? result.timestamp_ : lo.back().timestamp_);
    const double lag = dr.empty() ? 0. : stamp - dr.back().timestamp_;
    imu_interruption_tag_ = lag > imu_interruption_time_thd_;

    // Keep the optimized map pose immutable. With no overlapping DR clock,
    // propagate it using the LiDAR-frame motion measured since that same fix.
    if (dr.empty() || lag > ImuProcess::max_sample_gap_ || result.timestamp_ < dr.front().timestamp_) {
        if (frame && frame->lidar_odom_valid_ && impl_->lidar_odom_valid_ && !lo.empty() &&
            lo.back().lidar_odom_reliable_ && lo.back().timestamp_ > result.timestamp_ &&
            lo.front().timestamp_ <= frame->timestamp_) {
            result.pose_ = frame->opti_pose_ * frame->lidar_odom_pose_.inverse() * lo.back().GetPose();
            result.timestamp_ = lo.back().timestamp_;
        }
    }
    if (dr.empty() || dr.back().timestamp_ <= result.timestamp_) return true;

    // At restart a sample may have a different origin. Only a recent fix
    // or a new LO anchor can bridge to its first tick. Across a long hole,
    // leave the last supported timestamp unchanged and wait for evidence.
    if (dr.front().timestamp_ - result.timestamp_ > ImuProcess::max_sample_gap_) return true;
    SE3 motion;
    if (!MotionToLatest(dr, std::max(result.timestamp_, dr.front().timestamp_), motion)) return false;
    result.pose_ *= motion;
    result.timestamp_ = dr.back().timestamp_;
    return true;
}

}  // namespace lightning::loc
