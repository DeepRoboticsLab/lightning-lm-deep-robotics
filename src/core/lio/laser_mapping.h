#ifndef FASTER_LIO_LASER_MAPPING_H
#define FASTER_LIO_LASER_MAPPING_H

#include <pcl/filters/voxel_grid.h>
#include <condition_variable>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <thread>
#include <limits>
#include <memory>

#include "common/eigen_types.h"
#include "common/imu.h"
#include "common/keyframe.h"
#include "common/measure_group.h"
#include "common/options.h"
#include "core/ivox3d/ivox3d.h"
#include "core/lio/eskf.hpp"
#include "core/lio/scan_fragment.hpp"
#include "pointcloud_preprocess.h"

#include "livox_ros_driver2/msg/custom_msg.hpp"

namespace lightning {

class ImuProcess;

namespace ui {
class PangolinWindow;
}

/**
 * laser mapping
 * 目前有个问题：点云在缓存之后，实际处理的并不是最新的那个点云（通常是buffer里的前一个），这是因为bag里的点云用的开始时间戳，导致
 * 点云的结束时间要比IMU多0.1s左右。为了同步最近的IMU，就只能处理缓冲队列里的那个点云，而不是最新的点云
 */
class LaserMapping {
   public:
    struct Options {
        Options() {}

        bool is_in_slam_mode_ = true;  // 是否在slam模式下

        /// 关键帧阈值
        double kf_dis_th_ = 2.0;
        double kf_angle_th_ = 15 * M_PI / 180.0;
    };

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    using IVoxType = IVox<3, IVoxNodeType::DEFAULT, PointType>;

    LaserMapping(Options options = Options());
    ~LaserMapping() {
        scan_down_body_ = nullptr;
        scan_undistort_ = nullptr;
        scan_down_world_ = nullptr;
        LOG(INFO) << "laser mapping deconstruct";
    }

    /// init without ros
    bool Init(const std::string &config_yaml);

    bool Run(bool quiet_sync = false);
    // Return whether a packet was consumed, independently of acceptance or configured decimation.
    bool Next(bool &updated, bool flush = false);
    // Internal debug replay bypasses sensor filtering/synchronization exactly once.
    bool RunSynchronized(const MeasureGroup& input);
    using InputCallback = std::function<void(const MeasureGroup&)>;
    void SetInputCallback(InputCallback callback) { input_callback_ = std::move(callback); }

    // callbacks of lidar and imu
    /// 处理ROS2的点云
    void ProcessPointCloud2(const sensor_msgs::msg::PointCloud2::SharedPtr &msg);

    /// 处理livox的点云
    void ProcessPointCloud2(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg);

    /// 如果已经做了预处理，也可以直接处理点云
    void ProcessPointCloud2(CloudPtr cloud);

    // False means that no new prediction can be published for this callback.
    bool ProcessIMU(const lightning::IMUPtr &msg_in);

    /// 保存前端的地图
    void SaveMap();

    void SetUI(std::shared_ptr<ui::PangolinWindow> ui) { ui_ = ui; }

    /// 获取关键帧
    Keyframe::Ptr GetKeyframe() const { return last_kf_; }

    /// 获取激光的状态
    NavState GetState() const { return ReportState(state_point_); }

    /// 获取IMU状态
    NavState GetIMUState() const;

    CloudPtr GetScanUndist() const { return scan_undistort_; }

    /// 获取最新的点云
    CloudPtr GetRecentCloud();

    std::vector<Keyframe::Ptr> GetAllKeyframes() { return all_keyframes_; }

    /**
     * 计算全局地图
     * @param use_lio_pose
     * @return
     */
    CloudPtr GetGlobalMap(bool use_lio_pose, bool use_voxel = true, float res = 0.1);
    static CloudPtr AssembleGlobalMap(const std::vector<Keyframe::Ptr>& frames, bool use_lio_pose,
                                      bool use_voxel = true, float res = 0.1);
    void EnableTiming(bool enabled) { timing_enabled_ = enabled; }

   private:
    NavState ReportState(const NavState &s) const;
    bool timing_enabled_ = false;
    int downsampled_ = 0;
    // sync lidar with imu
    bool SyncPackages(bool flush);
    void QueueScan(const CloudPtr &cloud, double header);
    void PredictImu(const IMU &imu);
    struct PendingScan {
        CloudPtr cloud;
        double header = 0, first_ms = 0, end = 0;
    };
    static constexpr double kOutage = .5;
    bool NeedsSupport(double stamp) const;
    void AdmitImu(const lightning::IMUPtr &imu);
    void AdmitScan(const PendingScan &scan);

    void ObsModel(NavState &s, ESKF::CustomObservationModel &obs);

    inline void PointBodyToWorld(const PointType &pi, PointType &po) {
        Vec3d p_global(state_point_.rot_ * (state_point_.offset_R_lidar_ * pi.getVector3fMap().cast<double>() +
                                            state_point_.offset_t_lidar_) +
                       state_point_.pos_);

        po.x = p_global(0);
        po.y = p_global(1);
        po.z = p_global(2);
        po.data[3] = 1.f;
        po.timestamp = pi.timestamp;
        po.intensity = pi.intensity;
    }

    void MapIncremental();
    void RememberScan();
    bool Reacquire(double elapsed);

    bool LoadParamsFromYAML(const std::string &yaml);

    /// 创建关键帧
    void MakeKF();
    void UpdateIMUPrediction();

   private:
    Options options_;
    InputCallback input_callback_;

    /// modules
    IVoxType::Options ivox_options_;
    std::unique_ptr<IVoxType> recovery_map_;
    std::shared_ptr<IVoxType> ivox_ = nullptr;                    // localmap in ivox
    std::shared_ptr<PointCloudPreprocess> preprocess_ = nullptr;  // point cloud preprocess
    std::shared_ptr<ImuProcess> p_imu_ = nullptr;                 // imu process

    /// local map related
    double filter_size_map_min_ = 0;

    /// params
    std::vector<double> extrinT_{3, 0.0};  // lidar-imu translation
    std::vector<double> extrinR_{9, 0.0};  // lidar-imu rotation
    std::string map_file_path_;

    std::vector<Keyframe::Ptr> all_keyframes_;
    Keyframe::Ptr last_kf_ = nullptr;
    int kf_id_ = 0;

    /// point clouds data
    CloudPtr scan_undistort_{new PointCloudType()};   // scan after undistortion
    CloudPtr scan_down_body_{new PointCloudType()};   // downsampled scan in body
    CloudPtr scan_down_world_{new PointCloudType()};  // downsampled scan in world
    std::vector<IVoxType::Neighborhood> neighborhoods_;
    std::vector<PointVector> nearest_points_;         // nearest points of current scan
    std::vector<Vec4f> corr_pts_;                     // inlier pts
    std::vector<Vec4f> corr_norm_;                    // inlier plane norms
    pcl::VoxelGrid<PointType> voxel_scan_;            // voxel filter for current scan

    std::vector<float> residuals_;           // point-to-plane residuals
    std::vector<char> point_selected_surf_;  // selected points
    std::vector<Vec4f> plane_coef_;          // plane coeffs

    std::mutex mtx_buffer_;
    struct BufferedScan {
        CloudPtr cloud;
        double begin, end;
    };
    PendingScan pending_scan_;
    lightning::IMUPtr pending_imu_;
    std::deque<BufferedScan> lidar_buffer_;
    std::deque<lightning::IMUPtr> imu_buffer_;

    /// options
    bool keep_first_imu_estimation_ = false;    // 在没有建立地图前，是否要使用前几帧的IMU状态
    double last_timestamp_lidar_ = -std::numeric_limits<double>::infinity();
    double lidar_end_time_ = 0;
    double last_timestamp_imu_ = -1.0;
    double first_lidar_time_ = 0.0;
    double last_scan_end_ = -std::numeric_limits<double>::infinity();
    bool predictor_valid_ = false;

    bool enable_skip_lidar_ = true;  // 雷达是否需要跳帧
    int skip_lidar_num_ = 5;         // 每隔多少帧跳一个雷达
    int skip_lidar_cnt_ = 0;
    lio::ScanFragment fragment_;

    /// statistics and flags ///
    int scan_count_ = 0;
    bool flg_first_scan_ = true;
    bool flg_EKF_inited_ = false;
    int effect_feat_num_ = 0, frame_num_ = 0;
    int held_count_ = 0, held_inliers_ = 0;
    int rejected_ = 0;
    double uncovered_ = 0;
    bool continuous_ = false;
    int motion_points_ = 0;
    SE3 coast_pose_;
    std::vector<double> progress_, matched_progress_;
    struct Snapshot {
        SE3 pose;
        CloudPtr cloud;
        double time;
    };
    std::deque<Snapshot> local_history_;

    bool lidar_outage_ = false;
    bool NeedsVerification() const { return lidar_outage_ || uncovered_ > 0 || rejected_ > 0; }

    ///////////////////////// EKF inputs and output ///////////////////////////////////////////////////////
    MeasureGroup measures_;  // sync IMU and lidar scan

    ESKF kf_;      // 点云时刻的IMU状态
    ESKF kf_imu_;  // imu 最新时刻的eskf状态

    NavState state_point_;  // ekf current state

    Vec3d pos_lidar_;  // lidar position after eskf update
    SO3 euler_cur_;    // rotation in euler angles
    bool extrinsic_est_en_ = true;
    bool use_aa_ = false;  // use anderson acceleration?

    std::shared_ptr<ui::PangolinWindow> ui_ = nullptr;
};

}  // namespace lightning

#endif  // FASTER_LIO_LASER_MAPPING_H
