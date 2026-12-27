#include "pointcloud_preprocess.h"
#include <cmath>
#include "core/lio/native_cloud.h"

#include <glog/logging.h>

namespace lightning {

void PointCloudPreprocess::Set(LidarType lid_type, double bld, int pfilt_num) {
    lidar_type_ = lid_type;
    blind_ = bld;
    point_filter_num_ = pfilt_num;
}

void PointCloudPreprocess::Process(const sensor_msgs::msg::PointCloud2 ::SharedPtr &msg, PointCloudType::Ptr &pcl_out) {
    switch (lidar_type_) {
        case LidarType::ROBOSENSE:
            bounds_ = SelectNativeCloud(*msg, point_filter_num_, blind_, *pcl_out);
            return;

        case LidarType::VELO32:
            VelodyneHandler(msg);
            break;

        default:
            LOG(ERROR) << "Error LiDAR Type";
            break;
    }
    *pcl_out = cloud_out_;
}

void PointCloudPreprocess::Process(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg,
                                   PointCloudType::Ptr &pcl_out) {
    pcl_out->clear();
    if (!msg || msg->point_num != msg->points.size() || msg->point_num < 2 || point_filter_num_ <= 0) return;

    // Sampling starts at a positive multiple of the stride, as in the driver
    // path. Compare raw neighbours, never a concurrently written scratch cloud.
    pcl_out->reserve(msg->points.size() / point_filter_num_);
    for (size_t i = point_filter_num_; i < msg->points.size(); i += point_filter_num_) {
        const auto& raw = msg->points[i];
        const auto& prev = msg->points[i - 1];
        const auto tag = raw.tag & 0x30;
        if (raw.line >= num_scans_ || (tag != 0 && tag != 0x10)) continue;
        const double r2 = raw.x * raw.x + raw.y * raw.y + raw.z * raw.z;
        if (!std::isfinite(r2) || r2 <= blind_ * blind_) continue;
        if (std::abs(raw.x - prev.x) <= 1e-7 && std::abs(raw.y - prev.y) <= 1e-7 &&
            std::abs(raw.z - prev.z) <= 1e-7) continue;
        PointType point;
        point.x = raw.x;
        point.y = raw.y;
        point.z = raw.z;
        point.data[3] = 1;
        point.intensity = raw.reflectivity;
        point.timestamp = raw.offset_time * 1e-6;  // ns to ms
        pcl_out->points.push_back(point);
    }
    pcl_out->width = pcl_out->size();
    pcl_out->height = 1;
    pcl_out->is_dense = false;
}

void PointCloudPreprocess::VelodyneHandler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    cloud_out_.clear();

    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    cloud_out_.reserve(plsize);

    /*** These variables only works when no point timestamps given ***/
    double omega_l = 3.61;  // scan angular velocity
    std::vector<bool> is_first(num_scans_, true);
    std::vector<double> yaw_fp(num_scans_, 0.0);    // yaw of first scan point
    std::vector<float> yaw_last(num_scans_, 0.0);   // yaw of last scan point
    std::vector<float> time_last(num_scans_, 0.0);  // last offset time
    /*****************************************************************/

    if (pl_orig.points[plsize - 1].time > 0) {
        given_offset_time_ = true;
    } else {
        given_offset_time_ = false;
        double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
        double yaw_end = yaw_first;
        int layer_first = pl_orig.points[0].ring;
        for (uint i = plsize - 1; i > 0; i--) {
            if (pl_orig.points[i].ring == layer_first) {
                yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
                break;
            }
        }
    }

    for (int i = 0; i < plsize; i++) {
        PointType added_pt;

        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.timestamp = pl_orig.points[i].time * time_scale_;  // curvature unit: ms

        if (!given_offset_time_) {
            int layer = pl_orig.points[i].ring;
            double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

            if (is_first[layer]) {
                yaw_fp[layer] = yaw_angle;
                is_first[layer] = false;
                added_pt.timestamp = 0.0;
                yaw_last[layer] = yaw_angle;
                time_last[layer] = added_pt.timestamp;
                continue;
            }

            // compute offset time
            if (yaw_angle <= yaw_fp[layer]) {
                added_pt.timestamp = (yaw_fp[layer] - yaw_angle) / omega_l;
            } else {
                added_pt.timestamp = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
            }

            if (added_pt.timestamp < time_last[layer]) {
                added_pt.timestamp += 360.0 / omega_l;
            }

            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.timestamp;
        }

        if (i % point_filter_num_ == 0) {
            if (added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind_ * blind_)) {
                cloud_out_.points.push_back(added_pt);
            }
        }
    }

    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
}

}  // namespace lightning
