#include "pointcloud_preprocess.h"
#include <algorithm>
#include <cmath>
#include <execution>
#include <limits>

#include <glog/logging.h>

namespace lightning {

void PointCloudPreprocess::Set(LidarType lid_type, double bld, int pfilt_num) {
    lidar_type_ = lid_type;
    blind_ = bld;
    point_filter_num_ = pfilt_num;
}

void PointCloudPreprocess::Process(const sensor_msgs::msg::PointCloud2 ::SharedPtr &msg, PointCloudType::Ptr &pcl_out,
                                   double *effective_head_time, double min_valid_time) {
    switch (lidar_type_) {
        case LidarType::ROBOSENSE:
            RoboSenseHandler(msg, effective_head_time, min_valid_time);
            break;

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
    cloud_out_.clear();
    cloud_full_.clear();

    int plsize = msg->point_num;

    cloud_out_.reserve(plsize);
    cloud_full_.resize(plsize);

    std::vector<char> is_valid_pt(plsize, 0);
    std::vector<uint> index(plsize - 1);
    for (uint i = 0; i < plsize - 1; ++i) {
        index[i] = i + 1;  // 从1开始
    }

    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const uint &i) {
        if ((msg->points[i].line < num_scans_) &&
            ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00)) {
            if (i % point_filter_num_ == 0) {
                cloud_full_[i].x = msg->points[i].x;
                cloud_full_[i].y = msg->points[i].y;
                cloud_full_[i].z = msg->points[i].z;
                cloud_full_[i].intensity = msg->points[i].reflectivity;

                // use curvature as time of each laser points, curvature unit: ms
                cloud_full_[i].timestamp = msg->points[i].offset_time / double(1000000);

                if ((abs(cloud_full_[i].x - cloud_full_[i - 1].x) > 1e-7) ||
                    (abs(cloud_full_[i].y - cloud_full_[i - 1].y) > 1e-7) ||
                    (abs(cloud_full_[i].z - cloud_full_[i - 1].z) > 1e-7) &&
                        (cloud_full_[i].x * cloud_full_[i].x + cloud_full_[i].y * cloud_full_[i].y +
                             cloud_full_[i].z * cloud_full_[i].z >
                         (blind_ * blind_))) {
                    is_valid_pt[i] = 1;
                }
            }
        }
    });

    for (uint i = 1; i < plsize; i++) {
        if (is_valid_pt[i]) {
            cloud_out_.points.push_back(cloud_full_[i]);
        }
    }

    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
    *pcl_out = cloud_out_;
}

void PointCloudPreprocess::RoboSenseHandler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg,
                                            double *effective_head_time, double min_valid_time) {
    cloud_out_.clear();
    cloud_full_.clear();

    pcl::PointCloud<PointType> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.size();
    cloud_out_.reserve(plsize);

    double head_time = msg->header.stamp.sec + msg->header.stamp.nanosec / 1e9;
    bool recovered_header = false;

    // On dual-LiDAR M20 streams (e.g. LibraryF), ROS header.stamp can regress by 5-100 ms
    // while per-point RoboSense timestamps remain monotonically advancing. Recover the scan
    // anchor from finite advancing per-point timestamps instead of dropping the whole frame.
    if (min_valid_time > 0.0 && head_time < min_valid_time) {
        double min_pt_t = std::numeric_limits<double>::infinity();
        double max_pt_t = -std::numeric_limits<double>::infinity();
        for (const auto &pt : pl_orig.points) {
            if (!std::isfinite(pt.timestamp)) {
                continue;
            }
            if (pt.timestamp > min_valid_time - 2.0 && pt.timestamp < min_valid_time + 5.0) {
                if (pt.timestamp < min_pt_t) min_pt_t = pt.timestamp;
                if (pt.timestamp > max_pt_t) max_pt_t = pt.timestamp;
            }
        }
        if (max_pt_t <= min_valid_time || !std::isfinite(max_pt_t)) {
            if (effective_head_time) {
                *effective_head_time = head_time;
            }
            return;
        }
        head_time = std::max(min_pt_t, min_valid_time + 1e-4);
        if (head_time > max_pt_t) {
            head_time = max_pt_t;
        }
        if (max_pt_t - head_time > 0.5) {
            head_time = max_pt_t - 0.5;
        }
        recovered_header = true;
    }

    if (effective_head_time) {
        *effective_head_time = head_time;
    }

    for (int i = 0; i < pl_orig.points.size(); i++) {
        if (i % point_filter_num_ != 0) {
            continue;
        }

        const auto &pt = pl_orig.points[i];
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
            continue;
        }

        double range = static_cast<double>(pt.x) * pt.x + static_cast<double>(pt.y) * pt.y +
                       static_cast<double>(pt.z) * pt.z;

        if (range < (blind_ * blind_)) {
            continue;
        }

        PointType added_pt;
        added_pt.x = pt.x;
        added_pt.y = pt.y;
        added_pt.z = pt.z;
        added_pt.intensity = std::isfinite(pt.intensity) ? pt.intensity : 0.0f;

        double dt_ms = std::isfinite(pt.timestamp) ? (pt.timestamp - head_time) * 1e3 : 0.0;
        if (recovered_header && dt_ms < -50.0) {
            continue;
        }
        if (dt_ms < -500.0 || dt_ms > 500.0) {
            dt_ms = 0.0;
        }
        added_pt.timestamp = dt_ms;  // curvature unit: ms

        cloud_out_.points.push_back(added_pt);
    }

    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
}

void PointCloudPreprocess::VelodyneHandler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();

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
