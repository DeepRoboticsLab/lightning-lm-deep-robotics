#include "pointcloud_preprocess.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>

#include <glog/logging.h>

namespace lightning {
namespace {
// Read unaligned fields without assuming the driver's padding, row alignment or ABI.
template <typename T>
T Read(const uint8_t *src) {
    T value;
    std::memcpy(&value, src, sizeof(T));
    return value;
}

void AddPoint(PointCloudType &cloud, float x, float y, float z, float intensity, double ms) {
    PointType p;
    p.x = x;
    p.y = y;
    p.z = z;
    p.data[3] = 1.f;
    p.intensity = intensity;
    p.timestamp = ms;
    cloud.push_back(p);
}
}  // namespace

void PointCloudPreprocess::Set(LidarType lid_type, double bld, int pfilt_num) {
    lidar_type_ = lid_type;
    blind_ = bld;
    point_filter_num_ = std::max(1, pfilt_num);
}

void PointCloudPreprocess::Process(const sensor_msgs::msg::PointCloud2::SharedPtr &msg, PointCloudType::Ptr &pcl_out) {
    cloud_out_.clear();
    if (msg && msg->width && msg->height && point_filter_num_ > 0) {
        switch (lidar_type_) {
            case LidarType::ROBOSENSE:
                RoboSenseHandler(msg);
                break;
            case LidarType::VELO32:
                VelodyneHandler(msg);
                break;
            default:
                LOG(ERROR) << "Error LiDAR Type";
        }
    }
    pcl_out->swap(cloud_out_);
}

void PointCloudPreprocess::Process(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg,
                                   PointCloudType::Ptr &pcl_out) {
    pcl_out->clear();
    if (!msg || point_filter_num_ <= 0 || !msg->point_num || msg->point_num != msg->points.size()) return;
    const size_t stride = point_filter_num_;
    pcl_out->reserve(msg->point_num / stride + 1);
    for (size_t i = 0; i < msg->points.size(); ++i) {
        const auto &p = msg->points[i];
        if (p.line >= num_scans_ || (p.tag & 0x30) > 0x10) continue;
        const float r2 = p.x * p.x + p.y * p.y + p.z * p.z;
        if (!std::isfinite(r2) || r2 <= blind_ * blind_) continue;
        if (i && p.x == msg->points[i - 1].x && p.y == msg->points[i - 1].y && p.z == msg->points[i - 1].z)
            continue;
        // Rotate the selected offset per stride to avoid sampling a single Livox line.
        if (i % stride != (i / stride) % stride && i + 1 != msg->points.size()) continue;
        AddPoint(*pcl_out, p.x, p.y, p.z, p.reflectivity, p.offset_time * 1.e-6);
    }
}

namespace {
void DecodeRoboSense(const sensor_msgs::msg::PointCloud2::SharedPtr &msg, int point_filter_num_, int num_scans_,
                     double blind_, PointCloudType &cloud_out_, std::vector<size_t> *selected) {
    using Field = sensor_msgs::msg::PointField;
    const size_t step = msg->point_step;
    const size_t row = msg->row_step;
    if (msg->is_bigendian || !step || step * msg->width > row || row * msg->height > msg->data.size()) {
        LOG(WARNING) << "Unsupported or truncated RoboSense layout";
        return;
    }
    const auto field = [&](const char *name, uint8_t type, size_t length) -> int {
        for (const auto &f : msg->fields) {
            if (f.name == name && f.datatype == type && f.count == 1 && size_t(f.offset) + length <= step)
                return f.offset;
        }
        return -1;
    };
    const int x = field("x", Field::FLOAT32, 4), y = field("y", Field::FLOAT32, 4), z = field("z", Field::FLOAT32, 4);
    const int stamp = field("timestamp", Field::FLOAT64, 8);
    const int intensity = field("intensity", Field::FLOAT32, 4), reflectivity = field("intensity", Field::UINT8, 1);
    if (x < 0 || y < 0 || z < 0 || stamp < 0 || (intensity < 0 && reflectivity < 0)) {
        LOG(WARNING) << "Missing RoboSense XYZI or absolute point timestamps";
        return;
    }
    const double header = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    const size_t stride = point_filter_num_;
    // A merged cloud can contain more than one head. When the driver
    // preserves complete, simultaneous firings, use their observed length.
    // Otherwise the configured ring count is only a hint, never a modulus
    // for permanently excluding other channels.
    const size_t rings = std::max(1, num_scans_);
    const auto time_at = [&](size_t k) { return Read<double>(msg->data.data() + k * step + stamp); };
    const size_t firing = [&]() -> size_t {
        if (msg->height != 1 || stride == 1 || msg->width < 4 * rings) return 0;
        const double first = time_at(0);
        if (!std::isfinite(first)) return 0;
        size_t count = 1;
        while (count <= msg->width / 4 && time_at(count) == first) ++count;
        if (count < rings || count > msg->width / 4 || msg->width % count != 0) return 0;
        for (size_t k = count; k < msg->width; k += count) {
            const double t = time_at(k);
            if (!std::isfinite(t) || t == time_at(k - 1)) return 0;
            for (size_t j = 1; j < count; ++j)
                if (time_at(k + j) != t) return 0;
        }
        return count;
    }();
    const size_t channels = firing ? firing : rings;
    const size_t phases = std::gcd(stride, channels);
    const size_t period = stride * (channels / phases);
    // If there is no regular firing order, rotate through all offsets
    // within and across blocks. A channel cycle dividing 8 * period sees
    // every possible stride offset over stride groups of eight blocks.
    constexpr size_t blocks = 8;
    size_t next_boundary = 0, block = 0, phase = 0;
    cloud_out_.reserve(size_t(msg->width) * msg->height / stride + 2);
    size_t i = 0, invalid = 0;
    for (size_t h = 0; h < msg->height; ++h) {
        const auto *line = msg->data.data() + row * h;
        for (size_t w = 0; w < msg->width; ++w, ++i) {
            if (i == next_boundary) {
                if (firing && i && time_at(i) < time_at(i - period)) block = 0;
                phase = firing ? block % phases : ((block % blocks) + (block / blocks)) % stride;
                ++block;
                next_boundary += period;
            }
            if (i % stride != phase && (w + 1 != msg->width || h + 1 != msg->height)) continue;
            const auto *p = line + w * step;
            const float px = Read<float>(p + x), py = Read<float>(p + y), pz = Read<float>(p + z);
            const float r2 = px * px + py * py + pz * pz;
            const float value = intensity >= 0 ? Read<float>(p + intensity) : p[reflectivity];
            const double ms = (Read<double>(p + stamp) - header) * 1000.;
            if (!std::isfinite(r2) || !std::isfinite(ms) || !std::isfinite(value) || std::abs(ms) > 500.) {
                ++invalid;
                continue;
            }
            if (r2 <= blind_ * blind_) continue;
            AddPoint(cloud_out_, px, py, pz, value, ms);
            if (selected) selected->push_back(i);
        }
    }
    if (invalid) { LOG_EVERY_N(WARNING, 100) << "Discard invalid returns: " << invalid; }
}

} // namespace

void PointCloudPreprocess::RoboSenseHandler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    DecodeRoboSense(msg, point_filter_num_, num_scans_, blind_, cloud_out_, nullptr);
}

namespace lio {
void ProcessAndIndex(PointCloudPreprocess& settings, const sensor_msgs::msg::PointCloud2::SharedPtr &msg,
                     PointCloudType &cloud, std::vector<size_t> &selected) {
    selected.clear();
    cloud.clear();
    if (msg && msg->width && msg->height && settings.PointFilterNum() > 0) {
        DecodeRoboSense(msg, settings.PointFilterNum(), settings.NumScans(), settings.Blind(), cloud, &selected);
    }
}
} // namespace lio

void PointCloudPreprocess::VelodyneHandler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();

    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    if (!plsize) return;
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
            if (layer >= num_scans_) continue;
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
