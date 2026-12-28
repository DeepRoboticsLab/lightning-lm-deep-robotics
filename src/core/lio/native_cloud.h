#pragma once
#include <cstring>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include "common/point_def.h"
#include "core/lio/scan_motion.h"

namespace lightning {
// M20 uses packed little-endian records. Even the timestamp may be
// unaligned, so never reinterpret a record as an aligned PCL point.
inline Acquisition SelectNativeCloud(const sensor_msgs::msg::PointCloud2& msg, int stride, double blind,
                                     PointCloudType& out) {
    out.clear();
    Acquisition span;
    if (msg.is_bigendian || stride < 1 || !msg.width || !msg.height || !msg.point_step ||
        uint64_t(msg.width) * msg.point_step > msg.row_step || uint64_t(msg.row_step) * msg.height > msg.data.size())
        return span;
    auto field = [&](const char* name, uint8_t type, size_t bytes) -> size_t {
        for (const auto& f : msg.fields) {
            if (f.name == name && f.datatype == type && f.count == 1 && size_t(f.offset) + bytes <= msg.point_step)
                return f.offset;
        }
        return msg.point_step;
    };
    using F = sensor_msgs::msg::PointField;
    const size_t x = field("x", F::FLOAT32, 4), y = field("y", F::FLOAT32, 4), z = field("z", F::FLOAT32, 4);
    const size_t intensity = field("intensity", F::FLOAT32, 4), time = field("timestamp", F::FLOAT64, 8);
    if (std::max({x, y, z, intensity, time}) >= msg.point_step) return span;
    out.reserve(size_t(msg.width) * msg.height / stride + 1);
    size_t index = 0;
    for (size_t row = 0; row < msg.height; ++row) {
        const auto* p = msg.data.data() + row * msg.row_step;
        for (size_t col = 0; col < msg.width; ++col, ++index, p += msg.point_step) {
            double seconds;
            std::memcpy(&seconds, p + time, sizeof(seconds));
            span.Include(seconds);
            if (index % stride || !std::isfinite(seconds) || seconds <= 0) continue;
            PointType q;
            std::memcpy(&q.x, p + x, 4);
            std::memcpy(&q.y, p + y, 4);
            std::memcpy(&q.z, p + z, 4);
            std::memcpy(&q.intensity, p + intensity, 4);
            const double r2 = q.x * q.x + q.y * q.y + q.z * q.z;
            if (!std::isfinite(r2) || r2 < blind * blind || !std::isfinite(q.intensity)) continue;
            q.data[3] = 1;
            q.timestamp = seconds;
            out.points.push_back(q);
        }
    }
    for (auto& q : out.points) q.timestamp = (q.timestamp - span.first) * 1e3;
    out.width = out.points.size();
    out.height = 1;
    out.is_dense = false;
    return span;
}
}  // namespace lightning
