#pragma once

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "common/imu.h"

namespace lightning {

struct FrameResequenceOptions {
    double window_ms = 100.0;                 // nominal rotation period, only used to split a same-group multi-rotation segment
    double lookahead_ms = 300.0;              // hold until data frontier is 300 ms past frame end
    int min_points = 1000;                    // safety minimum for an emitted frame
    bool require_both_ring_groups = false;    // optionally drop frames that only contain one LiDAR group
    int ring_group_split = 96;                // M20 merged clouds: front 0..95 / rear 96..191
    int min_rings_each_group = 84;            // tolerance for missing returns
    double overlap_merge_ratio = 0.30;        // merge a chunk into the candidate frame with the largest overlap if overlap >= ratio * shorter chunk
    bool trim_prev_tail = false;              // B4: cut previous frame at next frame's actual begin and drop previous tail; B3: false (keep overlap)
};

/**
 * B3 / B4 front-end.
 *
 * Ring 0..95 and rings 96..191 are two independent 10 Hz RoboSense Airy
 * streams (front / rear). A raw message is split by ring group into actual
 * chunks with their true [first point time, last point time]. A same-group
 * segment spanning more than one rotation is split at its own approximate
 * period boundaries; there is no global anchor+k*100 grid.
 *
 * Every chunk is then assigned to the existing candidate frame with the
 * LARGEST time overlap (only complementary ring groups may share a frame):
 *   overlap = min(chunk.end, frame.end) - max(chunk.begin, frame.begin)
 * A chunk merges when overlap >= ratio * min(shorter chunk duration);
 * touching / non-overlapping chunks stay separate frames; otherwise a new
 * candidate frame is created.
 *
 * Example: raw 0..200.3 -> A [0,103.1] + B [103.1,200.3]; next raw [104,205]
 * does not overlap A, overlaps B by 96.3 ms, so B+C -> [103.1,205]; A stays.
 *
 * B3 (trim_prev_tail=false): keep every point and allow adjacent frames to
 * overlap; B2 rolling IMU history is used read-only for deskew.
 * B4 (trim_prev_tail=true): after frames are built, cut each previous frame at
 * the next frame's actual begin and drop the previous frame's tail; the next
 * frame is kept complete. No tail is moved into the next frame and no mixing.
 *
 * LiDAR and IMU are buffered together and released after the 300 ms lookahead.
 */
class FrameResequencer {
   public:
    FrameResequencer() = default;

    void Configure(const FrameResequenceOptions& options);
    bool Enabled() const { return enabled_; }
    void Reset();

    void IngestIMU(const IMUPtr& imu);
    std::vector<IMUPtr> TakeBufferedIMU();

    std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> IngestLidar(
        const sensor_msgs::msg::PointCloud2::SharedPtr& msg);

    std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> Flush();

   private:
    struct TimedPoint {
        double t_abs = 0.0;
        uint32_t offset = 0;      // byte offset of the point inside owner->data
        uint32_t owner_slot = 0;  // owner index, filled when emitting a frame
        uint16_t ring = 0;
    };

    struct Chunk {
        double begin = 0.0;  // actual first point time
        double end = 0.0;    // actual last point time
        int group = 0;       // 0 = front 0..95, 1 = rear 96..191
        std::vector<TimedPoint> points;
        std::shared_ptr<const sensor_msgs::msg::PointCloud2> owner;  // raw message backing points
    };

    struct Frame {
        double begin = 0.0;
        double end = 0.0;
        uint32_t group_mask = 0;
        std::vector<Chunk> chunks;
    };

    static int FindFieldOffset(const sensor_msgs::msg::PointCloud2& msg, const std::string& name);
    static void SetHeaderStamp(sensor_msgs::msg::PointCloud2& msg, double stamp);

    sensor_msgs::msg::PointCloud2::SharedPtr BuildOutput(
        const std::vector<TimedPoint>& points,
        const std::vector<std::shared_ptr<const sensor_msgs::msg::PointCloud2>>& owners,
        double frame_begin, double frame_end);
    std::vector<Frame> BuildFrames();
    bool EmitFrame(Frame& frame, std::vector<sensor_msgs::msg::PointCloud2::SharedPtr>& out);
    bool EmitTrimmedHeld(double cut, std::vector<sensor_msgs::msg::PointCloud2::SharedPtr>& out);
    void DrainReady(double ready_cut, std::vector<sensor_msgs::msg::PointCloud2::SharedPtr>& out, bool flush);

    FrameResequenceOptions options_;
    bool enabled_ = false;

    std::vector<Chunk> pending_;
    std::deque<IMUPtr> imu_buffer_;
    bool has_held_frame_ = false;
    Frame held_frame_;

    sensor_msgs::msg::PointCloud2::SharedPtr ref_msg_;
    double last_t_latest_ = 0.0;
    double last_emitted_begin_ = -1.0;
    size_t emitted_frames_ = 0;
    size_t emitted_points_ = 0;
    size_t dropped_frames_ = 0;
    size_t lone_group_frames_ = 0;
    double trimmed_tail_points_ = 0;
    double trimmed_tail_max_ms_ = 0.0;

    // Lightweight profiling (always accumulated; logged at Flush when LIGHTNING_B4_PROFILE=1).
    double prof_ingest_ms_ = 0.0;
    double prof_flush_ms_ = 0.0;
    uint64_t prof_ingest_calls_ = 0;
};

}  // namespace lightning
