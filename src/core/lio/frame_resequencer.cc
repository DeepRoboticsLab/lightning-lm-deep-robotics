#include "core/lio/frame_resequencer.h"

#include <glog/logging.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <limits>
#include <set>

namespace lightning {

namespace {
uint64_t g_b4_hash = 1469598103934665603ULL;
uint64_t g_b4_hash_frames = 0;
uint64_t B4HashBytes(uint64_t h, const uint8_t* data, size_t n) {
    for (size_t i = 0; i < n; ++i) { h ^= data[i]; h *= 1099511628211ULL; }
    return h;
}
}  // namespace

namespace {
struct SteadyAccum {
    std::chrono::steady_clock::time_point t0{std::chrono::steady_clock::now()};
    double* dst = nullptr;
    uint64_t* calls = nullptr;
    ~SteadyAccum() {
        if (dst) *dst += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (calls) ++*calls;
    }
};
}  // namespace

void FrameResequencer::Configure(const FrameResequenceOptions& options) {
    options_ = options;
    if (options_.window_ms <= 0.0) {
        LOG(ERROR) << "FrameResequencer: invalid window_ms=" << options_.window_ms << ", disabled";
        enabled_ = false;
        return;
    }
    enabled_ = true;
    Reset();
    LOG(INFO) << "FrameResequencer enabled (chunk split + max-overlap merge): mode="
              << (options_.trim_prev_tail ? "B4(trim previous tail at next.begin)" : "B3(no trim, overlap kept)")
              << ", period=" << options_.window_ms << " ms, lookahead=" << options_.lookahead_ms
              << " ms, min_points=" << options_.min_points
              << ", overlap_merge_ratio=" << options_.overlap_merge_ratio
              << ", require_both_ring_groups=" << (options_.require_both_ring_groups ? "true" : "false")
              << ", ring_split=" << options_.ring_group_split;
}

void FrameResequencer::Reset() {
    pending_.clear();
    imu_buffer_.clear();
    has_held_frame_ = false;
    held_frame_ = Frame();
    ref_msg_.reset();
    last_t_latest_ = 0.0;
    last_emitted_begin_ = -1.0;
    emitted_frames_ = 0;
    emitted_points_ = 0;
    dropped_frames_ = 0;
    lone_group_frames_ = 0;
    trimmed_tail_points_ = 0;
    trimmed_tail_max_ms_ = 0.0;
}

int FrameResequencer::FindFieldOffset(const sensor_msgs::msg::PointCloud2& msg, const std::string& name) {
    for (const auto& f : msg.fields) {
        if (f.name == name) {
            return static_cast<int>(f.offset);
        }
    }
    return -1;
}

void FrameResequencer::SetHeaderStamp(sensor_msgs::msg::PointCloud2& msg, double stamp) {
    const double sec_floor = std::floor(stamp);
    int64_t sec = static_cast<int64_t>(sec_floor);
    int64_t nsec = static_cast<int64_t>(std::llround((stamp - sec_floor) * 1e9));
    if (nsec >= 1000000000LL) {
        sec += 1;
        nsec -= 1000000000LL;
    } else if (nsec < 0) {
        sec -= 1;
        nsec += 1000000000LL;
    }
    msg.header.stamp.sec = static_cast<int32_t>(sec);
    msg.header.stamp.nanosec = static_cast<uint32_t>(nsec);
}

void FrameResequencer::IngestIMU(const IMUPtr& imu) {
    if (!enabled_ || !imu) {
        return;
    }
    imu_buffer_.push_back(imu);
}

std::vector<IMUPtr> FrameResequencer::TakeBufferedIMU() {
    std::vector<IMUPtr> out;
    out.reserve(imu_buffer_.size());
    while (!imu_buffer_.empty()) {
        out.push_back(imu_buffer_.front());
        imu_buffer_.pop_front();
    }
    return out;
}

sensor_msgs::msg::PointCloud2::SharedPtr FrameResequencer::BuildOutput(
    const std::vector<TimedPoint>& points,
    const std::vector<std::shared_ptr<const sensor_msgs::msg::PointCloud2>>& owners,
    double frame_begin, double frame_end) {
    if (!ref_msg_ || points.empty() || points.size() < static_cast<size_t>(std::max(0, options_.min_points)) ||
        owners.empty()) {
        dropped_frames_++;
        return nullptr;
    }

    // 192-line ring set is tiny: use bitmasks instead of a std::set node per point.
    std::array<uint64_t, 4> low_mask{};
    std::array<uint64_t, 4> high_mask{};
    auto set_bit = [](std::array<uint64_t, 4>& mask, int idx) {
        if (idx >= 0 && idx < 256) mask[static_cast<size_t>(idx) >> 6] |= (1ULL << (idx & 63));
    };
    for (const auto& p : points) {
        if (p.ring < options_.ring_group_split) {
            set_bit(low_mask, static_cast<int>(p.ring));
        } else {
            set_bit(high_mask, static_cast<int>(p.ring) - options_.ring_group_split);
        }
    }
    auto bit_count = [](const std::array<uint64_t, 4>& mask) {
        int n = 0;
        for (uint64_t v : mask) n += __builtin_popcountll(v);
        return n;
    };
    const int low_rings = bit_count(low_mask);
    const int high_rings = bit_count(high_mask);
    const bool both_groups = low_rings > 0 && high_rings > 0;
    if (!both_groups) {
        lone_group_frames_++;
    }
    if (options_.require_both_ring_groups &&
        (low_rings < options_.min_rings_each_group || high_rings < options_.min_rings_each_group)) {
        dropped_frames_++;
        if (emitted_frames_ < 8 || dropped_frames_ % 100 == 0) {
            LOG(WARNING) << "FrameResequencer: drop single/incomplete group frame at " << std::fixed
                         << std::setprecision(4) << frame_begin << " pts=" << points.size()
                         << " rings low=" << low_rings << " high=" << high_rings;
        }
        return nullptr;
    }

    auto out = std::make_shared<sensor_msgs::msg::PointCloud2>();
    out->header.frame_id = ref_msg_->header.frame_id;
    SetHeaderStamp(*out, frame_begin);
    out->height = 1;
    out->width = static_cast<uint32_t>(points.size());
    out->fields = ref_msg_->fields;
    out->is_bigendian = ref_msg_->is_bigendian;
    out->point_step = ref_msg_->point_step;
    out->row_step = static_cast<uint32_t>(points.size() * ref_msg_->point_step);
    out->is_dense = ref_msg_->is_dense;
    const size_t out_step = static_cast<size_t>(ref_msg_->point_step);
    out->data.resize(points.size() * out_step);
    uint8_t* dst = out->data.data();
    for (size_t i = 0; i < points.size(); ++i) {
        const auto& p = points[i];
        if (p.owner_slot >= owners.size() || !owners[p.owner_slot]) {
            dropped_frames_++;
            return nullptr;
        }
        const auto& owner = *owners[p.owner_slot];
        const size_t src_step = static_cast<size_t>(owner.point_step);
        if (p.offset + src_step > owner.data.size()) {
            dropped_frames_++;
            return nullptr;
        }
        uint8_t* d = dst + i * out_step;
        if (src_step == out_step) {
            std::memcpy(d, owner.data.data() + p.offset, out_step);
        } else {
            std::memset(d, 0, out_step);
            std::memcpy(d, owner.data.data() + p.offset, std::min(src_step, out_step));
        }
    }

    if (std::getenv("LIGHTNING_B4_HASH")) {
        uint64_t h = B4HashBytes(B4HashBytes(1469598103934665603ULL, out->data.data(), out->data.size()),
                                 reinterpret_cast<const uint8_t*>(&frame_begin), sizeof(frame_begin));
        h = B4HashBytes(h, reinterpret_cast<const uint8_t*>(&frame_end), sizeof(frame_end));
        h = B4HashBytes(h, reinterpret_cast<const uint8_t*>(&out->width), sizeof(out->width));
        g_b4_hash = (g_b4_hash ^ h) * 1099511628211ULL;
        ++g_b4_hash_frames;
    }
    if (last_emitted_begin_ >= 0.0 && frame_begin <= last_emitted_begin_ + 1e-9) {
        LOG(ERROR) << "FrameResequencer: non-monotonic frame begin " << std::fixed << std::setprecision(6)
                   << frame_begin << " <= previous " << last_emitted_begin_;
    }
    last_emitted_begin_ = frame_begin;
    emitted_frames_++;
    emitted_points_ += points.size();
    if (emitted_frames_ <= 8 || emitted_frames_ % 100 == 0) {
        LOG(INFO) << "FrameResequencer: emit #" << emitted_frames_ << " [" << std::fixed << std::setprecision(4)
                  << frame_begin << "," << frame_end << ") pts=" << points.size()
                  << " rings low=" << low_rings << " high=" << high_rings;
    }
    return out;
}

std::vector<FrameResequencer::Frame> FrameResequencer::BuildFrames() {
    std::sort(pending_.begin(), pending_.end(), [](const Chunk& a, const Chunk& b) {
        if (a.begin != b.begin) return a.begin < b.begin;
        return a.end < b.end;
    });

    std::vector<Frame> frames;
    const double ratio = options_.overlap_merge_ratio;
    for (auto& c : pending_) {
        int best = -1;
        double best_overlap = 0.0;
        const double dur_c = c.end - c.begin;
        for (size_t fi = 0; fi < frames.size(); ++fi) {
            auto& f = frames[fi];
            if ((f.group_mask & (1u << c.group)) != 0) {
                continue;  // never merge two chunks of the same ring group into one frame
            }
            const double ov = std::min(c.end, f.end) - std::max(c.begin, f.begin);
            const double dur_f = f.end - f.begin;
            const double threshold = std::max(0.005, ratio * std::min(dur_c, dur_f));
            if (ov >= threshold && ov > best_overlap) {
                best = static_cast<int>(fi);
                best_overlap = ov;
            }
        }
        if (best >= 0) {
            auto& f = frames[static_cast<size_t>(best)];
            f.begin = std::min(f.begin, c.begin);
            f.end = std::max(f.end, c.end);
            f.group_mask |= (1u << c.group);
            f.chunks.push_back(std::move(c));
        } else {
            Frame f;
            f.begin = c.begin;
            f.end = c.end;
            f.group_mask = (1u << c.group);
            f.chunks.push_back(std::move(c));
            frames.push_back(std::move(f));
        }
    }
    std::sort(frames.begin(), frames.end(),
              [](const Frame& a, const Frame& b) { return a.begin < b.begin; });
    return frames;
}

bool FrameResequencer::EmitFrame(Frame& frame, std::vector<sensor_msgs::msg::PointCloud2::SharedPtr>& out) {
    std::vector<TimedPoint> pts;
    std::vector<std::shared_ptr<const sensor_msgs::msg::PointCloud2>> owners;
    size_t total = 0;
    for (const auto& c : frame.chunks) total += c.points.size();
    pts.reserve(total);
    owners.reserve(frame.chunks.size());
    for (auto& c : frame.chunks) {
        const uint32_t owner_slot = static_cast<uint32_t>(owners.size());
        owners.push_back(c.owner);
        for (auto& p : c.points) {
            p.owner_slot = owner_slot;
            pts.push_back(std::move(p));
        }
    }
    std::sort(pts.begin(), pts.end(), [](const TimedPoint& a, const TimedPoint& b) { return a.t_abs < b.t_abs; });
    auto msg = BuildOutput(pts, owners, frame.begin, frame.end);
    if (msg) {
        out.push_back(msg);
    }
    return msg != nullptr;
}

bool FrameResequencer::EmitTrimmedHeld(double cut, std::vector<sensor_msgs::msg::PointCloud2::SharedPtr>& out) {
    if (!has_held_frame_) {
        return false;
    }
    auto& f = held_frame_;
    const double overlap_ms = std::max(0.0, (f.end - cut) * 1e3);
    std::vector<TimedPoint> pts;
    std::vector<std::shared_ptr<const sensor_msgs::msg::PointCloud2>> owners;
    size_t total = 0;
    for (const auto& c : f.chunks) total += c.points.size();
    pts.reserve(total);
    owners.reserve(f.chunks.size());
    size_t dropped = 0;
    double dropped_ms = 0.0;
    for (auto& c : f.chunks) {
        const uint32_t owner_slot = static_cast<uint32_t>(owners.size());
        owners.push_back(c.owner);
        for (auto& p : c.points) {
            if (p.t_abs < cut - 1e-12) {
                p.owner_slot = owner_slot;
                pts.emplace_back(std::move(p));
            } else {
                ++dropped;
                dropped_ms = std::max(dropped_ms, (p.t_abs - cut) * 1e3);
            }
        }
    }
    const bool had_overlap = dropped > 0;
    trimmed_tail_points_ += dropped;
    trimmed_tail_max_ms_ = std::max(trimmed_tail_max_ms_, dropped_ms);
    if (had_overlap && (emitted_frames_ < 8 || emitted_frames_ % 100 == 0)) {
        LOG(INFO) << "FrameResequencer B4 trim: prev=[" << std::fixed << std::setprecision(4) << f.begin << ","
                  << f.end << ") cut=" << cut << " overlap_ms=" << overlap_ms << " dropped_pts=" << dropped
                  << " max_dropped_tail_ms=" << dropped_ms << " kept_pts=" << pts.size();
    }
    bool ok = false;
    if (pts.size() >= static_cast<size_t>(std::max(0, options_.min_points))) {
        std::sort(pts.begin(), pts.end(), [](const TimedPoint& a, const TimedPoint& b) { return a.t_abs < b.t_abs; });
        const double new_end = pts.back().t_abs;
        auto msg = BuildOutput(pts, owners, f.begin, new_end);
        if (msg) {
            out.push_back(msg);
            ok = true;
        }
    } else {
        dropped_frames_++;
    }
    has_held_frame_ = false;
    held_frame_ = Frame();
    return ok;
}

void FrameResequencer::DrainReady(double ready_cut, std::vector<sensor_msgs::msg::PointCloud2::SharedPtr>& out,
                                  bool flush) {
    if (pending_.empty() && !flush) {
        return;
    }
    auto frames = BuildFrames();
    pending_.clear();

    std::vector<Frame> ready;
    std::vector<Frame> keep;
    bool keeping = false;
    for (auto& f : frames) {
        if (!keeping && (flush || f.end <= ready_cut + 1e-9)) {
            ready.push_back(std::move(f));
        } else {
            keeping = true;
            keep.push_back(std::move(f));
        }
    }
    for (auto& f : keep) {
        for (auto& c : f.chunks) {
            pending_.push_back(std::move(c));
        }
    }

    for (auto& f : ready) {
        if (options_.trim_prev_tail) {
            // B4: keep one frame pending until the next frame's actual begin is known.
            if (has_held_frame_) {
                EmitTrimmedHeld(f.begin, out);
            }
            held_frame_ = std::move(f);
            has_held_frame_ = true;
        } else {
            // B3: no trim; adjacent frames may overlap, B2 rolling history deskews them.
            EmitFrame(f, out);
        }
    }

    if (flush && has_held_frame_) {
        EmitFrame(held_frame_, out);
        has_held_frame_ = false;
        held_frame_ = Frame();
    }
}

std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> FrameResequencer::IngestLidar(
    const sensor_msgs::msg::PointCloud2::SharedPtr& msg) {
    std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> out;
    if (!enabled_) {
        out.push_back(msg);
        return out;
    }
    if (!msg || msg->data.empty() || msg->point_step == 0) {
        return out;
    }
    SteadyAccum prof{std::chrono::steady_clock::now(), &prof_ingest_ms_, &prof_ingest_calls_};

    const int ts_off = FindFieldOffset(*msg, "timestamp");
    const int ring_off = FindFieldOffset(*msg, "ring");
    if (ts_off < 0) {
        LOG(WARNING) << "FrameResequencer: PointCloud2 has no timestamp field, pass through unchanged";
        out.push_back(msg);
        return out;
    }
    if (!ref_msg_) {
        ref_msg_ = msg;
    }

    const size_t npts = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    const size_t ps = static_cast<size_t>(msg->point_step);
    const uint8_t* raw = msg->data.data();
    const size_t expected = npts * ps;
    if (msg->data.size() < expected) {
        LOG(ERROR) << "FrameResequencer: truncated PointCloud2 data (" << msg->data.size() << " < " << expected
                   << "), ignoring message";
        return out;
    }

    std::vector<TimedPoint> msg_points[2];
    double t_latest_msg = -std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < npts; ++i) {
        const uint8_t* ptr = raw + i * ps;
        double t = 0.0;
        std::memcpy(&t, ptr + ts_off, sizeof(double));
        if (!std::isfinite(t)) {
            continue;
        }
        uint16_t ring = 0;
        if (ring_off >= 0) {
            std::memcpy(&ring, ptr + ring_off, sizeof(uint16_t));
        }
        const int g = (static_cast<int>(ring) < options_.ring_group_split) ? 0 : 1;
        TimedPoint point;
        point.t_abs = t;
        point.ring = ring;
        point.offset = static_cast<uint32_t>(i * ps);
        msg_points[g].push_back(std::move(point));
        t_latest_msg = std::max(t_latest_msg, t);
    }
    if (!std::isfinite(t_latest_msg)) {
        return out;
    }
    last_t_latest_ = std::max(last_t_latest_, t_latest_msg);

    const double period = options_.window_ms * 1e-3;
    std::vector<Chunk> chunks;
    for (int g = 0; g < 2; ++g) {
        auto& pts = msg_points[g];
        if (pts.empty()) {
            continue;
        }
        std::sort(pts.begin(), pts.end(),
                  [](const TimedPoint& a, const TimedPoint& b) { return a.t_abs < b.t_abs; });
        const double span = pts.back().t_abs - pts.front().t_abs;
        if (span <= 1.25 * period) {
            // Normal case: one group's single rotation is ONE chunk with its actual interval.
            Chunk c;
            c.group = g;
            c.owner = msg;
            c.begin = pts.front().t_abs;
            c.end = pts.back().t_abs;
            c.points = std::move(pts);
            chunks.push_back(std::move(c));
            continue;
        }

        // Same-group segment spanning multiple rotations (e.g. a 200 ms rear packet):
        // split at its own approximate period boundaries; no global grid is used.
        int n = static_cast<int>(std::llround(span / period));
        if (n < 2) n = 2;
        const double t0 = pts.front().t_abs;
        size_t idx = 0;
        for (int k = 0; k < n; ++k) {
            std::vector<TimedPoint> part;
            const bool last = (k == n - 1);
            const double cut = t0 + static_cast<double>(k + 1) * period;
            while (idx < pts.size() && (last || pts[idx].t_abs < cut)) {
                part.push_back(std::move(pts[idx]));
                ++idx;
            }
            if (!part.empty()) {
                Chunk c;
                c.group = g;
                c.owner = msg;
                c.begin = part.front().t_abs;
                c.end = part.back().t_abs;
                c.points = std::move(part);
                chunks.push_back(std::move(c));
            }
            if (idx >= pts.size()) {
                break;
            }
        }
    }
    for (auto& c : chunks) {
        pending_.push_back(std::move(c));
    }

    DrainReady(last_t_latest_ - options_.lookahead_ms * 1e-3, out, false);
    return out;
}

std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> FrameResequencer::Flush() {
    std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> out;
    if (!enabled_ || !ref_msg_) {
        return out;
    }
    SteadyAccum prof{std::chrono::steady_clock::now(), &prof_flush_ms_, nullptr};
    DrainReady(1e100, out, true);
    LOG(INFO) << "B4_PROFILE ingest_calls=" << prof_ingest_calls_
              << " ingest_ms=" << std::fixed << std::setprecision(1) << prof_ingest_ms_
              << " flush_ms=" << prof_flush_ms_
              << " total_ms=" << (prof_ingest_ms_ + prof_flush_ms_)
              << " avg_ms_per_lidar=" << (prof_ingest_calls_ ? (prof_ingest_ms_ + prof_flush_ms_) / prof_ingest_calls_ : 0.0);
    if (std::getenv("LIGHTNING_B4_HASH")) {
        LOG(INFO) << "B4_HASH frames=" << g_b4_hash_frames << " hash=" << g_b4_hash;
    }
    LOG(INFO) << "FrameResequencer flush: frames=" << emitted_frames_ << " points=" << emitted_points_
              << " dropped_frames=" << dropped_frames_ << " lone_group_frames=" << lone_group_frames_
              << " trimmed_tail_points=" << trimmed_tail_points_
              << " trimmed_tail_max_ms=" << std::fixed << std::setprecision(4) << trimmed_tail_max_ms_;
    return out;
}

}  // namespace lightning
