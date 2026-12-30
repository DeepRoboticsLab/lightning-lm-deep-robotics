// Dori. Causal point-cloud cache for interrupted inter-scan motion.
// Pending packets are paired with the actual cloud selected by SyncPackages.
// No middleware stamp is used as a substitute for the selected-ray endpoint.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

#include <chrono>
#include <iomanip>
#include "common/nav_state.h"
#include "core/lio/pointcloud_preprocess.h"
#include "ray_window.h"

namespace lightning::lio {
void ProcessAndIndex(PointCloudPreprocess &settings, const sensor_msgs::msg::PointCloud2::SharedPtr &msg,
                     PointCloudType &cloud, std::vector<size_t> &selected);
class RayProposal {
    using Msg = sensor_msgs::msg::PointCloud2;
    using Raw = std::shared_ptr<const Msg>;
    struct Waiting {
        std::weak_ptr<PointCloudType> key;
        Raw raw;
        std::vector<size_t> map;
    };
    struct Accepted {
        Raw raw;
        double end;
        std::vector<size_t> map;
    };
    std::deque<Waiting> waiting_;
    std::deque<Accepted> used_;
    std::unique_ptr<ray_window::Window, decltype(&ray_window::Destroy)> solver_{nullptr, &ray_window::Destroy};
    std::vector<double> xyzt_;
    double pushed_ = -1.;
    template <class T>
    static T sample(const uint8_t *p) {
        T v;
        std::memcpy(&v, p, sizeof(T));
        return v;
    }
    bool select(const Accepted &q) {
        const auto &m = *q.raw;
        using F = sensor_msgs::msg::PointField;
        const size_t count = size_t(m.width) * m.height;
        if (count < 100 || count > 500000 || m.is_bigendian || m.point_step < 22 ||
            uint64_t(m.width) * m.point_step > m.row_step || uint64_t(m.row_step) * m.height != m.data.size())
            return false;
        auto offset = [&](const char *n, int type, uint32_t size) -> int {
            for (const auto &f : m.fields)
                if (f.name == n && f.count == 1 && f.datatype == type && f.offset <= m.point_step - size &&
                    f.offset < 65536)
                    return int(f.offset);
            return -1;
        };
        const int x = offset("x", F::FLOAT32, 4), y = offset("y", F::FLOAT32, 4), z = offset("z", F::FLOAT32, 4);
        const int ring = offset("ring", F::UINT16, 2), ts = offset("timestamp", F::FLOAT64, 8);
        if (std::min({x, y, z, ring, ts}) < 0) return false;
        xyzt_.clear();
        xyzt_.reserve(4 * std::min(count, size_t(50000)));
        size_t next = 0;
        for (size_t i = 0; i < m.height; ++i) {
            const auto *base = m.data.data() + i * m.row_step;
            for (size_t k = 0; k < m.width; ++k) {
                const size_t slot = i * m.width + k;
                if (next < q.map.size() && q.map[next] == slot) {
                    ++next;
                    continue;
                }
                const auto *p = base + k * m.point_step;
                const auto r = sample<uint16_t>(p + ring);
                if (r >= 192) return false;
                const bool secondary = r >= 96;
                const double t = sample<double>(p + ts);
                if (!std::isfinite(t)) continue;
                const double a = sample<float>(p + x), b = sample<float>(p + y), c = sample<float>(p + z);
                const double r2 = a * a + b * b + c * c;
                if (!std::isfinite(r2) || r2 <= .25) continue;
                if (!secondary && r % 3 != 1 && t <= q.end) {
                    xyzt_.insert(xyzt_.end(), {a, b, c, t});
                }
            }
        }
        return next == q.map.size() && xyzt_.size() >= 400;
    }
    void clear_solver() {
        ray_window::Clear(solver_.get());
        pushed_ = -1.;
    }

   public:
    // Called by the producer under mtx_buffer_. At most the unconsumed queue
    // plus one pending packet are retained.
    void capture(const CloudPtr &key, const Raw &raw, std::vector<size_t> selected) {
        while (!waiting_.empty() && (waiting_.front().key.expired() || waiting_.size() >= 34)) waiting_.pop_front();
        if (key && raw && raw->data.size() <= (16u << 20) && !key->empty() && !selected.empty())
            waiting_.push_back({key, raw, std::move(selected)});
    }
    // Called by the serial consumer under mtx_buffer_. The working history
    // is not shared with the producer. A dropped packet breaks the sequence.
    void advance(const CloudPtr &key, double end) {
        auto found =
            std::find_if(waiting_.begin(), waiting_.end(), [&](const Waiting &p) { return p.key.lock() == key; });
        if (found == waiting_.end()) {
            used_.clear();
            clear_solver();
            return;
        }
        if (!used_.empty()) {
            double dt = end - used_.back().end;
            if (!(dt > .075 && dt < .125)) {
                used_.clear();
                clear_solver();
            }
        }
        used_.push_back({found->raw, end, std::move(found->map)});
        waiting_.erase(waiting_.begin(), std::next(found));
        if (used_.size() > 7) used_.pop_front();
    }
    // Preserve only the observed relative motion for the internal replay.
    // This computation runs on the serial estimator thread after queue release.
    std::optional<ScanMotion> Measure(double start, double end) {
        if (used_.size() != 7 || used_[4].end != start || used_[6].end != end) return std::nullopt;
        if (!solver_) solver_.reset(ray_window::Create());
        if (!solver_) return std::nullopt;
        if (pushed_ >= end || pushed_ < used_.front().end) clear_solver();
        const auto clock = std::chrono::steady_clock::now();
        int added = 0;
        ScanMotion motion;
        for (const auto &packet : used_) {
            if (packet.end <= pushed_) continue;
            const bool last = &packet == &used_.back();
            if (!select(packet) || !ray_window::Push(solver_.get(), xyzt_.data(), xyzt_.size() / 4, packet.end,
                                                     last ? &motion : nullptr)) {
                clear_solver();
                LOG(INFO) << "RAY_INVALID " << std::setprecision(17) << end;
                return std::nullopt;
            }
            pushed_ = packet.end;
            ++added;
        }
        if (!motion.Valid(end) || motion.start != start) {
            clear_solver();
            return std::nullopt;
        }
        const auto dt = std::chrono::steady_clock::now() - clock;
        LOG(INFO) << std::setprecision(17) << "RAY_MEASURE " << end << " " << added << " "
                  << std::chrono::duration<double, std::milli>(dt).count();
        return motion;
    }
    static std::optional<SO3> Seed(const ScanMotion &m, const NavState &previous, const NavState &prior) {
        if (!m.Valid(prior.timestamp_) || m.start != previous.timestamp_) return std::nullopt;
        const SE3 extr(previous.offset_R_lidar_, previous.offset_t_lidar_);
        const Vec3d w(m.turn.data()), p(m.translation.data());
        const SE3 estimate = previous.GetPose() * extr * SE3(SO3::exp(w), p) * extr.inverse();
        const SE3 difference = prior.GetPose().inverse() * estimate;
        const double angle = difference.so3().log().norm(), length = difference.translation().norm();
        const bool safe = std::isfinite(angle) && std::isfinite(length) && angle <= .55 && length <= 1.5;
        LOG(INFO) << std::setprecision(17) << "RAY_SEED " << m.end << " " << m.start << " " << safe << " " << m.support
                  << " " << m.pivot << " " << angle << " " << length << " " << w.transpose() << " " << p.transpose();
        if (!safe) return std::nullopt;
        return estimate.so3();
    }
};
}  // namespace lightning::lio
