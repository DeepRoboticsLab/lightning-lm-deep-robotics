#include "map_epoch.h"
#include <glog/logging.h>
#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace lightning {
void MapEpoch::capture(const Frames& live, bool use_optimizer) {
    optimized = use_optimizer;
    frames.reserve(live.size());
    seed.reserve(live.size());
    for (const auto& k : live) {
        if (!k || k->GetID() != frames.size() || !k->GetCloud() || k->GetCloud()->empty())
            throw std::runtime_error("Invalid keyframe at map export");
        auto copy = std::make_shared<Keyframe>(k->GetID(), k->GetCloud(), k->GetState(), k->GetGyroInterval());
        copy->SetLIOPose(k->GetLIOPose());
        if (optimized) copy->SetOptPose(k->GetOptPose());
        seed.push_back(copy->GetLidarPose(optimized));
        frames.emplace_back(std::move(copy));
    }
    drained = InputTiming::now();
}

void MapEpoch::refine() {
    using namespace crossing;
    const bool unreviewed = !history.accepted.empty() && history.reviewed < history.accepted.back().second;
    if (!optimized || !history.complete || unreviewed || history.checks.size() < 2 || frames.size() > 20000) {
        LOG(INFO) << "MAP_REVIEW skipped checks=" << history.checks.size() << " valid=" << history.complete
                  << " loops=" << history.accepted.size() << " unreviewed=" << unreviewed;
        return;
    }
    const auto start = InputTiming::now();
    Track poses;
    Scans scans;
    std::vector<double> times;
    size_t total = 0;
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto& k = frames[i];
        const auto input = k->GetCloud();
        total += input->size();
        if (input->size() > 200000 || total > 20000000) {
            LOG(WARNING) << "MAP_REVIEW skipped cloud size bound";
            return;
        }
        poses.push_back({seed[i].translation(), seed[i].unit_quaternion().normalized()});
        times.push_back(k->GetState().timestamp_);
        auto& cloud = scans.emplace_back();
        cloud.reserve(input->size());
        for (const auto& p : *input) cloud.emplace_back(p.x, p.y, p.z);
    }
    const Result result = Review(poses, times, scans, history);
    const auto& balance = result.balance;
    LOG(INFO) << std::setprecision(12) << "MAP_BALANCE considered=" << balance.considered
              << " accepted=" << balance.accepted << " step=" << balance.step
              << " sections=" << balance.sections << " variables=" << balance.variables
              << " odd=" << balance.odd << " before=" << balance.before << " after=" << balance.after;
    const auto& suffix = result.suffix;
    if (suffix.considered) {
        const auto& f = suffix.prediction;
        const auto& check = suffix.terminal;
        LOG(INFO) << std::setprecision(12) << "MAP_SUFFIX anchor=" << suffix.anchor.first << "," << suffix.anchor.second
                  << " terminal=" << (frames.size() - 1) << " step=" << suffix.step << " span=" << suffix.span
                  << " confirmed=" << suffix.confirmed << " applied=" << result.applied()
                  << " frames=" << f.frames[0] << "," << f.frames[1] << " points=" << f.points[0] << "," << f.points[1]
                  << " predicted=" << f.support[0] << "," << f.support[1] << " gain=" << f.gain[0] << "," << f.gain[1]
                  << " alternatives=" << f.alternatives << " held=" << f.held
                  << " rival=" << f.competitor << "," << f.alternative
                  << " independent=" << check.independent << " shift=" << suffix.max_shift
                  << " turn_deg=" << suffix.max_angle * 57.29577951308232
                  << " after=" << *std::min_element(check.after.begin(), check.after.end());
        for (int k = 0; k < 3; ++k) {
            const auto& z = check.folds[k];
            if (!z.frames[0]) continue;
            LOG(INFO) << std::setprecision(12) << "MAP_SUFFIX_FOLD batch=" << k << " ok=" << z.valid
                      << " support=" << z.support[0] << "," << z.support[1] << " gain=" << z.gain[0] << "," << z.gain[1]
                      << " alternatives=" << z.alternatives << " held=" << z.held
                      << " strongest=" << z.competitor << "," << z.alternative;
        }
    }
    const auto& gap = result.gap;
    LOG(INFO) << std::setprecision(12) << "MAP_GAP considered=" << gap.considered << " accepted=" << gap.accepted
              << " step=" << gap.step << " samples=" << gap.samples[0] << "," << gap.samples[1]
              << " before=" << gap.before[0] << "," << gap.before[1] << " after=" << gap.after[0] << "," << gap.after[1]
              << " rival=" << gap.competitor;
    for (const auto& a : result.attempts) {
        LOG(INFO) << std::setprecision(12) << "MAP_CHECK pair=" << a.ids.first << "," << a.ids.second
                  << " samples=" << a.count << " fit=" << a.estimated << " stable=" << a.stable
                  << " proposal=" << a.proposal << " gain=" << a.gain
                  << " before=" << *std::min_element(a.before.begin(), a.before.end())
                  << " after=" << *std::min_element(a.after.begin(), a.after.end()) << " protected=" << a.protected_pair
                  << " preserved=" << a.preserved << " offset=" << a.correction.p.transpose()
                  << " scatter_m_m_rad=" << a.scatter.transpose() << " support=" << a.score[0] << "," << a.score[1]
                  << "," << a.score[2] << "," << a.score[3];
    }
    for (const auto& a : result.attempts) {
        for (int k = 0; k < 3; ++k) {
            const auto& f = a.folds[k];
            if (f.frames[0] + f.frames[1] == 0) continue;
            LOG(INFO) << std::setprecision(12) << "MAP_FOLD pair=" << a.ids.first << "," << a.ids.second
                      << " batch=" << k << " corroborated=" << a.independent << " ok=" << f.valid
                      << " frames=" << f.frames[0] << "," << f.frames[1] << " points=" << f.points[0] << ","
                      << f.points[1] << " directional=" << f.support[0] << "," << f.support[1] << " gain=" << f.gain[0]
                      << "," << f.gain[1] << " disagreement=" << f.shift << "," << f.turn * 57.29577951308232
                      << " proposed=" << f.proposal << " basins=" << f.quality[0] << "," << f.quality[1] << ","
                      << f.quality[2] << "," << f.quality[3] << " spacing=" << f.separation[0] << "," << f.separation[1]
                      << " alternatives=" << f.alternatives << " held=" << f.held << " strongest=" << f.competitor
                      << "," << f.alternative;
        }
    }
    for (auto pair : result.chosen) LOG(INFO) << "MAP_CHOSEN pair=" << pair.first << "," << pair.second;
    for (auto pair : result.retained) LOG(INFO) << "MAP_RETAIN pair=" << pair.first << "," << pair.second;
    LOG(INFO) << std::setprecision(12) << "MAP_REVIEW applied=" << result.applied() << " cut=" << result.cut
              << " reviewed=" << history.reviewed << " pairs=" << result.reciprocal
              << " surfaces=" << result.plane_frames << " points=" << result.plane_points
              << " median=" << result.median_plane << " odom=" << result.worst_odom
              << " shift=" << result.max_translation << " angle_rad=" << result.max_rotation
              << " seconds=" << 1.e-9 * (InputTiming::now() - start) << " reason=" << result.reason;
    if (!result.applied()) return;
    if (balance.accepted && balance.movable.size() != frames.size()) {
        throw std::runtime_error("Balance mask does not match the captured epoch");
    }
    for (size_t i = 0; i < frames.size(); ++i) {
        if (static_cast<int>(i) <= result.cut && (!balance.accepted || !balance.movable[i])) continue;
        const auto& pose = result.poses.at(i);
        const auto state = frames[i]->GetState();
        const SE3 sensor(state.offset_R_lidar_, state.offset_t_lidar_);
        frames[i]->SetOptPose(SE3(pose.q, pose.p) * sensor.inverse());
    }
}

void MapEpoch::writeAudit(const std::string& directory, size_t sequence) const {
    if (directory.empty()) return;
    const auto root = std::filesystem::path(directory) / ("epoch-" + std::to_string(sequence));
    if (!std::filesystem::create_directory(root)) throw std::runtime_error("Map audit path occupied");
    std::ofstream stream(root / "frames.bin", std::ios::binary);
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    const uint16_t one = 1;
    if (!*reinterpret_cast<const unsigned char*>(&one)) throw std::runtime_error("Unexpected byte order");
    auto put = [&](const auto& x) { stream.write(reinterpret_cast<const char*>(&x), sizeof(x)); };
    auto pose = [&](const SE3& p) {
        const auto& a = p.translation();
        const auto q = p.unit_quaternion();
        put(std::array<double, 7>{a.x(), a.y(), a.z(), q.x(), q.y(), q.z(), q.w()});
    };
    stream.write("DORI29KF", 8);
    put(uint64_t(frames.size()));
    put(uint64_t(lidar));
    put(uint64_t(imu));
    put(drained);
    put(int64_t(history.reviewed));
    put(uint64_t(history.complete));
    for (const auto* links : {&history.checks, &history.accepted}) {
        put(uint64_t(links->size()));
        for (const auto& pair : *links) {
            put(int32_t(pair.first));
            put(int32_t(pair.second));
        }
    }
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto& k = frames[i];
        put(uint64_t(k->GetID()));
        put(k->GetState().timestamp_);
        pose(k->GetLidarPose(false));
        pose(seed.at(i));
        pose(k->GetLidarPose(optimized));
        const auto cloud = k->GetCloud();
        put(uint64_t(cloud->size()));
        std::vector<std::array<float, 5>> values;
        values.reserve(cloud->size());
        for (const auto& p : *cloud) values.push_back({p.x, p.y, p.z, p.intensity, static_cast<float>(p.timestamp)});
        stream.write(reinterpret_cast<const char*>(values.data()), values.size() * sizeof(values.front()));
    }
    put(uint64_t(complete_samples));
    put(uint64_t(samples.size()));
    for (const auto& event : samples) {
        put(event.topic);
        put(event.stamp);
        put(event.received);
        put(event.dispatched);
    }
    stream.write("DORIEND!", 8);
    stream.close();
}
}  // namespace lightning
