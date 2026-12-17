#include "core/lio/laser_mapping.h"

#include <pcl/common/transforms.h>

#include "core/loop_closing/revisit_plane_refine.h"

namespace lightning {

void LaserMapping::RecoverScan(bool missing_imu) {
    // Keep the target local and immutable until two subsequent scan updates
    // agree with the existing IVox map. Work in the last trusted IMU frame.
    const SE3 anchor = trusted_state_.GetPose();
    const SE3 extrinsic(trusted_state_.offset_R_lidar_, trusted_state_.offset_t_lidar_);
    CloudPtr target(new PointCloudType);
    pcl::transformPointCloud(*trusted_scan_, *target, extrinsic.matrix());
    for (auto it = all_keyframes_.rbegin(); it != all_keyframes_.rend(); ++it) {
        const auto& frame = *it;
        if (trusted_state_.timestamp_ - frame->GetState().timestamp_ > 6.0) break;
        if (!frame->IsBackbone()) continue;
        PointCloudType transformed;
        const SE3 local = anchor.inverse() * frame->GetLIOPose() * extrinsic;
        pcl::transformPointCloud(*frame->GetCloud(), transformed, local.matrix());
        *target += transformed;
    }
    auto planes = revisit_refine::ExtractPlanarCloud(target, 0.35f, 1.5);
    if (planes->valid.empty()) return;
    const auto source = VoxelGrid(scan_down_body_, 0.55f);
    if (source->size() < 60) return;
    auto state = kf_.GetX();
    const double elapsed = lidar_end_time_ - trusted_state_.timestamp_;
    const SE3 prior = anchor.inverse() * state.GetPose();
    const Vec3d up = anchor.so3().inverse() * (-trusted_state_.grav_.vec_.normalized());
    if (!prior.matrix().allFinite() || !up.allFinite()) return;

    std::vector<int> index(1);
    std::vector<float> distance(1);
    auto nearest = [&](const Vec3d& q, double radius) {
        PointType point{};
        point.getVector3fMap() = q.cast<float>();
        if (planes->tree.nearestKSearch(point, 1, index, distance) < 1 ||
            distance[0] > radius * radius) return -1;
        return index[0];
    };
    // A turn during a joint outage is unobservable from IMU integration.
    // Rank displacement and heading hypotheses using actual 3D overlap.
    auto score = [&](const SE3& pose, double radius, size_t samples) {
        const size_t stride = std::max<size_t>(1, source->size() / samples);
        const SE3 sensor = pose * extrinsic;
        double sum = 0.0;
        size_t count = 0;
        for (size_t i = 0; i < source->size(); i += stride) {
            ++count;
            if (nearest(sensor * ToVec3d(source->points[i]), radius) >= 0) {
                sum += 1.0 - distance[0] / (radius * radius);
            }
        }
        return sum / count;
    };
    struct Seed {
        SE3 pose;
        double overlap;
    };
    std::vector<Seed> seeds;
    const Vec3d travel_estimate = anchor.so3().inverse() * (scan_velocity_ * elapsed);
    auto quality = [&](const SE3& guess, double radius, size_t samples) {
        const double turn = (prior.so3().inverse() * guess.so3()).log().norm();
        // Repetitive structures can give similar overlap at different ranges.
        // Favor consistency with recent speed while allowing turns and stops.
        const double scale = std::max(0.8, 0.4 * travel_estimate.norm());
        const double mismatch = (guess.translation().norm() - travel_estimate.norm()) / scale;
        const double penalty = missing_imu ? 0.25 * mismatch * mismatch : 0.0;
        return score(guess, radius, samples) / (1.0 + 0.15 * turn * turn + penalty);
    };
    auto add = [&](const SE3& guess) { seeds.push_back({guess, quality(guess, 1.0, 300)}); };
    add(prior);
    add(SE3(prior.so3(), travel_estimate));
    if (missing_imu && elapsed > 0.6) {
        const int turns = std::min(12, static_cast<int>(std::ceil(elapsed * 4)));
        for (int step = -turns; step <= turns; ++step) {
            const Vec3d yaw = up * (step * M_PI / 12.0);
            const SO3 rotation = SO3::exp(yaw) * prior.so3();
            const Vec3d travel = SO3::exp(0.5 * yaw) * prior.translation();
            add(SE3(rotation, travel));
            add(SE3(rotation, SO3::exp(0.85 * yaw) * prior.translation()));
            add(SE3(rotation, SO3::exp(0.5 * yaw) * travel_estimate));
            add(SE3(rotation, SO3::exp(yaw) * travel_estimate));
        }
    } else if (elapsed > 1.0) {
        // An inertial attitude can remain reliable after translation drifts.
        const Vec3d velocity_step = anchor.so3().inverse() * (trusted_state_.vel_ * elapsed);
        add(SE3(prior.so3(), velocity_step));
        add(SE3(prior.so3(), SO3::exp(0.5 * prior.so3().log()) * velocity_step));
    }
    std::sort(seeds.begin(), seeds.end(), [](const Seed& a, const Seed& b) { return a.overlap > b.overlap; });
    SE3 best = prior;
    const double initial_score = quality(prior, 0.5, 1000);
    double best_score = initial_score;
    for (size_t s = 0; s < std::min<size_t>(seeds.size(), 8); ++s) {
        SE3 pose = seeds[s].pose;
        const size_t stride = std::max<size_t>(1, source->size() / 800);
        for (int iteration = 0; iteration < 10; ++iteration) {
            Mat6d H = Mat6d::Zero();
            Vec6d g = Vec6d::Zero();
            int matched = 0;
            const SE3 sensor = pose * extrinsic;
            for (size_t i = 0; i < source->size(); i += stride) {
                const Vec3d q = sensor * ToVec3d(source->points[i]);
                const int id = nearest(q, iteration < 5 ? 1.5 : 0.65);
                if (id < 0 || !planes->valid[id]) continue;
                const Vec3d& n = planes->normals[id];
                const double residual = n.dot(q - planes->centers[id]);
                const double weight = 0.20 / std::max(0.20, std::abs(residual));
                Vec6d jac;
                jac.head<3>() = n;
                jac.tail<3>() = (q - pose.translation()).cross(n);
                H.noalias() += weight * jac * jac.transpose();
                g.noalias() -= weight * residual * jac;
                ++matched;
            }
            if (matched < 30) break;
            H.diagonal().array() += 1.0;
            const Vec6d dx = H.ldlt().solve(g);
            if (!dx.allFinite() || dx.head<3>().norm() > 1.5 || dx.tail<3>().norm() > 0.3) break;
            pose = SE3(SO3::exp(dx.tail<3>()) * pose.so3(), pose.translation() + dx.head<3>());
            if (dx.norm() < 1e-4) break;
        }
        const Vec3d tilt = pose.so3() * Vec3d::UnitZ();
        if (tilt.dot(prior.so3() * Vec3d::UnitZ()) < std::cos(10.0 * M_PI / 180.0)) continue;
        const double overlap = quality(pose, 0.5, 1000);
        if (overlap > best_score) {
            best = pose;
            best_score = overlap;
        }
    }
    LOG(INFO) << "gap prior: " << prior.translation().transpose() << ", rotation=" << prior.so3().log().transpose();
    LOG(INFO) << "gap registration dt=" << elapsed << ", support=" << initial_score << " -> " << best_score
              << ", motion=" << best.translation().transpose() << ", rotation=" << best.so3().log().transpose();
    if (best_score < 0.20 || best_score <= initial_score + 0.02) return;
    const SO3 correction = (anchor * best).so3() * state.rot_.inverse();
    if (missing_imu) {
        state.vel_ = 0.5 * (correction * state.vel_) + 0.5 * (anchor.so3() * best.translation()) / elapsed;
    } else {
        state.vel_ += 2.0 * (anchor.so3() * (best.translation() - prior.translation())) / elapsed;
    }
    state.SetPose(anchor * best);
    kf_.ChangeX(state);
}

}  // namespace lightning
