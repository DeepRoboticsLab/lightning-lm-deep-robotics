#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <vector>

namespace lightning {
// Bounded 3D translation votes in the anchor frame. One representative per
// voxel limits dense surfaces. Never use a fixed height or a route-specific prior.
template <class Cloud>
Eigen::Vector3f TranslationSeed(const Cloud& target, const Cloud& source, const Eigen::Matrix4f& initial) {
    constexpr int r = 24, width = 2 * r + 1, count = width * width * width;
    std::vector<int> votes(count);
    std::vector<Eigen::Vector3f> sums(count, Eigen::Vector3f::Zero());
    auto bin = [](int x, int y, int z) { return (x + r) * width * width + (y + r) * width + z + r; };
    const int origin = bin(0, 0, 0);
    int best = origin;
    auto elevated = [](const Cloud& cloud) {
        std::vector<Eigen::Vector3f> points;
        for (const auto& p : cloud) {
            if (p.z > 0.3f && p.getVector3fMap().squaredNorm() < 40 * 40) points.push_back(p.getVector3fMap());
        }
        return points;
    };
    const auto src = elevated(source);
    const auto dst = elevated(target);
    const size_t step = std::max<size_t>(1, (src.size() + 383) / 384);
    const size_t target_step = std::max<size_t>(1, (dst.size() + 2047) / 2048);
    int sampled = 0;
    for (size_t i = 0; i < src.size(); i += step) {
        const Eigen::Vector3f x = initial.template topLeftCorner<3, 3>() * src[i] +
                                  initial.template topRightCorner<3, 1>();
        ++sampled;
        for (size_t j = 0; j < dst.size(); j += target_step) {
            const Eigen::Vector3f d = dst[j] - x;
            if (!(d.squaredNorm() <= r * r)) continue;
            const int id = bin(std::lround(d.x()), std::lround(d.y()), std::lround(d.z()));
            sums[id] += d;
            if (++votes[id] > votes[best]) best = id;
        }
    }
    if (votes[best] < std::max(10, sampled / 16) || votes[best] <= 2 * votes[origin]) return Eigen::Vector3f::Zero();
    return sums[best] / votes[best];
}
}  // namespace lightning
