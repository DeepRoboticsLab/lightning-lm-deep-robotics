#pragma once
#include <numeric>
#include <tuple>
#include "crossing_internal.h"

namespace lightning::crossing::detail {
// Exact, bounded-radius queries in double precision. No tree is shared across
// changing epochs. Leaves store indices into a caller-owned, immutable cloud.
class Index {
    const Cloud& xyz_;
    std::vector<int> order_;
    std::vector<unsigned char> axis_;
    std::vector<double> split_;
    static constexpr int leaf = 12;

    void build(int a, int b) {
        if (b - a <= leaf) return;
        Vec lo = xyz_[order_[a]], hi = lo;
        for (int i = a + 1; i < b; ++i) {
            const auto& p = xyz_[order_[i]];
            lo = lo.cwiseMin(p);
            hi = hi.cwiseMax(p);
        }
        Eigen::Index axis = 0;
        (hi - lo).maxCoeff(&axis);
        const int mid = (a + b) / 2;
        axis_[mid] = static_cast<unsigned char>(axis);
        std::nth_element(order_.begin() + a, order_.begin() + mid, order_.begin() + b,
                         [&](int u, int v) { return std::tie(xyz_[u][axis], u) < std::tie(xyz_[v][axis], v); });
        split_[mid] = xyz_[order_[mid]][axis];
        build(a, mid);
        build(mid, b);
    }

   public:
    using Hit = std::pair<double, int>;  // Squared distance and original index.
    explicit Index(const Cloud& points)
        : xyz_(points), order_(points.size()), axis_(points.size()), split_(points.size()) {
        std::iota(order_.begin(), order_.end(), 0);
        build(0, static_cast<int>(order_.size()));
    }
    Index(Cloud&&) = delete;
    template <size_t K>
    std::array<Hit, K> nearest(const Vec& p, double radius) const {
        std::array<Hit, K> result;
        result.fill({radius * radius, -1});
        search(p, 0, static_cast<int>(order_.size()), result);
        return result;
    }
    Hit one(const Vec& p, double radius) const { return nearest<1>(p, radius).front(); }

   private:
    template <size_t K>
    void search(const Vec& p, int a, int b, std::array<Hit, K>& out) const {
        if (b - a <= leaf) {
            for (int j = a; j < b; ++j) {
                const int i = order_[j];
                const Hit candidate{(p - xyz_[i]).squaredNorm(), i};
                if (!(candidate < out.back())) continue;
                size_t pos = K - 1;
                while (pos && candidate < out[pos - 1]) {
                    out[pos] = out[pos - 1];
                    --pos;
                }
                out[pos] = candidate;
            }
            return;
        }
        const int m = (a + b) / 2, d = axis_[m];
        const double gap = p[d] - split_[m];
        if (gap < 0.) {
            search(p, a, m, out);
            if (gap * gap <= out.back().first) search(p, m, b, out);
        } else {
            search(p, m, b, out);
            if (gap * gap <= out.back().first) search(p, a, m, out);
        }
    }
};
}  // namespace lightning::crossing::detail
