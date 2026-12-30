#pragma once

#include <Eigen/Core>
#include <algorithm>

namespace lightning::lio {

// H has twelve columns and one row per observation. Keep the reduction
// order independent of the cache geometry seen by a worker at startup.
// Each vector dot visits a fixed panel of rows. Accumulate panel sums
// with compensation and mirror the computed triangle exactly.
inline void NormalEquations(const Eigen::MatrixXd &h, const Eigen::VectorXd &r, Eigen::Matrix<double, 12, 12> &gram,
                            Eigen::Matrix<double, 12, 1> &rhs) {
    eigen_assert(h.cols() == 12 && h.rows() == r.rows());
    constexpr Eigen::Index panel = 128;
    using Sums = Eigen::Matrix<double, 12, 13>;
    Sums sums = Sums::Zero();
    Sums carry = Sums::Zero();
    const auto add = [&](int i, int j, double value) {
        const double corrected = value - carry(i, j);
        const double next = sums(i, j) + corrected;
        carry(i, j) = (next - sums(i, j)) - corrected;
        sums(i, j) = next;
    };
    for (Eigen::Index first = 0; first < h.rows(); first += panel) {
        const auto n = std::min(panel, h.rows() - first);
        const auto rows = h.middleRows(first, n);
        for (int j = 0; j < 12; ++j) {
            const auto col = rows.col(j);
            for (int i = 0; i <= j; ++i) add(i, j, rows.col(i).dot(col));
            add(j, 12, col.dot(r.segment(first, n)));
        }
    }
    gram = sums.leftCols<12>().selfadjointView<Eigen::Upper>();
    rhs = sums.col(12);
}

}  // namespace lightning::lio
