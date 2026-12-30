#pragma once

#include <Eigen/Eigenvalues>
#include <algorithm>

namespace lightning::lio {

// Suppress the residual combinations that are supported only by tiny
// variations in nominally parallel surface normals. Preserve all orthogonal
// information, notably height and attitude above a visible floor. Damping the
// residual AND every Jacobian column avoids artificially rescaling motion.
inline bool AttenuateBlock(Eigen::MatrixXd &H, Eigen::VectorXd &residual, bool angular) {
    const int column = angular ? 3 : 0;
    const int count = angular ? 1 : 2;
    const auto block = H.middleCols<3>(column);
    // The three-column Gram product can take the same adaptive GEMM
    // path as the larger observation matrix. Use contiguous column dots
    // before thresholding the spectrum, with one value per symmetric pair.
    Eigen::Matrix3d G;
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i <= j; ++i) G(j, i) = G(i, j) = block.col(i).dot(block.col(j));
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig;
    eig.computeDirect(G);
    if (eig.info() != Eigen::Success) return false;
    const double limit = .025 * G.trace();
    for (int k = 0; k < count; ++k) {
        const double lambda = eig.eigenvalues()[k];
        if (lambda >= limit) break;
        if (lambda <= 1e-10) continue;
        // h is a left singular vector of the whitened normal matrix.
        const Eigen::VectorXd h = block * eig.eigenvectors().col(k) / std::sqrt(lambda);
        // A spurious angular term grows with the lever arm. Give it a
        // zero-slope taper near rank loss so repeated long-range normal
        // errors do not overwhelm the gyro. Preserve translation evidence.
        const double evidence = lambda / limit;
        const double damping = 1. - (angular ? evidence * evidence : evidence);
        const Eigen::RowVectorXd coefficient = (damping * h.transpose()) * H;
        const double value = damping * h.dot(residual);
        H.noalias() -= h * coefficient;
        residual.noalias() -= value * h;
    }
    return eig.eigenvalues()[1] < limit;
}

inline void AttenuateWeakDirections(Eigen::MatrixXd &H, Eigen::VectorXd &residual) {
    if (H.rows() < 3) return;
    // One dominant plane also leaves rotation about its normal unobservable.
    // Check independent angular leverage in body coordinates after treating
    // translation. A few genuine long-range rays can still constrain spin.
    if (AttenuateBlock(H, residual, false)) AttenuateBlock(H, residual, true);
}

}  // namespace lightning::lio
