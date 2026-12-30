#include "rate_history.h"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

namespace lightning::lio {

void RateHistory::Reset() {
    pending_.clear();
    n_ = 0;
    spacing_ = 0.;
    live_ = invalid_ = complete_ = false;
    active_.fill(false);
    moments_.resize(0, 0);
}

void RateHistory::Push(double t, const Vec& rate) {
    if (!live_ || invalid_) return;
    const double prior = pending_.empty() ? start_ : pending_.back().stamp;
    if (!(t > prior) || !std::isfinite(t) || !rate.allFinite() || rate.squaredNorm() > 1600. ||
        pending_.size() >= 512) {
        pending_.clear();
        invalid_ = true;
        return;
    }
    pending_.push_back({t, rate});
}

void RateHistory::Learn(const Strip& current) {
    if (!n_) moments_ = Eigen::MatrixXd::Zero(2 * width, 2 * width);
    Eigen::VectorXd v(2 * width);
    for (int i = 0; i < cells; ++i) {
        v.segment<3>(3 * i) = previous_full_[i];
        v.segment<3>(width + 3 * i) = current[i];
    }
    moments_.noalias() += v * v.transpose();
    ++n_;
}

RateHistory::Estimate RateHistory::Close(double end) {
    Estimate report;
    if (!std::isfinite(end)) {
        Reset();
        return report;
    }
    const double duration = end - start_;
    if (!live_ || invalid_ || duration <= gap || duration > .25 ||
        (spacing_ > 0. && std::abs(spacing_ - duration) > .1 * spacing_) ||
        (!pending_.empty() && pending_.back().stamp > end)) {
        Reset();
        live_ = true;
        start_ = end;
        return report;
    }
    if (!spacing_) spacing_ = duration;
    report.n = n_;
    report.start = start_;
    report.end = end;
    const double dt = duration / cells;
    std::array<int, cells> counts{};
    Strip data;
    Mask mask{};
    for (auto& v : data) v.setZero();
    double last = start_;
    bool whole = true;
    for (const auto& r : pending_) {
        if (r.stamp - last > gap) whole = false;
        last = r.stamp;
        const int i = std::clamp(int((r.stamp - start_) / dt), 0, cells - 1);
        ++counts[i];
        data[i] += r.w;
    }
    if (end - last > gap) whole = false;
    for (int i = 0; i < cells; ++i) {
        if (active_[i]) ++report.previous;
        if (!counts[i]) continue;
        data[i] /= counts[i];
        mask[i] = true;
        ++report.present;
    }
    if (whole && !pending_.empty()) {
        Strip dense;
        std::size_t right = 0;
        for (int i = 0; i < cells; ++i) {
            const double t = start_ + (i + .5) * dt;
            while (right < pending_.size() && pending_[right].stamp < t) ++right;
            if (!right) dense[i] = pending_.front().w;
            else if (right == pending_.size())
                dense[i] = pending_.back().w;
            else {
                const auto& a = pending_[right - 1];
                const auto& b = pending_[right];
                dense[i] = a.w + (t - a.stamp) / (b.stamp - a.stamp) * (b.w - a.w);
            }
        }
        if (complete_) Learn(dense);
        previous_full_ = dense;
    } else if (n_ && report.present < cells && (report.previous || report.present)) {
        EstimateGap(data, mask, report);
    }
    pending_.clear();
    start_ = end;
    previous_ = data;
    active_ = mask;
    complete_ = whole;
    return report;
}

void RateHistory::EstimateGap(const Strip& data, const Mask& mask, Estimate& out) const {
    // Apply this interval's mask to the empirical second moment, without
    // storing any earlier scan or building an unbounded training set.
    using Mat = Eigen::MatrixXd;
    using Block = std::vector<int>;
    std::array<Block, 2 * cells / block> feature;
    Block missing;
    int parts = 0;
    for (int i = 0; i < 2 * cells; i += block) {
        auto& f = feature[parts];
        for (int j = i; j < i + block; ++j) {
            if (j < cells ? active_[j] : mask[j - cells]) f.push_back(j);
            else if (j >= cells)
                missing.push_back(j);
        }
        if (!f.empty()) ++parts;
    }
    const int p = 3 * parts;
    if (p < 3 || n_ <= std::size_t(p) || missing.empty()) return;
    const double n = double(n_);
    Mat rows = Mat::Zero(p, 2 * width);
    Eigen::VectorXd input = Eigen::VectorXd::Zero(p);
    for (int i = 0; i < parts; ++i) {
        for (int j : feature[i]) {
            rows.middleRows<3>(3 * i) += moments_.middleRows<3>(3 * j);
            input.segment<3>(3 * i) += j < cells ? previous_[j] : data[j - cells];
        }
        rows.middleRows<3>(3 * i) /= double(feature[i].size()) * n;
        input.segment<3>(3 * i) /= double(feature[i].size());
    }
    Mat gram = Mat::Zero(p, p);
    for (int i = 0; i < parts; ++i) {
        for (int j : feature[i]) gram.middleCols<3>(3 * i) += rows.middleCols<3>(3 * j);
        gram.middleCols<3>(3 * i) /= double(feature[i].size());
    }
    const double tr = gram.trace(), sq = gram.squaredNorm();
    if (!(tr > 1.e-12)) return;
    const double denom = (n + 1. - 2. / p) * (sq - tr * tr / p);
    const double rho = denom > 0. ? std::min(1., ((1. - 2. / p) * sq + tr * tr) / denom) : 1.;
    Mat H = gram;
    H.diagonal().array() += rho * tr / p;
    Eigen::LLT<Mat> llt(H);
    if (llt.info() != Eigen::Success) return;
    const Eigen::VectorXd sol = llt.solve(input);
    const double leverage = input.dot(sol) / n;
    Strip fitted = data;
    Mat cross = Mat::Zero(p, 3);
    Eigen::Matrix3d unseen = Eigen::Matrix3d::Zero();
    for (int i : missing) {
        fitted[i - cells].noalias() = rows.middleCols<3>(3 * i).transpose() * sol;
        cross += rows.middleCols<3>(3 * i);
        for (int j : missing) unseen += moments_.block<3, 3>(3 * i, 3 * j);
    }
    const double dt = (out.end - out.start) / cells;
    const Mat fit = llt.solve(cross);
    const Eigen::Matrix3d gain = fit.transpose() * cross;
    const Eigen::Matrix3d residual = unseen - n * (gain + gain.transpose() - fit.transpose() * gram * fit);
    const double factor = (1. + leverage) * dt * dt / (n - p);
    const Eigen::Matrix3d cov = (.5 * factor) * (residual + residual.transpose());
    if (!cov.allFinite() || !std::isfinite(leverage) || !sol.allFinite()) return;

    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    for (const auto& w : fitted) {
        if (!w.allFinite()) return;
        const double speed = w.norm();
        if (speed > 1.e-15) q = q * Eigen::Quaterniond(Eigen::AngleAxisd(dt * speed, w / speed));
    }
    if (!q.coeffs().allFinite()) return;
    out.rotation = q.normalized();
    out.covariance = cov;
    out.weight = rho;
    out.leverage = leverage;
    out.dimension = p;
    out.available = true;
}
}  // namespace lightning::lio
