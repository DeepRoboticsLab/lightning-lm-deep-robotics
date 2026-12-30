#pragma once

#include "core/registration/surfel_alignment.h"

namespace lightning::lio {

// Data for the nonlocal proposal only. A viewpoint farther than the
// search radius cannot be reached by voting around the old sensor origin.
// Center on the motion prediction and prefer the hemisphere facing the
// history. No fitted correspondence, map score or test ray selects the view.
inline bool HistoryView(registration::Points &rays, registration::Search &search, const Vec3d &travel) {
    const double baseline = travel.norm();
    // The historical submap has a bounded 55 m working radius.
    if (!(search.radius > 0. && baseline > search.radius && baseline < 55.)) return false;
    const Vec3d back = search.initial.so3().inverse() * (-travel / baseline);
    registration::Points overlap;
    overlap.reserve(rays.size() / 2);
    for (const auto &p : rays)
        if (back.dot(p.cast<double>()) >= 0.) overlap.push_back(p);
    rays.swap(overlap);
    search.origin += travel;
    search.initial.translation() = search.origin;
    return true;
}

// Beyond two search radii, many of the current near-field returns fall
// outside the historical sensor's useful range. Points on the historical
// side of the perpendicular bisector were closer to that sensor. This is
// a visibility prior, independent of the registration score and residuals.
inline bool CommonRange(registration::Points &view, const registration::Search &search, const Vec3d &previous,
                        registration::Points &reserve) {
    reserve.clear();
    const Vec3d baseline = search.origin - previous;
    if (baseline.norm() <= 2. * search.radius) return false;
    const Vec3d back = search.initial.so3().inverse() * (-baseline);
    const double half = .5 * baseline.squaredNorm();
    registration::Points common;
    for (const auto &point : view)
        if (back.dot(point.cast<double>()) > half) common.push_back(point);
    // Retain a broad view if even an approximate 40-ray check is impossible.
    if (common.size() < 200) return false;
    // The rest of the history-facing hemisphere never enters proposal
    // generation. Preserve its ordering for a final, broader check.
    reserve.reserve(view.size() - common.size());
    for (const auto &point : view)
        if (back.dot(point.cast<double>()) <= half) reserve.push_back(point);
    common.swap(view);
    return true;
}

// A sector provides less evidence against repeated structures. Require
// a clear mode and agreement with the independently extrapolated motion.
inline bool ConsistentHistory(const registration::Alignment &a, const registration::Search &search, double elapsed,
                              const Vec3d &previous) {
    // A distant sector can contain only a handful of held-out hits.
    // Keep the same minimum correspondence count as the independent
    // scan comparison, in addition to fractional support and rank.
    if (!a.valid || a.used < 40 || a.alternative > .8 * a.support) return false;
    // A large rotation also changes which sector could have been observed.
    // Measure disagreement at the scale of the bisector. The squared RMS
    // displacement of two opposite points at +/-baseline/2 has no cross term.
    const Vec3d baseline = search.origin - previous;
    const auto rotation = a.pose.so3() * search.initial.so3().inverse();
    const double shift2 = (a.pose.translation() - search.origin).squaredNorm();
    const double turn2 = .25 * (rotation * baseline - baseline).squaredNorm();
    const double limit = .8 + 2.5 * elapsed;
    return shift2 + turn2 <= limit * limit;
}

}  // namespace lightning::lio
