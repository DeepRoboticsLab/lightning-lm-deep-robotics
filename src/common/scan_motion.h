#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace lightning {

// A registration between sensor frames, before a map has been consulted.
// It may initialize a search, never authenticate a match or set covariance.
struct ScanMotion {
    double start = 0., end = 0.;
    std::array<double, 3> turn{}, translation{};
    uint32_t support = 0;
    double pivot = 0.;

    bool Valid(double stamp) const {
        const auto finite = [](double d) { return std::isfinite(d); };
        return start >= 0. && finite(start) && finite(end) && end == stamp && end - start > .15 && end - start < .25 &&
               support >= 60 && finite(pivot) && pivot > 0. && pivot <= 1. &&
               std::all_of(turn.begin(), turn.end(), finite) &&
               std::all_of(translation.begin(), translation.end(), finite);
    }
};

}  // namespace lightning
