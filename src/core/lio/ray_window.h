#pragma once
#include <cstddef>
#include "common/scan_motion.h"

namespace lightning::lio::ray_window {
class Window;
Window* Create() noexcept;
void Destroy(Window*) noexcept;
void Clear(Window*) noexcept;
// Points are XYZ with double sensor time. Only the terminal packet requests
// a motion estimate. A failed solve invalidates the history.
bool Push(Window*, const double* xyzt, std::size_t count, double end, ScanMotion* result) noexcept;
}  // namespace lightning::lio::ray_window
