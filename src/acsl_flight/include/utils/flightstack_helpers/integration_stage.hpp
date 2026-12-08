// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

namespace _integration_stage_ {
// A trial RK evaluation uses controller members as working storage. Restore
// the sampled state and diagnostics after each stage, including on exceptions.
template<class T> class ScopedRestore {
 public:
  explicit ScopedRestore(T& value) : target_(value), saved_(value) {}
  ScopedRestore(const ScopedRestore&) = delete;
  ScopedRestore& operator=(const ScopedRestore&) = delete;
  ~ScopedRestore() { target_ = std::move(saved_); }
 private:
  T& target_;
  T saved_;
};

inline void validateStep(double step) {
  if (!std::isfinite(step) || step <= 0.)
    throw std::invalid_argument("Controller integration step must be finite and positive");
}
inline void checkPackedSize(int packed, std::size_t expected) {
  if (packed < 0 || static_cast<std::size_t>(packed) != expected)
    throw std::logic_error("Controller integrated-state packing size mismatch");
}
} // namespace _integration_stage_
