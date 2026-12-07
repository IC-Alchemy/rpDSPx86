#pragma once

// Optional named-module wrapper for delay_bbd_precise(). The recipe remains the
// low-level API; this class owns its storage and parameters.

#include "DSPFunctions.h"
#include "algorithm.h"
#include "delay_line.h"

#include <cstddef>
#include <type_traits>

namespace rpdspx86 {

template <size_t Capacity>
class BbdDelay {
  static_assert(Capacity == 0 || Capacity > 1,
                "BbdDelay capacity must be greater than one sample.");

 public:
  BbdDelay() = default;

  template <size_t C = Capacity, std::enable_if_t<C == 0, int> = 0>
  explicit BbdDelay(size_t capacity) : buffer_(capacity) {}

  size_t capacity() const { return buffer_.size(); }

  void prepare(float sampleRate) {
    (void)safeSampleRate(sampleRate);  // Kept for the standard module lifecycle.
    reset();
  }

  void reset() {
    buffer_.clear();
    state_ = {};
  }

  // Clock is the virtual BBD clock: 0.05..1.0, not Hz. Lower values lengthen
  // and darken the delay while sweeping the repeat pitch.
  void setClock(float clock) { clock_ = clamp(clock, 0.05f, 1.0f); }
  void setFeedback(float feedback) { feedback_ = feedback; }

  float process(float input) {
    return delay_bbd_precise(input, buffer_.data(), static_cast<int>(capacity()),
                             clock_, feedback_, state_);
  }

 private:
  float clock_ = 1.0f;
  float feedback_ = 0.0f;
  detail::DelayBuffer<Capacity> buffer_;
  BbdDelayState state_;
};

// Construct with a stage count on the control thread before processing.
using LongBbdDelay = BbdDelay<0>;

}  // namespace rpdspx86
