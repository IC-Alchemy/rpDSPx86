#pragma once

// Optional named-module wrapper for delay_tape(). The recipe remains the
// low-level API; this class owns its storage and parameters.

#include "DSPFunctions.h"
#include "algorithm.h"
#include "delay_line.h"

#include <array>
#include <cstddef>
#include <type_traits>

namespace rpdspx86 {

template <size_t Capacity>
class TapeDelay {
  static_assert(Capacity == 0 || Capacity > 6,
                "TapeDelay capacity must leave room for its modulated read head.");
  static_assert(Capacity <= kMaxLongDelayCapacity,
                "TapeDelay float indices must represent every buffer slot.");
  using Position = std::conditional_t<Capacity == 0, double, float>;

 public:
  TapeDelay() = default;

  template <size_t C = Capacity, std::enable_if_t<C == 0, int> = 0>
  explicit TapeDelay(size_t capacity) : buffer_(capacity) {}

  size_t capacity() const { return buffer_.size(); }

  void prepare(float sampleRate) {
    sampleRate_ = safeSampleRate(sampleRate);
    coefficients_ = make_delay_tape_coefficients(sampleRate_);
    reset();
  }

  void reset() {
    buffer_.clear();
    state_.fill(0.0f);
  }

  void setDelaySamples(Position samples) { delaySamples_ = samples; }
  void setDelayMilliseconds(Position milliseconds) {
    setDelaySamples(milliseconds * static_cast<Position>(0.001) * sampleRate_);
  }
  void setWowSamples(float samples) { wowSamples_ = samples; }
  void setFeedback(float feedback) { feedback_ = feedback; }

  float process(float input) {
    // The recipe clamps both read-head excursions, including when the user
    // changes delay/wow between samples. Timing coefficients are cached.
    return detail::delayTape(input, buffer_.data(), static_cast<int>(capacity()),
                             delaySamples_, wowSamples_, feedback_, coefficients_, state_.data());
  }

 private:
  float sampleRate_ = kDefaultSampleRate;
  Position delaySamples_ = 1.0f;
  float wowSamples_ = 0.0f;
  float feedback_ = 0.0f;
  TapeDelayCoefficients coefficients_{};
  detail::DelayBuffer<Capacity, 7> buffer_;
  std::array<float, 4> state_{};
};

// Construct with a sample capacity on the control thread before processing.
using LongTapeDelay = TapeDelay<0>;

}  // namespace rpdspx86
