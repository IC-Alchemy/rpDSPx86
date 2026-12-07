#pragma once

#include "interpolation.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <limits>
#include <type_traits>
#include <vector>

namespace rpdspx86 {

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559 &&
                  std::numeric_limits<float>::digits == 24,
              "Delay buffers require IEEE binary32 samples.");

inline constexpr size_t kMaxLongDelayCapacity = size_t{1} << 24;

// Round up to whole samples and reserve two slots for the Delay and TapeDelay
// read heads. Check for zero before constructing a runtime-sized delay from
// user input: it indicates an invalid duration or a capacity above the limit.
inline constexpr size_t delayCapacityForSeconds(double seconds, double sampleRate) {
  const double samples = seconds * sampleRate;
  if (!(seconds > 0.0 && sampleRate > 0.0 && samples <= kMaxLongDelayCapacity - 2)) return 0;
  const auto whole = static_cast<size_t>(samples);
  return whole + static_cast<size_t>(samples > static_cast<double>(whole)) + 2;
}

namespace detail {

template <size_t Capacity, size_t Minimum = 2>
class DelayBuffer {
  using Storage = std::conditional_t<Capacity == 0, std::vector<float>, std::array<float, Capacity>>;

 public:
  DelayBuffer() = default;

  template <size_t C = Capacity, std::enable_if_t<C == 0, int> = 0>
  explicit DelayBuffer(size_t capacity)
      : samples_(std::clamp(capacity, Minimum, kMaxLongDelayCapacity)) {}

  size_t size() const { return samples_.size(); }
  float* data() { return samples_.data(); }
  void clear() { std::fill(samples_.begin(), samples_.end(), 0.0f); }
  float& operator[](size_t index) { return samples_[index]; }
  float operator[](size_t index) const { return samples_[index]; }

 private:
  Storage samples_ = [] {
    if constexpr (Capacity == 0) {
      return Storage(Minimum);
    } else {
      return Storage{};
    }
  }();
};

}  // namespace detail

template <size_t Capacity>
class DelayLine {
  static_assert(Capacity == 0 || Capacity > 1,
                "DelayLine capacity must be greater than one sample.");
  using Position = std::conditional_t<Capacity == 0, double, float>;
  using TapPosition = std::conditional_t<(Capacity == 0 || Capacity > kMaxLongDelayCapacity),
                                         double, float>;

 public:
  DelayLine() = default;

  template <size_t C = Capacity, std::enable_if_t<C == 0, int> = 0>
  explicit DelayLine(size_t capacity) : buffer_(capacity) {}

  size_t capacity() const { return buffer_.size(); }
  void reset() { buffer_.clear(); writeIndex_ = 0; }

  void push(float value) {
    buffer_[writeIndex_] = value;
    ++writeIndex_;
    if (writeIndex_ == capacity()) {
      writeIndex_ = 0;
    }
  }

  float read(size_t delaySamples) const {
    assert(delaySamples < capacity());
    // writeIndex_ points at the next slot, so age zero is just behind it.
    const size_t readOffset = delaySamples + 1;
    const size_t index = writeIndex_ >= readOffset
                                      ? writeIndex_ - readOffset
                                      : capacity() + writeIndex_ - readOffset;
    return buffer_[index];
  }

  float readLinear(Position delaySamples) const {
    const auto clamped = clampDelaySamples(delaySamples);
    const auto whole = static_cast<size_t>(clamped);
    const float frac = static_cast<float>(clamped - static_cast<TapPosition>(whole));
    const float a = read(whole);
    const float b = read(nextDelayIndex(whole));
    return a + (b - a) * frac;
  }

  float readCubic(Position delaySamples) const {
    // Third-order Lagrange interpolation keeps modulated delay taps smoother than
    // linear interpolation while using only four bounded reads from the ring.
    const auto clamped = clampDelaySamples(delaySamples);
    const auto whole = static_cast<size_t>(clamped);
    const float frac = static_cast<float>(clamped - static_cast<TapPosition>(whole));

    const float ym1 = read(previousDelayIndex(whole));
    const float y0 = read(whole);
    const float y1 = read(nextDelayIndex(whole));
    const float y2 = read(nextDelayIndex(nextDelayIndex(whole)));

    return cubicLagrangeInterpolate(frac, ym1, y0, y1, y2);
  }

 private:
  TapPosition clampDelaySamples(Position delaySamples) const {
    return std::max(TapPosition{0}, std::min(static_cast<TapPosition>(delaySamples),
                                             static_cast<TapPosition>(capacity() - 1)));
  }

  static constexpr size_t previousDelayIndex(size_t delaySamples) {
    return delaySamples > 0 ? delaySamples - 1 : 0;
  }

  size_t nextDelayIndex(size_t delaySamples) const {
    return delaySamples < capacity() - 1 ? delaySamples + 1 : capacity() - 1;
  }

  detail::DelayBuffer<Capacity> buffer_;
  size_t writeIndex_ = 0;
};

// Construct with a sample capacity on the control thread before processing.
using LongDelayLine = DelayLine<0>;

}  // namespace rpdspx86
