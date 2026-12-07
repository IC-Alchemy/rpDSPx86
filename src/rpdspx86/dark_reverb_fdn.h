#pragma once

#include "algorithm.h"
#include "realtime.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace rpdspx86::dark_reverb_detail {

inline constexpr float kReferenceRate = 24000.0f;
inline constexpr float kMaxModSamples = 32.0f;  // +/-1.33 ms at the reference rate
inline constexpr float kFdnModScale = 0.35f;

struct FractionalTap {
  std::uint32_t age;
  float coefficient;
};

// First-order Thiran read. Keep the fractional delay in [0.5, 1.5) so
// the pole stays well damped. Split the offset before adding the long delay.
inline FractionalTap fractionalTap(std::uint32_t length, float offset) {
  const float age = offset - 0.5f;
  const auto whole = static_cast<std::int32_t>(std::floor(age));
  const float d = age - static_cast<float>(whole) + 0.5f;
  return {static_cast<std::uint32_t>(static_cast<std::int32_t>(length) + whole), (1.0f - d) / (1.0f + d)};
}

inline float t60Gain(float delaySeconds, float decaySeconds) {
  return std::exp(-6.90775528f * delaySeconds / decaySeconds);
}

struct DecayBands {
  float lowPole = 0.0f, highPole = 0.0f, amountSmoothing = 1.0f;
};

struct BandTrim {
  float low = 0.0f, high = 0.0f;
};

inline BandTrim bandTrim(float delaySeconds, float decaySeconds, float lowRatio, float highRatio) {
  // Additional loss relative to the broadband RT60. A ratio of 1 is neutral.
  const auto loss = [=](float ratio) {
    return -std::expm1(-6.90775528f * delaySeconds / decaySeconds * (1.0f / ratio - 1.0f));
  };
  return {loss(lowRatio), loss(highRatio)};
}

struct DecayShelf {
  BandTrim amount{};
  float bass = 0.0f, treble = 0.0f;

  float process(float x, const DecayBands& bands, BandTrim target, float gate) {
    amount.low = zapDenormal(lerp(amount.low, target.low, bands.amountSmoothing));
    amount.high = zapDenormal(lerp(amount.high, target.high, bands.amountSmoothing));
    // Cascaded cut-only shelves. Each is bounded by unity gain across the spectrum.
    const float low = lowpass(x, bass, bands.lowPole);
    if (amount.low != 0.0f) x -= gate * amount.low * low;
    const float top = lowpass(x, treble, bands.highPole);
    if (amount.high != 0.0f) x -= gate * amount.high * (x - top);
    return x;
  }

 private:
  // Bilinear one-pole: the complementary bands reach exactly 0 and 1 at
  // DC and Nyquist, so the shelf trims have the intended endpoint gains.
  static float lowpass(float x, float& state, float coefficient) {
    const float step = coefficient * (x - state);
    const float y = state + step;
    state = zapDenormal(y + step);
    return y;
  }
};

// Unnormalized Hadamard signs: Sylvester (8) and Paley (12). Their rows
// are orthogonal and every delay return contributes to every feedback line.
template <std::size_t N>
constexpr auto fdnSigns() {
  static_assert(N == 8 || N == 12, "Unsupported DarkReverb FDN size.");
  std::array<std::array<float, N>, N> signs{};
  for (std::size_t r = 0; r < N; ++r) {
    for (std::size_t c = 0; c < N; ++c) {
      if constexpr (N == 8) {
        const auto bits = r & c;
        signs[r][c] = ((bits ^ (bits >> 1u) ^ (bits >> 2u)) & 1u) ? -1.0f : 1.0f;
      } else {
        const auto residue = (r + 11 - c) % 11;
        const bool positive = r == 0 || c == 0 || residue == 1 || residue == 3 ||
                              residue == 4 || residue == 5 || residue == 9;
        signs[r][c] = positive ? 1.0f : -1.0f;
      }
    }
  }
  return signs;
}

template <std::size_t N, class Sample, float (*Load)(Sample), Sample (*Store)(float)>
class FeedbackDelayNetwork {
  static constexpr auto kSigns = fdnSigns<N>();
  static constexpr float kNorm = N == 8 ? 0.3535533906f : 0.2886751346f;
  // Reference delay lengths at 24 kHz. They have comparable mean delay but
  // different arrival patterns; the 12-line network overlaps more paths.
  static constexpr auto kLengths = [] {
    if constexpr (N == 8) {
      return std::array<int, N>{487, 653, 811, 1019, 1193, 1429, 1697, 1949};
    } else {
      return std::array<int, N>{419, 557, 661, 797, 911, 1039, 1213, 1361, 1543, 1723, 1931, 2179};
    }
  }();

 public:
  static constexpr std::size_t storageSamples(std::size_t capacity, float rate) {
    std::size_t total = 0;
    for (const auto length : kLengths) total += delaySamples(length, capacity, rate) + padding(rate);
    return total;
  }

  void prepare(std::size_t capacity, float rate) {
    buffer_.resize(storageSamples(capacity, rate));
    std::uint32_t base = 0;
    for (std::size_t i = 0; i < N; ++i) {
      auto& line = lines_[i];
      line.base = base;
      line.delay = delaySamples(kLengths[i], capacity, rate);
      line.size = line.delay + padding(rate);
      line.seconds = static_cast<float>(line.delay) / rate;
      base += line.size;
    }
  }

  void reset() {
    std::fill(buffer_.begin(), buffer_.end(), Sample{});
    for (auto& line : lines_) {
      line.write = 0;
      line.interp = line.damping = line.dc = 0.0f;
      line.shelf = {line.trim};
    }
  }

  void setDecay(float seconds, float lowRatio, float highRatio) {
    for (auto& line : lines_) {
      line.gain = t60Gain(line.seconds, seconds);
      line.trim = bandTrim(line.seconds, seconds, lowRatio, highRatio);
    }
  }

  std::array<float, 2> process(float left, float right, const std::array<float, 4>& lfoA,
                               const std::array<float, 4>& lfoB, float depth, float damping,
                               float dcPole, float dcGain, const DecayBands& bands, float gate) {
    std::array<float, N> returns{};
    std::array<float, N> feedback{};
    const float excitationL = left * gate * kNorm;
    const float excitationR = right * gate * kNorm;
    for (std::size_t i = 0; i < N; ++i) {
      auto& line = lines_[i];
      const float offset = depth * (0.65f * lfoA[i % 4] + 0.35f * lfoB[(i + i / 4 + N / 4) % 4]);
      returns[i] = read(line, offset);
      // Blend a low-pass into the loop instead of compounding a full pole
      // on every short delay. Keep the subsonic trap active during freeze.
      line.damping = zapDenormal(lerp(line.damping, returns[i], damping));
      float x = lerp(returns[i], line.damping, 0.4f * gate);
      const float dc = x - line.dc;
      line.dc = zapDenormal(line.dc + dcPole * dc);
      x = line.shelf.process(dcGain * dc, bands, line.trim, gate);
      feedback[i] = x * lerp(1.0f, line.gain, gate);
    }

    for (std::size_t i = 0; i < N; ++i) {
      auto& line = lines_[i];
      const float mixed = dot(kSigns[i], feedback) * kNorm;
      const float x = mixed + kSigns[0][i] * excitationL + kSigns[1][i] * excitationR;
      buffer_[line.base + line.write] = Store(zapDenormal(clamp(x, -16.0f, 16.0f)));
      line.write = line.write == 0 ? line.size - 1 : line.write - 1;
    }
    return {kNorm * dot(kSigns[2], returns), kNorm * dot(kSigns[3], returns)};
  }

 private:
  struct LineState {
    std::uint32_t base = 0, delay = 0, size = 0, write = 0;
    float seconds = 0.0f, gain = 1.0f;
    float interp = 0.0f, damping = 0.0f, dc = 0.0f;
    BandTrim trim{};
    DecayShelf shelf{};
  };

  static constexpr std::uint32_t delaySamples(int length, std::size_t capacity, float rate) {
    return static_cast<std::uint32_t>(length * (capacity / 16384.0) * (rate / static_cast<double>(kReferenceRate))) | 1u;
  }

  static constexpr std::uint32_t padding(float rate) {
    return static_cast<std::uint32_t>(rate * (kFdnModScale * kMaxModSamples / kReferenceRate)) + 3u;
  }

  static float dot(const std::array<float, N>& a, const std::array<float, N>& b) {
    float sum = 0.0f;
    for (std::size_t i = 0; i < N; ++i) sum += a[i] * b[i];
    return sum;
  }

  float tap(const LineState& line, std::uint32_t age) const {
    const auto index = line.write + age;
    return Load(buffer_[line.base + (index < line.size ? index : index - line.size)]);
  }

  float read(LineState& line, float offset) const {
    const auto delay = fractionalTap(line.delay, offset);
    const float result = delay.coefficient * (tap(line, delay.age) - line.interp) + tap(line, delay.age + 1u);
    line.interp = zapDenormal(result);
    return result;
  }

  std::array<LineState, N> lines_{};
  std::vector<Sample> buffer_;
};

}  // namespace rpdspx86::dark_reverb_detail
