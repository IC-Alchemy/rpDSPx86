#pragma once

// Full-rate stereo reverb. Each input passes through a low cut and four
// allpass diffusers before entering opposite sides of a four-stage ring.
// Each stage has a modulated allpass, a fixed allpass, a damping filter and
// a delay. Stereo taps read the ring; decay gains set its base T60. The
// diffusers also feed two switchable feedback delay networks.
//
// Capacity is a room-size scale inherited from the 24 kHz tank. The default
// ring still has a mean transit time of about 0.64 s, independent of host
// rate. prepare() sizes the shared delay buffer on the control thread;
// reset(), process() and the parameter setters do not allocate.

#include "algorithm.h"
#include "config.h"
#include "dark_reverb_fdn.h"
#include "realtime.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

// Keep the tank stages in the sample/block loops on MSVC and clang-cl.
#if defined(_MSC_VER)
#define RPDSPX86_DARK_REVERB_INLINE __forceinline
#elif defined(__GNUC__)
#define RPDSPX86_DARK_REVERB_INLINE inline __attribute__((always_inline))
#else
#define RPDSPX86_DARK_REVERB_INLINE inline
#endif

// Every Cortex-M FPU (FPv4-SP on M4F, FPv5 on M7/M33) has VCVTB for
// half<->single conversion. GCC only exposes __fp16 with -mfp16-format=ieee,
// which Arduino and the Pico SDK do not pass, so use the instruction
// directly. Softfp and hard-float ABIs both have the S registers.
#if defined(__GNUC__) && defined(__arm__) && defined(__ARM_ARCH_PROFILE) && \
    (__ARM_ARCH_PROFILE == 'M') && defined(__ARM_FP) && (__ARM_FP & 4)
#define RPDSPX86_DARK_REVERB_VCVTB 1
#else
#define RPDSPX86_DARK_REVERB_VCVTB 0
#endif

namespace rpdspx86 {

// Stable values for preset serialization and GUI menus.
enum class DarkReverbVoicing { Character = 0, Fdn8 = 1, Fdn12 = 2 };

enum class DarkReverbStorage {
  Half,   // IEEE binary16, 2 bytes per sample
  Float,  // binary32, 4 bytes per sample
};

namespace dark_reverb_detail {

#if defined(__x86_64__) || defined(_M_X64)
inline constexpr DarkReverbStorage kDefaultStorage = DarkReverbStorage::Float;
#else
inline constexpr DarkReverbStorage kDefaultStorage = DarkReverbStorage::Half;
#endif

// Portable binary32 -> binary16, round to nearest even. Bit-exact with
// hardware IEEE conversion for every non-NaN input (checked against x86
// F16C over all 2^32 patterns); NaN becomes the default quiet NaN.
inline std::uint16_t floatToHalfSoftware(float value) {
  std::uint32_t bits;
  std::memcpy(&bits, &value, sizeof bits);
  const std::uint32_t sign = (bits >> 16) & 0x8000u;
  bits &= 0x7FFFFFFFu;
  if (bits >= 0x47800000u) {  // |value| >= 65536, inf or NaN
    return static_cast<std::uint16_t>(sign | (bits > 0x7F800000u ? 0x7E00u : 0x7C00u));
  }
  if (bits < 0x38800000u) {  // below 2^-14: half subnormal or zero
    // Adding 0.5 lines the ten subnormal bits up at the bottom of the float
    // mantissa, and the FPU's own round-to-nearest-even rounds them.
    float aligned;
    std::memcpy(&aligned, &bits, sizeof aligned);
    aligned += 0.5f;
    std::uint32_t alignedBits;
    std::memcpy(&alignedBits, &aligned, sizeof alignedBits);
    return static_cast<std::uint16_t>(sign | (alignedBits - 0x3F000000u));
  }
  // Normal: rebias the exponent (-112 << 23) and round the 13 dropped bits
  // to nearest even. A carry out of the mantissa bumps the exponent, up to
  // infinity for values that round past 65504.
  bits += 0xC8000FFFu + ((bits >> 13) & 1u);
  return static_cast<std::uint16_t>(sign | (bits >> 13));
}

// Portable binary16 -> binary32 (exact).
inline float halfToFloatSoftware(std::uint16_t half) {
  std::uint32_t bits = static_cast<std::uint32_t>(half & 0x7FFFu) << 13;
  const std::uint32_t exponent = bits & 0x0F800000u;
  bits += 0x38000000u;  // rebias exponent: (127 - 15) << 23
  if (exponent == 0x0F800000u) {
    bits += 0x38000000u;  // inf/NaN keep an all-ones exponent
  } else if (exponent == 0) {
    // Zero/subnormal: add one to the exponent, then subtract 2^-14 so the FPU
    // renormalises.
    bits += 0x00800000u;
    float value;
    std::memcpy(&value, &bits, sizeof value);
    value -= 6.103515625e-05f;
    std::memcpy(&bits, &value, sizeof bits);
  }
  bits |= static_cast<std::uint32_t>(half & 0x8000u) << 16;
  float out;
  std::memcpy(&out, &bits, sizeof out);
  return out;
}

inline std::uint16_t floatToHalf(float value) {
#if RPDSPX86_DARK_REVERB_VCVTB
  // VCVTB writes the low half of the S register; STRH ignores the top half.
  float converted;
  __asm__("vcvtb.f16.f32 %0, %1" : "=t"(converted) : "t"(value));
  std::uint32_t bits;
  __asm__("vmov %0, %1" : "=r"(bits) : "t"(converted));
  return static_cast<std::uint16_t>(bits);
#else
  return floatToHalfSoftware(value);
#endif
}

inline float halfToFloat(std::uint16_t half) {
#if RPDSPX86_DARK_REVERB_VCVTB
  float out;
  __asm__("vmov %0, %1\n\tvcvtb.f32.f16 %0, %0" : "=t"(out) : "r"(static_cast<std::uint32_t>(half)));
  return out;
#else
  return halfToFloatSoftware(half);
#endif
}

// Line order in the shared buffer.
enum Line : int {
  kInL0, kInL1, kInL2, kInL3,          // left input diffusers
  kInR0, kInR1, kInR2, kInR3,          // right input diffusers
  kModAp0, kModAp1, kModAp2, kModAp3,  // modulated loop allpasses
  kAp0, kAp1, kAp2, kAp3,              // fixed loop allpasses
  kDel0, kDel1, kDel2, kDel3,          // stage delays (output taps)
  kNumLines
};


// Reference lengths at Capacity = 16384. The right input uses its own
// diffuser lengths so even dual-mono material excites a stereo field.
inline constexpr std::array<std::uint32_t, kNumLines> kNominalLengths = {
    107, 163, 263, 383,      // left input diffusion
    113, 191, 277, 419,      // right input diffusion
    617, 701, 787, 857,     // modulated allpasses
    1427, 1213, 1051, 1321, // fixed allpasses
    1747, 2017, 1637, 1889, // delays
};

constexpr bool isModulated(std::size_t line) { return line >= kModAp0 && line <= kModAp3; }

struct Layout {
  std::array<std::uint32_t, kNumLines> base{};
  std::array<std::uint32_t, kNumLines> length{};
  std::uint32_t end = 0;
};

constexpr Layout makeLayout(std::size_t capacity, float sampleRate) {
  const double rateScale = sampleRate / static_cast<double>(kReferenceRate);
  const double lengthScale = capacity / 16384.0 * rateScale;
  // Space for the positive modulation excursion and the interpolator's far tap.
  const auto guard = static_cast<std::uint32_t>(kMaxModSamples * rateScale) + 2u;
  Layout layout{};
  for (std::size_t i = 0; i < kNumLines; ++i) {
    // Odd lengths avoid introducing a common factor of two at 48/96 kHz.
    const auto length = static_cast<std::uint32_t>(kNominalLengths[i] * lengthScale) | 1u;
    layout.base[i] = layout.end;
    layout.length[i] = length;
    layout.end += length + 1u + (isModulated(i) ? guard : 0u);
  }
  return layout;
}

}  // namespace dark_reverb_detail

template <std::size_t Capacity = 16384, DarkReverbStorage Storage = dark_reverb_detail::kDefaultStorage>
class DarkReverb {
  static_assert((Capacity & (Capacity - 1)) == 0, "DarkReverb capacity must be a power of two.");
  static_assert(Capacity >= 4096 && Capacity <= (std::size_t{1} << 20),
                "DarkReverb capacity must be 4096..1048576.");

  using Sample = typename std::conditional<Storage == DarkReverbStorage::Half, std::uint16_t, float>::type;

  static RPDSPX86_DARK_REVERB_INLINE float load(Sample value) {
    if constexpr (Storage == DarkReverbStorage::Half) {
      return dark_reverb_detail::halfToFloat(value);
    } else {
      return value;
    }
  }

  static RPDSPX86_DARK_REVERB_INLINE Sample store(float value) {
    if constexpr (Storage == DarkReverbStorage::Half) {
      return dark_reverb_detail::floatToHalf(value);
    } else {
      return value;
    }
  }

  using Fdn8 = dark_reverb_detail::FeedbackDelayNetwork<8, Sample, load, store>;
  using Fdn12 = dark_reverb_detail::FeedbackDelayNetwork<12, Sample, load, store>;

 public:
  // Combined delay storage for all three voicings at 48 kHz.
  static constexpr std::size_t kBufferBytes = sizeof(Sample) *
      (dark_reverb_detail::makeLayout(Capacity, 48000.0f).end +
       Fdn8::storageSamples(Capacity, 48000.0f) + Fdn12::storageSamples(Capacity, 48000.0f));

  void prepare(float sampleRate) {
    const float rate = clamp(safeSampleRate(sampleRate), 1000.0f, 384000.0f);
    const auto layout = dark_reverb_detail::makeLayout(Capacity, rate);
    // If an allocation fails, bypass rather than render a partial layout.
    prepared_ = false;
    buffer_.resize(layout.end);
    fdn8_.prepare(Capacity, rate);
    fdn12_.prepare(Capacity, rate);
    layout_ = layout;
    sampleRate_ = rate;
    using namespace dark_reverb_detail;
    taps_ = {layout_.length[kDel2] * 61u / 100u, layout_.length[kDel1] * 37u / 100u,
             layout_.length[kDel0] * 53u / 100u, layout_.length[kDel3] * 29u / 100u};
    updateDecay();
    updateDamping();
    updateLowCut();
    updateModulation();
    updateDecayCrossovers();
    bands_.amountSmoothing = onePoleCoefficient(1.0f / (kTwoPi * 0.01f));
    coeffs_.dcTrap = onePoleCoefficient(1.0f);
    coeffs_.dcTrapGain = 1.0f - 0.5f * coeffs_.dcTrap;
    freezeFadeFrames_ = static_cast<std::uint32_t>(0.02f * sampleRate_);
    freezeFadeScale_ = 1.0f / static_cast<float>(freezeFadeFrames_);
    voiceFadeFrames_ = static_cast<std::uint32_t>(0.03f * sampleRate_);
    voiceFadeScale_ = 1.0f / static_cast<float>(voiceFadeFrames_);
    prepared_ = true;
    reset();
  }

  void reset() {
    std::fill(buffer_.begin(), buffer_.end(), Sample{});
    state_ = State{};
    state_.freezeFrame = frozen_ ? freezeFadeFrames_ : 0;
    for (std::size_t i = 0; i < ringShelves_.size(); ++i) ringShelves_[i] = {ringTrims_[i]};
    fdn8_.reset();
    fdn12_.reset();
    voiceWeights_ = {};
    voiceWeights_[voiceIndex()] = 1.0f;
    voiceFadeFrame_ = voiceFadeFrames_;
  }

  // Change the target voicing with a 30 ms wet-only crossfade. Call from the
  // audio owner; a GUI thread should hand off its choice to that thread.
  void setVoicing(DarkReverbVoicing voicing) {
    if (voicing != DarkReverbVoicing::Character && voicing != DarkReverbVoicing::Fdn8 &&
        voicing != DarkReverbVoicing::Fdn12) return;
    if (voicing == voicing_) return;
    voicing_ = voicing;
    voiceFadeStart_ = voiceWeights_;
    voiceFadeFrame_ = 0;
  }

  DarkReverbVoicing voicing() const { return voicing_; }

  // Base RT60 in seconds, 0.1..1000, before frequency-dependent losses.
  void setDecaySeconds(float seconds) {
    seconds = clamp(seconds, 0.1f, 1000.0f);
    if (seconds == decaySeconds_) return;
    decaySeconds_ = seconds;
    updateDecay();
  }

  // Ratios relative to base RT60, 0.1..1 per band. 1 adds no loss; 0.5
  // targets half the base time in that band before other damping losses.
  void setDecayRatios(float low, float high) {
    low = clamp(low, 0.1f, 1.0f);
    high = clamp(high, 0.1f, 1.0f);
    if (low == lowDecayRatio_ && high == highDecayRatio_) return;
    lowDecayRatio_ = low;
    highDecayRatio_ = high;
    updateDecay();
  }

  void setLowDecayRatio(float ratio) { setDecayRatios(ratio, highDecayRatio_); }
  void setHighDecayRatio(float ratio) { setDecayRatios(lowDecayRatio_, ratio); }
  float lowDecayRatio() const { return lowDecayRatio_; }
  float highDecayRatio() const { return highDecayRatio_; }

  // Shelf transitions: low 40..500 Hz (default 250), high 1000..12000 Hz
  // (default 4000). Effective frequencies are limited by the prepared rate.
  void setDecayCrossovers(float lowHz, float highHz) {
    lowDecayHz_ = clamp(lowHz, 40.0f, 500.0f);
    highDecayHz_ = clamp(highHz, 1000.0f, 12000.0f);
    updateDecayCrossovers();
  }

  // Cutoff of the feedback damping filter, 100 Hz up to 0.45 * sampleRate.
  // The ring passes four low-passes per trip; the FDNs blend in damping on
  // each line instead. Lower is darker in all modes.
  void setDampingHz(float hz) {
    dampingHz_ = hz;
    updateDamping();
  }

  // One-pole high-pass on the tank input, 10..1000 Hz. It keeps rumble out
  // of long decays without changing how long bass that got in rings.
  void setLowCutHz(float hz) {
    lowCutHz_ = hz;
    updateLowCut();
  }

  // 0..1: allpass feedback in the input diffusers and the ring. Low values
  // leave audible discrete echoes; high values give a smooth wash.
  void setDiffusion(float amount) {
    const float a = clamp01(amount);
    coeffs_.inDiffusionA = 0.45f + 0.30f * a;   // 0.45..0.75
    coeffs_.inDiffusionB = 0.40f + 0.25f * a;   // 0.40..0.65
    coeffs_.loopDiffusionA = 0.35f + 0.35f * a; // 0.35..0.70 (modulated)
    coeffs_.loopDiffusionB = 0.30f + 0.25f * a; // 0.30..0.55
  }

  // 0..1 of the +/-1.33 ms modulation reach, regardless of sample rate.
  // More depth smears the ring's modes; less keeps pitch steadier.
  void setModDepth(float amount) {
    modDepth_ = clamp01(amount);
    using namespace dark_reverb_detail;
    coeffs_.modDepth = modDepth_ * kMaxModSamples * (sampleRate_ / kReferenceRate);
  }

  // 0.01..5 Hz. The second LFO runs at 0.618x so the stages drift apart.
  void setModRateHz(float hz) {
    modRateHz_ = hz;
    updateModulation();
  }

  // Freeze fades the input out and moves loop gains/damping to unity over
  // 20 ms. The subsonic trap remains active to reject modulation buildup.
  void setFreeze(bool frozen) { frozen_ = frozen; }

  void setMix(float mix) { mix_ = clamp01(mix); }

  // 0 = mono wet, 1 = natural, 2 = exaggerated.
  void setWidth(float width) {
    width_ = clamp(width, 0.0f, 2.0f);
    updateOutput();
  }

  float decaySeconds() const { return decaySeconds_; }
  bool frozen() const { return frozen_; }

  RPDSPX86_HOT_FUNCTION std::array<float, 2> process(float left, float right) {
    if (!prepared_ || buffer_.empty()) return {left, right};
    return processFrame(left, right);
  }

  // Corresponding input/output buffers may alias for in-place processing.
  RPDSPX86_HOT_FUNCTION void process(const float* inLeft, const float* inRight, float* outLeft,
                                    float* outRight, std::size_t frames) {
    const bool prepared = prepared_ && !buffer_.empty();
    for (std::size_t i = 0; i < frames; ++i) {
      const float left = inLeft[i];
      const float right = inRight[i];
      const auto out = prepared ? processFrame(left, right) : std::array<float, 2>{left, right};
      outLeft[i] = out[0];
      outRight[i] = out[1];
    }
  }

 private:
  static constexpr float kOutputGain = 1.0f;
  static constexpr float kInputLimit = 4.0f;
  // Safety bound on the recirculating signal (+24 dBFS). A 1000 s decay fed
  // two minutes of -6 dBFS noise peaks near 8; this only stops a runaway.
  static constexpr float kRingLimit = 16.0f;

  struct State {
    float lowCutLeft = 0.0f, lowCutRight = 0.0f;
    std::uint32_t freezeFrame = 0;
    float damp0 = 0.0f, damp1 = 0.0f, damp2 = 0.0f, damp3 = 0.0f;
    float interp0 = 0.0f, interp1 = 0.0f, interp2 = 0.0f, interp3 = 0.0f;
    float dcTrap = 0.0f;
    double lfoASin = 0.0, lfoACos = 1.0, lfoBSin = 0.7071067811865476, lfoBCos = 0.7071067811865476;
    std::uint32_t pointer = 0;
  };

  struct Coeffs {
    float gain0 = 0.0f, gain1 = 0.0f, gain2 = 0.0f, gain3 = 0.0f;
    float damping = 1.0f;
    float lowCut = 0.0f;
    float dcTrap = 0.0f, dcTrapGain = 1.0f;

    float inDiffusionA = 0.69f, inDiffusionB = 0.60f;
    float loopDiffusionA = 0.63f, loopDiffusionB = 0.50f;
    float modDepth = 0.0f;
    double lfoA = 0.0, lfoB = 0.0;
    float mid = 0.5f * kOutputGain, side = 0.5f * kOutputGain;
  };

  RPDSPX86_DARK_REVERB_INLINE std::uint32_t wrap(std::uint32_t index) const {
    return index < layout_.end ? index : index - layout_.end;
  }

  // Sample written `age` tank samples ago on line L (age 0 = this sample).
  template <int L>
  RPDSPX86_DARK_REVERB_INLINE float tap(std::uint32_t pointer, std::uint32_t age) const {
    return load(buffer_[wrap(pointer + layout_.base[L] + age)]);
  }

  template <int L>
  RPDSPX86_DARK_REVERB_INLINE float tapEnd(std::uint32_t pointer) const {
    return tap<L>(pointer, layout_.length[L]);
  }

  template <int L>
  RPDSPX86_DARK_REVERB_INLINE void put(std::uint32_t pointer, float value) {
    buffer_[wrap(pointer + layout_.base[L])] = store(zapDenormal(value));
  }

  // Schroeder allpass: v = x + g * v[n-D], y = v[n-D] - g * v.
  template <int L>
  RPDSPX86_DARK_REVERB_INLINE float allpass(std::uint32_t pointer, float x, float g) {
    const float delayed = tapEnd<L>(pointer);
    const float v = x + g * delayed;
    put<L>(pointer, v);
    return delayed - g * v;
  }

  // Use a first-order Thiran interpolator rather than a low-pass fractional
  // read. For a fixed fractional delay it has unity magnitude, which matters
  // when interpolating the same signal repeatedly in a long tail.
  template <int L>
  RPDSPX86_DARK_REVERB_INLINE float modulatedAllpass(std::uint32_t pointer, float x, float offset,
                                                  float g, float& interp) {
    const auto delay = dark_reverb_detail::fractionalTap(layout_.length[L], offset);
    const float nearTap = tap<L>(pointer, delay.age);
    const float farTap = tap<L>(pointer, delay.age + 1u);
    const float delayed = delay.coefficient * (nearTap - interp) + farTap;
    interp = zapDenormal(delayed);
    const float v = x + g * delayed;
    put<L>(pointer, v);
    return delayed - g * v;
  }

  static RPDSPX86_DARK_REVERB_INLINE float highPass(float sample, float& memory, float coefficient) {
    const float x = clamp(sample, -kInputLimit, kInputLimit);
    memory = zapDenormal(memory + coefficient * (x - memory));
    return x - memory;
  }

  static RPDSPX86_DARK_REVERB_INLINE float damp(float input, float memory, float coefficient) {
    return zapDenormal(coefficient == 1.0f ? input : lerp(memory, input, coefficient));
  }

  RPDSPX86_DARK_REVERB_INLINE float advanceFreeze() {
    auto& frame = state_.freezeFrame;
    if (frozen_ && frame < freezeFadeFrames_) ++frame;
    if (!frozen_ && frame > 0) --frame;
    return frame == freezeFadeFrames_ ? 1.0f : frame * freezeFadeScale_;
  }

  RPDSPX86_DARK_REVERB_INLINE std::array<float, 2> tankStage(State& s, const Coeffs& c, float leftIn,
                                                          float rightIn, float freeze, float& xL, float& xR) {
    using namespace dark_reverb_detail;
    const std::uint32_t p = s.pointer;
    const float gate = 1.0f - freeze;
    const float damping = lerp(c.damping, 1.0f, freeze);

    xL = highPass(leftIn, s.lowCutLeft, c.lowCut);
    xR = highPass(rightIn, s.lowCutRight, c.lowCut);
    xL = allpass<kInL0>(p, xL, c.inDiffusionA);
    xL = allpass<kInL1>(p, xL, c.inDiffusionA);
    xL = allpass<kInL2>(p, xL, c.inDiffusionB);
    xL = allpass<kInL3>(p, xL, c.inDiffusionB);
    xR = allpass<kInR0>(p, xR, c.inDiffusionA);
    xR = allpass<kInR1>(p, xR, c.inDiffusionA);
    xR = allpass<kInR2>(p, xR, c.inDiffusionB);
    xR = allpass<kInR3>(p, xR, c.inDiffusionB);

    // Magic-circle quadrature LFOs (Minsky rotation): amplitude stays
    // bounded without renormalisation.
    s.lfoASin += c.lfoA * s.lfoACos;
    s.lfoACos -= c.lfoA * s.lfoASin;
    s.lfoBSin += c.lfoB * s.lfoBCos;
    s.lfoBCos -= c.lfoB * s.lfoBSin;

    // Stage 0 (left injection; right enters at stage 2). Every trip around the ring
    // passes this point.
    float v = lerp(c.gain0, 1.0f, freeze) * tapEnd<kDel3>(p) + gate * xL;
    // 1 Hz subsonic trap. Delay modulation parametrically pumps pairs of
    // ring modes whose frequencies sum to the LFO rate, i.e. modes below
    // 5 Hz. The normalized one-pole high-pass is unity at Nyquist and never
    // boosts the rest of the spectrum.
    const float dc = v - s.dcTrap;
    s.dcTrap = zapDenormal(s.dcTrap + c.dcTrap * dc);
    // The clamp bounds the whole tank; normal use never reaches it.
    v = clamp(dc * c.dcTrapGain, -kRingLimit, kRingLimit);
    v = modulatedAllpass<kModAp0>(p, v, c.modDepth * static_cast<float>(s.lfoASin), c.loopDiffusionA, s.interp0);
    v = allpass<kAp0>(p, v, -c.loopDiffusionB);
    s.damp0 = damp(v, s.damp0, damping);
    const float out0 = ringShelves_[0].process(s.damp0, bands_, ringTrims_[0], gate);
    put<kDel0>(p, out0);

    // Stage 1.
    v = lerp(c.gain1, 1.0f, freeze) * tapEnd<kDel0>(p);
    v = modulatedAllpass<kModAp1>(p, v, c.modDepth * static_cast<float>(s.lfoBSin), c.loopDiffusionA, s.interp1);
    v = allpass<kAp1>(p, v, -c.loopDiffusionB);
    s.damp1 = damp(v, s.damp1, damping);
    put<kDel1>(p, ringShelves_[1].process(s.damp1, bands_, ringTrims_[1], gate));

    // Stage 2.
    v = lerp(c.gain2, 1.0f, freeze) * tapEnd<kDel1>(p) + gate * xR;
    v = modulatedAllpass<kModAp2>(p, v, c.modDepth * static_cast<float>(s.lfoACos), c.loopDiffusionA, s.interp2);
    v = allpass<kAp2>(p, v, -c.loopDiffusionB);
    s.damp2 = damp(v, s.damp2, damping);
    const float out2 = ringShelves_[2].process(s.damp2, bands_, ringTrims_[2], gate);
    put<kDel2>(p, out2);

    // Stage 3.
    v = lerp(c.gain3, 1.0f, freeze) * tapEnd<kDel2>(p);
    v = modulatedAllpass<kModAp3>(p, v, c.modDepth * static_cast<float>(s.lfoBCos), c.loopDiffusionA, s.interp3);
    v = allpass<kAp3>(p, v, -c.loopDiffusionB);
    s.damp3 = damp(v, s.damp3, damping);
    put<kDel3>(p, ringShelves_[3].process(s.damp3, bands_, ringTrims_[3], gate));

    // Stereo taps: each side hears its own injection stage directly plus two
    // taps from other stages.
    const float left = out0 + tap<kDel2>(p, taps_[0]) - tap<kDel1>(p, taps_[1]);
    const float right = out2 + tap<kDel0>(p, taps_[2]) - tap<kDel3>(p, taps_[3]);
    s.pointer = p == 0 ? layout_.end - 1u : p - 1u;
    return {left, right};
  }

  std::size_t voiceIndex() const { return static_cast<std::size_t>(voicing_); }

  RPDSPX86_DARK_REVERB_INLINE std::array<float, 2> crossfade(
      const std::array<std::array<float, 2>, 3>& wet) {
    const auto target = voiceIndex();
    if (voiceFadeFrame_ == voiceFadeFrames_) return wet[target];
    if (++voiceFadeFrame_ == voiceFadeFrames_) {
      voiceWeights_ = {};
      voiceWeights_[target] = 1.0f;
      return wet[target];
    }
    const float t = voiceFadeFrame_ * voiceFadeScale_;
    std::array<float, 2> out{};
    for (std::size_t i = 0; i < wet.size(); ++i) {
      const float w = lerp(voiceFadeStart_[i], i == target ? 1.0f : 0.0f, t);
      voiceWeights_[i] = w;
      out[0] += w * wet[i][0];
      out[1] += w * wet[i][1];
    }
    return out;
  }

  RPDSPX86_DARK_REVERB_INLINE std::array<float, 2> processFrame(float left, float right) {
    const float freeze = advanceFreeze();
    float xL, xR;
    const auto character = tankStage(state_, coeffs_, left, right, freeze, xL, xR);
    const float aSin = static_cast<float>(state_.lfoASin), aCos = static_cast<float>(state_.lfoACos);
    const float bSin = static_cast<float>(state_.lfoBSin), bCos = static_cast<float>(state_.lfoBCos);
    const std::array<float, 4> lfoA{aSin, aCos, -aSin, -aCos};
    const std::array<float, 4> lfoB{bSin, bCos, -bSin, -bCos};
    const auto renderFdn = [&](auto& fdn) {
      return fdn.process(xL, xR, lfoA, lfoB, dark_reverb_detail::kFdnModScale * coeffs_.modDepth, coeffs_.damping,
                         coeffs_.dcTrap, coeffs_.dcTrapGain, bands_, 1.0f - freeze);
    };
    // Keep inactive tanks warm, so a switch can blend tails even during freeze.
    const auto wet = crossfade({character, renderFdn(fdn8_), renderFdn(fdn12_)});
    const float mid = (wet[0] + wet[1]) * coeffs_.mid;
    const float side = (wet[0] - wet[1]) * coeffs_.side;
    const float wetLeft = mid + side, wetRight = mid - side;
    if (mix_ == 0.0f) return {left, right};
    if (mix_ == 1.0f) return {wetLeft, wetRight};
    return {lerp(left, wetLeft, mix_), lerp(right, wetRight, mix_)};
  }

  float onePoleCoefficient(float hz) const {
    return -std::expm1(-kTwoPi * hz / sampleRate_);
  }

  void updateDecay() {
    using namespace dark_reverb_detail;
    // Per-stage gain from the stage's mean transit time (an allpass delays
    // by its length on average), so the whole ring meets the requested T60.
    const auto gainFor = [this](std::size_t stage) {
      const float samples = static_cast<float>(layout_.length[kModAp0 + stage] +
                                               layout_.length[kAp0 + stage] +
                                               layout_.length[kDel0 + stage]);
      ringTrims_[stage] = bandTrim(samples / sampleRate_, decaySeconds_, lowDecayRatio_, highDecayRatio_);
      // Keep the Character gain calculation unchanged for existing patches.
      return std::exp(-6.90775528f * samples / (sampleRate_ * decaySeconds_));
    };
    coeffs_.gain0 = gainFor(0);
    coeffs_.gain1 = gainFor(1);
    coeffs_.gain2 = gainFor(2);
    coeffs_.gain3 = gainFor(3);
    fdn8_.setDecay(decaySeconds_, lowDecayRatio_, highDecayRatio_);
    fdn12_.setDecay(decaySeconds_, lowDecayRatio_, highDecayRatio_);
  }

  void updateDecayCrossovers() {
    const auto pole = [this](float hz, float maxFraction) {
      const float g = std::tan(kPi * std::min(hz / sampleRate_, maxFraction));
      return g / (1.0f + g);
    };
    bands_.lowPole = pole(lowDecayHz_, 0.2f);
    bands_.highPole = pole(highDecayHz_, 0.45f);
  }

  void updateDamping() {
    const float hz = clamp(dampingHz_, 100.0f, 0.45f * sampleRate_);
    // Match the digital one-pole's -3 dB point even near Nyquist.
    const float s = std::sin(kPi * hz / sampleRate_);
    coeffs_.damping = 2.0f * s / (std::sqrt(1.0f + s * s) + s);
  }

  void updateLowCut() {
    coeffs_.lowCut = onePoleCoefficient(clamp(lowCutHz_, 10.0f, 1000.0f));
  }

  void updateModulation() {
    setModDepth(modDepth_);
    const double hz = clamp(modRateHz_, 0.01f, 5.0f);
    // Minsky rotation step for an exact frequency: 2 sin(pi f / fs).
    coeffs_.lfoA = 2.0 * std::sin(kPi * hz / sampleRate_);
    coeffs_.lfoB = 2.0 * std::sin(kPi * hz * 0.618034 / sampleRate_);
  }

  void updateOutput() {
    coeffs_.mid = 0.5f * kOutputGain;
    coeffs_.side = 0.5f * kOutputGain * width_;
  }

  float sampleRate_ = kDefaultSampleRate;

  float decaySeconds_ = 20.0f;
  float lowDecayRatio_ = 1.0f, highDecayRatio_ = 1.0f;
  float lowDecayHz_ = 250.0f, highDecayHz_ = 4000.0f;
  float dampingHz_ = 3000.0f;
  float lowCutHz_ = 40.0f;
  float modDepth_ = 0.5f;
  float modRateHz_ = 0.5f;
  float width_ = 1.0f;
  float mix_ = 0.35f;
  bool frozen_ = false;
  bool prepared_ = false;
  DarkReverbVoicing voicing_ = DarkReverbVoicing::Character;
  std::array<float, 3> voiceWeights_{1.0f, 0.0f, 0.0f}, voiceFadeStart_{};
  std::uint32_t voiceFadeFrames_ = 1, voiceFadeFrame_ = 1;
  float voiceFadeScale_ = 1.0f;

  std::uint32_t freezeFadeFrames_ = 1;
  float freezeFadeScale_ = 1.0f;
  State state_{};
  Coeffs coeffs_{};
  dark_reverb_detail::Layout layout_{};
  std::array<std::uint32_t, 4> taps_{};
  std::vector<Sample> buffer_;
  dark_reverb_detail::DecayBands bands_{};
  std::array<dark_reverb_detail::BandTrim, 4> ringTrims_{};
  std::array<dark_reverb_detail::DecayShelf, 4> ringShelves_{};
  Fdn8 fdn8_;
  Fdn12 fdn12_;
};

}  // namespace rpdspx86

#undef RPDSPX86_DARK_REVERB_INLINE
#undef RPDSPX86_DARK_REVERB_VCVTB
