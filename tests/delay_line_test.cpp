// Host-only program. The Arduino build compiles every .cpp below the sketch's
// src/, which includes a checked-out src/rpdspx86/tests, so the file is empty there.
#ifndef ARDUINO

#include <rpdspx86/delay_line.h>
#include <rpdspx86/bbd_delay.h>
#include <rpdspx86/effects.h>
#include <rpdspx86/interpolation.h>
#include <rpdspx86/tape_delay.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <vector>

namespace {

void check(bool ok, const char* message) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", message);
    std::exit(1);
  }
}

std::uint32_t bits(float value) {
  std::uint32_t result;
  std::memcpy(&result, &value, sizeof result);
  return result;
}

std::uint64_t hash = 14695981039346656037ull;
// Binary trace of every cubic read, in the same shape the dark reverb test
// writes: native-endian float32 samples.
std::ofstream trace;

void digest(float value) {
  hash ^= bits(value);
  hash *= 1099511628211ull;
  if (trace.is_open()) {
    trace.write(reinterpret_cast<const char*>(&value), sizeof value);
    check(static_cast<bool>(trace), "write trace");
  }
}

constexpr size_t kCapacity = 16;
using Line = rpdspx86::DelayLine<kCapacity>;

// The four samples DelayLine::readCubic() interpolates, plus the fraction it
// interpolates at. The ages are the documented tap selection: the delay is
// clamped to [0, Capacity - 1], the lower neighbour clamps to age 0 and the
// upper neighbours to age Capacity - 1.
struct Taps {
  float frac;
  float ym1;
  float y0;
  float y1;
  float y2;
};

Taps tapsFor(const Line& line, float delaySamples) {
  float clamped = delaySamples;
  if (clamped < 0.0f) clamped = 0.0f;
  const float maxDelay = static_cast<float>(kCapacity - 1);
  if (clamped > maxDelay) clamped = maxDelay;
  const auto whole = static_cast<size_t>(clamped);
  const size_t lower = whole > 0 ? whole - 1 : 0;
  const size_t upper = whole < kCapacity - 1 ? whole + 1 : kCapacity - 1;
  const size_t upper2 = upper < kCapacity - 1 ? upper + 1 : kCapacity - 1;
  return Taps{clamped - static_cast<float>(whole), line.read(lower), line.read(whole),
              line.read(upper), line.read(upper2)};
}

// Double-precision evaluation of the same third-order Lagrange polynomial,
// used as the reference the float result is compared against.
double lagrangeAt(double frac, double ym1, double y0, double y1, double y2) {
  const double c0 = (-frac * (frac - 1.0) * (frac - 2.0)) * (1.0 / 6.0);
  const double c1 = ((frac + 1.0) * (frac - 1.0) * (frac - 2.0)) * 0.5;
  const double c2 = (-(frac + 1.0) * frac * (frac - 2.0)) * 0.5;
  const double c3 = ((frac + 1.0) * frac * (frac - 1.0)) * (1.0 / 6.0);
  return ym1 * c0 + y0 * c1 + y1 * c2 + y2 * c3;
}

// The same four weights in double precision, one weight at a time. A delay
// line holding a single non-zero sample must return exactly the weight of the
// tap that sample sits on.
double weight(int tap, double frac) {
  switch (tap) {
    case 0: return (-frac * (frac - 1.0) * (frac - 2.0)) * (1.0 / 6.0);
    case 1: return ((frac + 1.0) * (frac - 1.0) * (frac - 2.0)) * 0.5;
    case 2: return (-(frac + 1.0) * frac * (frac - 2.0)) * 0.5;
    default: return ((frac + 1.0) * frac * (frac - 1.0)) * (1.0 / 6.0);
  }
}

// Age a (0 = most recently pushed sample) holds a^3 + 1. A cubic in age is
// reproduced exactly by third-order interpolation wherever the four taps are
// distinct and unclamped.
float cubicContent(int age) { return static_cast<float>(age * age * age + 1); }

Line makeCubicLine() {
  Line line;
  for (int age = static_cast<int>(kCapacity) - 1; age >= 0; --age) {
    line.push(cubicContent(age));
  }
  return line;
}

// A single non-zero sample at a known age; every other sample is zero.
Line makeImpulseLine(size_t age) {
  Line line;
  line.push(1.0f);
  for (size_t i = 0; i < age; ++i) line.push(0.0f);
  return line;
}

// The ring is filled completely and then advanced twice, so the write index
// sits at 2 and the older samples wrap across the end of the buffer.
Line makeWrapLine() {
  Line line;
  for (int i = 0; i < static_cast<int>(kCapacity); ++i) {
    line.push(static_cast<float>(i + 1));
  }
  line.push(100.0f);
  line.push(200.0f);
  return line;
}

// The helper and the DelayLine caller must return the same number.
void checkHelperMatchesCaller(const Line& line, float delaySamples) {
  const Taps taps = tapsFor(line, delaySamples);
  const float viaHelper =
      rpdspx86::cubicLagrangeInterpolate(taps.frac, taps.ym1, taps.y0, taps.y1, taps.y2);
  const float viaCaller = line.readCubic(delaySamples);
#ifdef __FAST_MATH__
  check(std::fabs(viaHelper - viaCaller) <= 1e-6f * (1.0f + std::fabs(viaCaller)),
        "helper and caller agree");
#else
  check(bits(viaHelper) == bits(viaCaller), "helper and caller agree bit-for-bit");
#endif
}

// Integer delays return the tapped sample itself: the Lagrange weights are
// exactly 0, 1, 0, 0 there.
void integerPositions() {
  const Line line = makeCubicLine();
  for (size_t delay = 0; delay < kCapacity; ++delay) {
    const float value = line.readCubic(static_cast<float>(delay));
    check(bits(value) == bits(line.read(delay)), "integer delay returns the tapped sample");
    checkHelperMatchesCaller(line, static_cast<float>(delay));
  }
}

// Fractional delays of a cubic signal reproduce that cubic.
void fractionalPositions() {
  const Line line = makeCubicLine();
  for (int whole = 1; whole <= 13; ++whole) {
    for (float frac : {0.125f, 0.25f, 0.5f, 0.75f, 0.875f}) {
      const float delay = static_cast<float>(whole) + frac;
      const double expected = lagrangeAt(frac, cubicContent(whole - 1), cubicContent(whole),
                                         cubicContent(whole + 1), cubicContent(whole + 2));
      const float value = line.readCubic(delay);
      check(std::fabs(value - expected) <= 1e-4 * (1.0 + std::fabs(expected)),
            "fractional delay reproduces the cubic");
      checkHelperMatchesCaller(line, delay);
    }
  }
}

// A single non-zero sample picks out exactly one Lagrange weight.
void impulseWeights() {
  struct Case {
    size_t age;
    float whole;
    int tap;
  };
  const Case cases[] = {{5, 5.0f, 1}, {5, 6.0f, 0}, {7, 6.0f, 2}, {9, 7.0f, 3}};
  for (const Case& c : cases) {
    const Line line = makeImpulseLine(c.age);
    for (float frac : {0.25f, 0.5f, 0.75f}) {
      const float value = line.readCubic(c.whole + frac);
      const double expected = weight(c.tap, frac);
      check(std::fabs(value - expected) <= 1e-6, "impulse returns its Lagrange weight");
      checkHelperMatchesCaller(line, c.whole + frac);
    }
  }
}

// Delays outside the ring clamp to the endpoints.
void clampedEndpoints() {
  const Line line = makeCubicLine();
  check(bits(line.readCubic(-3.5f)) == bits(line.readCubic(0.0f)),
        "negative delay clamps to zero");
  check(bits(line.readCubic(-0.25f)) == bits(line.readCubic(0.0f)),
        "negative delay clamps to zero");
  check(bits(line.readCubic(1.0e6f)) == bits(line.readCubic(15.0f)),
        "delay beyond capacity clamps to the last sample");
  check(bits(line.readCubic(15.75f)) == bits(line.readCubic(15.0f)),
        "fractional delay beyond capacity clamps to the last sample");
  check(bits(line.readCubic(15.0f)) == bits(line.read(15)),
        "clamped top delay returns the oldest sample");
  checkHelperMatchesCaller(line, -3.5f);
  checkHelperMatchesCaller(line, 1.0e6f);
}

// Taps that wrap across the write index read the samples the ring holds.
void wrapAdjacentTaps() {
  const Line line = makeWrapLine();
  check(bits(line.read(0)) == bits(200.0f), "newest sample");
  check(bits(line.read(1)) == bits(100.0f), "second newest sample");
  check(bits(line.read(2)) == bits(16.0f), "oldest wrapped sample");
  check(bits(line.read(15)) == bits(3.0f), "oldest sample in the ring");

  // Delay 2 interpolates the taps at ages 1, 2, 3 and 4, which cross the wrap.
  for (float frac : {0.0f, 0.25f, 0.5f, 0.75f}) {
    const double expected = lagrangeAt(frac, 100.0, 16.0, 15.0, 14.0);
    const float value = line.readCubic(2.0f + frac);
    check(std::fabs(value - expected) <= 1e-4 * (1.0 + std::fabs(expected)),
          "wrap-adjacent taps interpolate the wrapped samples");
    checkHelperMatchesCaller(line, 2.0f + frac);
  }
}

// The reader itself: exact taps, linear interpolation, clamping and reset.
void readerCoverage() {
  Line line = makeCubicLine();
  for (size_t age = 0; age < kCapacity; ++age) {
    check(bits(line.read(age)) == bits(cubicContent(static_cast<int>(age))),
          "read returns the sample of that age");
  }
  check(bits(line.readLinear(0.0f)) == bits(line.read(0)), "linear read at an integer position");
  check(bits(line.readLinear(4.0f)) == bits(line.read(4)), "linear read at an integer position");
  check(bits(line.readLinear(-1.0f)) == bits(line.readLinear(0.0f)),
        "linear read clamps a negative delay");
  check(bits(line.readLinear(20.0f)) == bits(line.read(15)),
        "linear read clamps a delay beyond capacity");
  const float half = line.readLinear(4.5f);
  const double expectedHalf = 0.5 * (static_cast<double>(line.read(4)) + line.read(5));
  check(std::fabs(half - expectedHalf) <= 1e-4 * (1.0 + std::fabs(expectedHalf)),
        "linear read halfway between two samples");
  line.reset();
  check(bits(line.read(0)) == bits(0.0f), "reset clears the ring");
  check(bits(line.readCubic(0.0f)) == bits(0.0f), "reset clears the ring");
}

void longDelayCoverage() {
  constexpr size_t kDelaySamples = 1440000;
  constexpr float kImpulse = 0x1.000002p-1f;
  static_assert(rpdspx86::delayCapacityForSeconds(30.0, 48000.0) == 1440002);
  static_assert(rpdspx86::delayCapacityForSeconds(30.0, 96000.0) == 2880002);
  static_assert(rpdspx86::delayCapacityForSeconds(30.0, 192000.0) == 5760002);
  static_assert(rpdspx86::delayCapacityForSeconds(0.3125, 8.0) == 5);
  static_assert(rpdspx86::delayCapacityForSeconds(400.0, 48000.0) == 0);

  const auto capacity = rpdspx86::delayCapacityForSeconds(30.0, 48000.0);
  rpdspx86::LongDelay delay(capacity);
  delay.prepare(48000.0f);
  delay.setDelayMilliseconds(30000.0);
  delay.setMix(1.0f);
  check(bits(delay.process(kImpulse)) == 0, "long delay has no immediate output");
  for (size_t i = 1; i < kDelaySamples; ++i) {
    check(bits(delay.process(0.0f)) == 0, "long delay has no early output");
  }
  check(bits(delay.process(0.0f)) == bits(kImpulse), "30-second delay keeps binary32 precision");
  delay.reset();
  check(bits(delay.process(0.0f)) == 0, "long delay reset clears the ring");

  rpdspx86::LongDelayLine line(capacity);
  line.push(kImpulse);
  for (size_t i = 0; i < kDelaySamples; ++i) line.push(0.0f);
  check(bits(line.read(kDelaySamples)) == bits(kImpulse), "long delay line keeps binary32 precision");
  const double fractionalDelay = kDelaySamples - 0.03125;
  check(line.readLinear(fractionalDelay) < kImpulse && line.readLinear(fractionalDelay) > 0.0f,
        "long delay retains fractional tap position");
}

void longTapeCoverage() {
  constexpr int kDelaySamples = 1440000;
  constexpr float kImpulse = 0x1.000002p-1f;
  rpdspx86::LongTapeDelay delay(rpdspx86::delayCapacityForSeconds(30.0, 48000.0));
  delay.prepare(48000.0f);
  delay.setDelayMilliseconds(30000.0f);
  check(bits(delay.process(kImpulse)) == 0, "long tape delay has no immediate output");
  for (int i = 1; i < kDelaySamples; ++i) {
    check(bits(delay.process(0.0f)) == 0, "long tape delay has no early output");
  }
  check(bits(delay.process(0.0f)) == bits(kImpulse), "30-second tape delay keeps binary32 precision");

  const int capacity = kDelaySamples + 2;
  std::vector<float> samples(capacity);
  samples[kDelaySamples - 1] = 1.0f;
  float state[4] = {0.0f, 0.0f, kDelaySamples, 0.0f};
  const float value = rpdspx86::delay_tape(0.0f, samples.data(), capacity,
                                        1.03125f, 0.0f, 0.0f, state);
  check(bits(value) == bits(0.96875f), "tape keeps fractional taps at a large write index");

#if !defined(__FAST_MATH__) && !defined(_M_FP_FAST)
  float invalidDelayState[4] = {0.0f, 0.0f, kDelaySamples, 0.0f};
  const float invalidDelay = rpdspx86::delay_tape(0.0f, samples.data(), capacity,
      std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f, invalidDelayState);
  check(bits(invalidDelay) == bits(1.0f), "tape clamps a NaN delay to its one-sample minimum");
#endif
}

void longBbdCoverage() {
  constexpr int kLongCapacity = 1440002;
  {
    std::vector<float> samples(kLongCapacity);
    samples[1048578] = 1.0f;
    rpdspx86::BbdDelayState state;
    state.writePosition = 1048576.0;
    const float value = rpdspx86::delay_bbd_precise(0.0f, samples.data(), kLongCapacity, 0.05f, 0.0f, state);
    check(std::fabs(value - 0.05f) < 1e-7f, "BBD advances its slow clock at a large write index");
  }

  rpdspx86::LongBbdDelay delay(kLongCapacity);
  delay.prepare(48000.0f);
  delay.setClock(1.0f);
  constexpr float kImpulse = 0x1.000002p-1f;
  check(bits(delay.process(kImpulse)) == 0, "BBD has no immediate output");
  for (int i = 1; i < kLongCapacity - 2; ++i) {
    check(bits(delay.process(0.0f)) == 0, "BBD has no early output");
  }
  // The phase is two stages short of wrapping. At this ring size a single
  // float phase would round every 0.05 step away and never read the impulse.
  delay.setClock(0.05f);
  float peak = 0.0f;
  for (int i = 0; i < 40; ++i) peak = std::max(peak, delay.process(0.0f));
  check(std::fabs(peak - kImpulse * 0.8f) < 1e-7f, "long BBD clocks out the impulse");

  rpdspx86::LongBbdDelay shortDelay(8);
  shortDelay.prepare(48000.0f);
  shortDelay.process(kImpulse);
  for (int i = 1; i < 7; ++i) shortDelay.process(0.0f);
  check(bits(shortDelay.process(0.0f)) == bits(kImpulse * 0.8f), "BBD keeps binary32 signal samples");
}

// The helper is a partition of unity: constant samples stay constant.
void partitionOfUnity() {
  for (float frac : {0.0f, 0.125f, 0.5f, 0.75f, 1.0f}) {
    const float value = rpdspx86::cubicLagrangeInterpolate(frac, 1.0f, 1.0f, 1.0f, 1.0f);
    check(std::fabs(value - 1.0f) <= 1e-6f, "helper keeps constant samples constant");
  }
}

// Deterministic sweep written to the optional trace file.
void sweep(const Line& line) {
  for (float delay : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f, 1.5f, 2.25f, 2.5f, 3.125f, 3.75f,
                      4.5f, 5.0f, 6.5f, 7.25f, 9.5f, 12.75f, 14.5f, 15.0f, -1.0f, -0.5f,
                      16.0f, 100.0f}) {
    const float value = line.readCubic(delay);
    check(std::isfinite(value), "cubic read stays finite");
    digest(value);
    checkHelperMatchesCaller(line, delay);
  }
  for (int i = 0; i < 256; ++i) {
    const float delay = std::fmod(static_cast<float>(i) * 0.7919f, 16.0f);
    const float value = line.readCubic(delay);
    check(std::isfinite(value), "cubic read stays finite");
    digest(value);
    checkHelperMatchesCaller(line, delay);
  }
}

} // namespace

int main(int argc, char** argv) {
  check(argc <= 2, "usage: delay_line_test [output-f32-trace]");
  if (argc == 2) {
    trace.open(argv[1], std::ios::binary);
    check(trace.is_open(), "open trace");
  }

  integerPositions();
  fractionalPositions();
  impulseWeights();
  clampedEndpoints();
  wrapAdjacentTaps();
  readerCoverage();
  longDelayCoverage();
  longTapeCoverage();
  longBbdCoverage();
  partitionOfUnity();

  const Line cubic = makeCubicLine();
  const Line wrap = makeWrapLine();
  sweep(cubic);
  sweep(wrap);

  std::printf("PASS delay line; deterministic output hash %016llx\n",
              static_cast<unsigned long long>(hash));
  if (trace.is_open()) {
    trace.close();
    check(!trace.fail(), "close trace");
  }
  return 0;
}

#endif  // !ARDUINO
