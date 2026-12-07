#ifndef ARDUINO

#ifdef _WIN32
#include <windows.h>
#endif
#include <rpdspx86.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool condition, const char* message) {
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", message);
    std::exit(1);
  }
}

template <std::size_t WindowSize, std::size_t MaxTau>
void checkPitchAcrossRingWraps(float frequency) {
  constexpr float sampleRate = 48000.0f;
  rpdspx86::YinPitchDetector<WindowSize, MaxTau> detector;
  detector.prepare(sampleRate);
  detector.setFreqRange(100.0f, 12000.0f);
  // An interval coprime to each window size exercises every ring offset.
  constexpr std::size_t interval = 127;
  detector.setUpdateIntervalSamples(interval);

  float phase = 0.0f;
  for (std::size_t i = 0; i < WindowSize * (interval + 1); ++i) {
    detector.process(rpdspx86::sinNormalizedPhase(phase));
    phase = rpdspx86::wrap01(phase + frequency / sampleRate);
    if (i + 1 >= WindowSize && (i + 1) % interval == 0) {
      check(detector.hasPitch(), "periodic signal produces a pitch at every ring offset");
      check(std::fabs(detector.frequencyHz() - frequency) < 0.001f * frequency,
            "pitch stays within 0.1% across ring wraps");
      check(detector.confidence() > 0.99f, "periodic signal retains high confidence");
    }
  }

  detector.reset();
  for (std::size_t i = 0; i < WindowSize + interval; ++i) {
    detector.process(0.0f);
  }
  check(!detector.hasPitch() && detector.frequencyHz() == 0.0f, "silence after reset has no pitch");
}

}  // namespace

int main() {
  checkPitchAcrossRingWraps<1024, 512>(220.0f);
  checkPitchAcrossRingWraps<257, 129>(1123.0f);
  std::puts("pitch detector: ok");
}

#endif  // !ARDUINO
