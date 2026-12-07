// Host-only program. The Arduino build compiles every .cpp below the sketch's
// src/, which includes a checked-out src/rpdspx86/tests, so the file is empty there.
#ifndef ARDUINO

// Time block rendering and modulation-depth updates on the host CPU.
#include <rpdspx86/dark_reverb.h>
#include <array>
#include <chrono>
#include <cstdio>
#include <memory>

#if defined(_MSC_VER)
#define RPDSPX86_BENCHMARK_NOINLINE __declspec(noinline)
#elif defined(__GNUC__)
#define RPDSPX86_BENCHMARK_NOINLINE __attribute__((noinline))
#else
#define RPDSPX86_BENCHMARK_NOINLINE
#endif

using Clock = std::chrono::steady_clock;
volatile float sink = 0.0f;

template <class Reverb>
RPDSPX86_BENCHMARK_NOINLINE void setDepth(Reverb& reverb, float depth) {
  reverb.setModDepth(depth);
}

template <class Reverb>
RPDSPX86_BENCHMARK_NOINLINE void render(Reverb& reverb, const float* left, const float* right,
                                     float* outLeft, float* outRight) {
  reverb.process(left, right, outLeft, outRight, 256);
}

template <rpdspx86::DarkReverbStorage Storage>
void benchmark(const char* label) {
  using Reverb = rpdspx86::DarkReverb<16384, Storage>;
  auto reverb = std::make_unique<Reverb>();
  reverb->prepare(48000.0f);
  std::array<float, 256> left{}, right{}, outLeft{}, outRight{};
  rpdspx86::XorShift32 noise;
  for (unsigned i = 0; i < 256; ++i) {
    left[i] = noise.nextBipolar() * 0.1f;
    right[i] = noise.nextBipolar() * 0.1f;
  }
  constexpr unsigned blocks = 6000;
  for (unsigned i = 0; i < 100; ++i)
    render(*reverb, left.data(), right.data(), outLeft.data(), outRight.data());
  const auto start = Clock::now();
  for (unsigned i = 0; i < blocks; ++i)
    render(*reverb, left.data(), right.data(), outLeft.data(), outRight.data());
  const auto end = Clock::now();
  sink = outLeft[17] + outRight[49];
  constexpr unsigned updates = 1000000;
  const auto controlStart = Clock::now();
  for (unsigned i = 0; i < updates; ++i)
    setDepth(*reverb, static_cast<float>(i & 255) * (1.0f / 255.0f));
  const auto controlEnd = Clock::now();
  render(*reverb, left.data(), right.data(), outLeft.data(), outRight.data());
  sink = outLeft[17] + outRight[49];
  std::printf("%s: %.2f ns/frame, %.2f ns/depth update\n", label,
      std::chrono::duration<double, std::nano>(end - start).count() / (blocks * 256.0),
      std::chrono::duration<double, std::nano>(controlEnd - controlStart).count() / updates);
}

int main() {
  benchmark<rpdspx86::DarkReverbStorage::Half>("Half");
  benchmark<rpdspx86::DarkReverbStorage::Float>("Float");
}

#undef RPDSPX86_BENCHMARK_NOINLINE

#endif  // !ARDUINO
