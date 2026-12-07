// Host-only program. The Arduino build compiles every .cpp below the sketch's
// src/, which includes a checked-out src/rpdspx86/tests, so the file is empty there.
#ifndef ARDUINO

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include <rpdspx86/dark_reverb.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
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
std::FILE* trace = nullptr;
void digest(float value) {
  hash ^= bits(value);
  hash *= 1099511628211ull;
  if (trace) check(std::fwrite(&value, sizeof value, 1, trace) == 1, "write trace");
}

// Run separately with normal IEEE flags and -ffast-math. The latter permits
// reassociation, so scalar/block equality uses a small numerical tolerance.
void equivalent(float a, float b) {
#ifdef __FAST_MATH__
  check(std::fabs(a - b) <= 2.0e-4f * (1.0f + std::fabs(a)), "scalar/block agreement");
#else
  check(bits(a) == bits(b), "bit-identical scalar/block output");
#endif
}

template <class Reverb>
void controls(Reverb& reverb, unsigned step) {
  // Includes repeated targets, endpoints, clamping, freeze transitions and
  // simultaneous depth/rate changes. All setters run on the audio owner.
  static constexpr float decay[] = {20.0f, 0.1f, 60.0f, 1000.0f, -1.0f};
  static constexpr float damping[] = {3000.0f, 100.0f, 100000.0f};
  static constexpr float rates[] = {0.5f, 0.01f, 5.0f};
  reverb.setDecaySeconds(decay[(step / 3) % 5]);
  reverb.setDampingHz(damping[(step / 5) % 3]);
  reverb.setLowCutHz((step / 7) % 2 ? 40.0f : 1000.0f);
  reverb.setModDepth(static_cast<float>((step / 4) % 5) * 0.25f);
  reverb.setModRateHz(rates[(step / 9) % 3]);
  reverb.setFreeze((step / 11) % 3 == 1);
  reverb.setDiffusion(static_cast<float>((step / 6) % 5) * 0.25f);
  reverb.setWidth(static_cast<float>((step / 8) % 5) * 0.5f);
  reverb.setMix(static_cast<float>((step / 10) % 5) * 0.25f);
}

template <std::size_t Capacity, rpdspx86::DarkReverbStorage Storage>
void exercise(float sampleRate) {
  using Reverb = rpdspx86::DarkReverb<Capacity, Storage>;
  auto scalar = std::make_unique<Reverb>();
  auto block = std::make_unique<Reverb>();
  auto inplace = std::make_unique<Reverb>();
  for (auto* reverb : {scalar.get(), block.get(), inplace.get()}) {
    // Setter use before prepare must still take effect after prepare.
    controls(*reverb, 0);
    reverb->prepare(sampleRate);
  }
  constexpr std::size_t frames = 196613;
  std::vector<float> left(frames), right(frames), outL(frames), outR(frames);
  rpdspx86::XorShift32 noise(0x173b54u);
  for (std::size_t i = 0; i < frames; ++i) {
    left[i] = i == 0 ? 1.0f : (i < frames / 3 ? 0.15f * noise.nextBipolar() : 0.0f);
    right[i] = i < frames / 4 ? 0.15f * noise.nextBipolar() : 0.0f;
  }
  auto inoutL = left;
  auto inoutR = right;
  constexpr std::size_t sizes[] = {0, 1, 31, 2, 33, 256, 7, 511, 64, 3};
  unsigned step = 0;
  for (std::size_t pos = 0; pos < frames; ++step) {
    const auto count = std::min(sizes[step % 10], frames - pos);
    for (auto* reverb : {scalar.get(), block.get(), inplace.get()}) controls(*reverb, step);
    block->process(left.data() + pos, right.data() + pos, outL.data() + pos, outR.data() + pos, count);
    inplace->process(inoutL.data() + pos, inoutR.data() + pos,
                     inoutL.data() + pos, inoutR.data() + pos, count);
    for (std::size_t k = pos; k < pos + count; ++k) {
      const auto expected = scalar->process(left[k], right[k]);
      equivalent(expected[0], outL[k]);
      equivalent(expected[1], outR[k]);
      check(bits(outL[k]) == bits(inoutL[k]) && bits(outR[k]) == bits(inoutR[k]), "in-place agreement");
      // Exponent bits keep this check effective under -ffinite-math-only.
      check((bits(outL[k]) & 0x7f800000u) != 0x7f800000u, "finite left output");
      check((bits(outR[k]) & 0x7f800000u) != 0x7f800000u, "finite right output");
      digest(outL[k]);
      digest(outR[k]);
    }
    pos += count;
    // Mix APIs on one object, without aligning to block boundaries.
    if (pos < frames && step % 3 == 0) {
      const auto a = scalar->process(left[pos], right[pos]);
      const auto b = block->process(left[pos], right[pos]);
      const auto c = inplace->process(left[pos], right[pos]);
      equivalent(a[0], b[0]); equivalent(a[1], b[1]);
      equivalent(b[0], c[0]); equivalent(b[1], c[1]);
      digest(b[0]); digest(b[1]);
      ++pos;
    }
  }

  // Reprepare at another rate with unchanged targets must rebuild the
  // rate-dependent coefficients in prepare().
  block->prepare(sampleRate * 0.75f);
  scalar->prepare(sampleRate * 0.75f);
  for (int i = 0; i < 4097; ++i) {
    const float x = i == 0 ? 1.0f : 0.0f;
    const auto a = scalar->process(x, x);
    float b, c;
    block->process(&x, &x, &b, &c, 1);
    equivalent(a[0], b); equivalent(a[1], c);
    digest(b); digest(c);
  }
  block->reset();
  for (int i = 0; i < 1024; ++i) {
    const auto out = block->process(0.0f, 0.0f);
    check(out[0] == 0.0f && out[1] == 0.0f, "reset clears tail");
  }
}

template <rpdspx86::DarkReverbStorage Storage>
void tail() {
  auto reverb = std::make_unique<rpdspx86::DarkReverb<16384, Storage>>();
  reverb->prepare(48000.0f);
  reverb->setMix(1.0f);
  reverb->setDecaySeconds(60.0f);
  double energy = 0.0;
  for (int i = 0; i < 48000 * 8; ++i) {
    const float x = i == 0 ? 1.0f : 0.0f;
    const auto out = reverb->process(x, x);
    if (i >= 48000 * 7) energy += out[0] * out[0] + out[1] * out[1];
    digest(out[0]); digest(out[1]);
  }
  check(energy > 1.0e-8 && energy < 100.0, "long tail persists and stays bounded");
}
using FloatReverb = rpdspx86::DarkReverb<16384, rpdspx86::DarkReverbStorage::Float>;

void stereoAndTiming() {
  FloatReverb reverb;
  reverb.setMix(1.0f);
  reverb.setModDepth(0.0f);
  double referenceArrival = 0.0;
  for (float rate : {48000.0f, 44100.0f, 96000.0f, 192000.0f}) {
    reverb.prepare(rate);
    int arrival = -1;
    for (int i = 0; i < static_cast<int>(0.08f * rate); ++i) {
      const auto out = reverb.process(i == 0 ? 1.0f : 0.0f, 0.0f);
      if (arrival < 0 && std::fabs(out[1]) > 1.0e-4f) arrival = i;
    }
    check(arrival > 0, "left input reaches the opposite wet channel");
    const double seconds = arrival / static_cast<double>(rate);
    if (referenceArrival == 0.0) referenceArrival = seconds;
    check(std::fabs(seconds - referenceArrival) < 0.0001, "wet timing holds across host rates");
  }

  reverb.prepare(48000.0f);
  double sideEnergy = 0.0;
  for (int i = 0; i < 4800; ++i) {
    const float x = i == 0 ? 1.0f : 0.0f;
    const auto out = reverb.process(x, -x);
    const double side = out[0] - out[1];
    sideEnergy += side * side;
  }
  check(sideEnergy > 0.001, "anti-phase input is not canceled by a mono downmix");
  reverb.setWidth(0.0f);
  const auto mono = reverb.process(0.0f, 0.0f);
  check(mono[0] == mono[1], "zero width collapses the wet output to mono");
}

void wetBandwidth() {
  FloatReverb reverb;
  reverb.setMix(1.0f);
  reverb.setDampingHz(21600.0f);
  reverb.setModDepth(0.0f);
  reverb.prepare(48000.0f);
  const auto energyAt = [&reverb](float hz) {
    reverb.reset();
    double energy = 0.0;
    // Measure after filter startup but before the first diffuser echo so
    // comb peaks/nulls from the room do not dominate the comparison.
    for (int i = 0; i < 192; ++i) {
      const float sample = std::sin(rpdspx86::kTwoPi * hz * i / 48000.0f);
      const auto out = reverb.process(sample, 0.0f);
      if (i >= 96) energy += out[0] * out[0];
    }
    return energy;
  };
  check(energyAt(18000.0f) > 0.25 * energyAt(1000.0f), "wet bandwidth not limited by half-rate resampling");
}

using Voicing = rpdspx86::DarkReverbVoicing;
constexpr std::array<Voicing, 3> kVoices{Voicing::Character, Voicing::Fdn8, Voicing::Fdn12};

void freezeTail(Voicing voice, float depth, float rate) {
  FloatReverb frozen, decaying;
  for (auto* reverb : {&frozen, &decaying}) {
    reverb->setVoicing(voice);
    reverb->setMix(1.0f);
    reverb->setDecaySeconds(1.0f);
    reverb->setDecayRatios(0.3f, 0.4f);
    reverb->setModDepth(depth);
    reverb->setModRateHz(rate);
    reverb->prepare(48000.0f);
  }
  double earlyHeld = 0.0, held = 0.0, decayed = 0.0;
  for (int i = 0; i < 48000 * 20; ++i) {
    if (i == 4800) frozen.setFreeze(true);
    const float x = i == 0 ? 1.0f : 0.0f;
    const auto a = frozen.process(x, x);
    const auto b = decaying.process(x, x);
    if (i >= 48000 && i < 48000 * 2) earlyHeld += a[0] * a[0] + a[1] * a[1];
    if (i >= 48000 * 19) {
      held += a[0] * a[0] + a[1] * a[1];
      decayed += b[0] * b[0] + b[1] * b[1];
    }
  }
  if (!(held > 1.0e-5 && held < 2.0 * earlyHeld && held > 100.0 * decayed)) {
    std::fprintf(stderr, "freeze voice %d at depth %.2f / %.2f Hz: early %.6g, held %.6g, decaying %.6g\n",
                 static_cast<int>(voice), depth, rate, earlyHeld, held, decayed);
    check(false, "freeze sustains an existing tail without runaway gain");
  }
  frozen.reset();
  for (int i = 0; i < 48000; ++i) {
    const auto out = frozen.process(0.5f, -0.5f);
    check(out[0] == 0.0f && out[1] == 0.0f, "fully frozen tank rejects new input");
  }
}
template <std::size_t N>
void checkMatrix() {
  constexpr auto matrix = rpdspx86::dark_reverb_detail::fdnSigns<N>();
  for (std::size_t r = 0; r < N; ++r) {
    for (std::size_t c = 0; c < N; ++c) {
      float dot = 0.0f;
      for (std::size_t i = 0; i < N; ++i) dot += matrix[r][i] * matrix[c][i];
      check(dot == (r == c ? static_cast<float>(N) : 0.0f), "FDN feedback matrix is orthogonal after normalization");
    }
  }
}

template <rpdspx86::DarkReverbStorage Storage>
void switchVoicings() {
  using Reverb = rpdspx86::DarkReverb<16384, Storage>;
  std::array<Reverb, 3> refs;
  Reverb scalar, block;
  for (std::size_t i = 0; i < refs.size(); ++i) {
    refs[i].setVoicing(kVoices[i]);
    check(refs[i].voicing() == kVoices[i], "voicing setter before prepare");
    refs[i].setMix(1.0f);
    refs[i].prepare(48000.0f);
  }
  for (auto* reverb : {&scalar, &block}) {
    reverb->setVoicing(static_cast<Voicing>(77));
    check(reverb->voicing() == Voicing::Character, "invalid voicing leaves the current choice unchanged");
    reverb->setMix(1.0f);
    reverb->prepare(48000.0f);
  }
  constexpr std::size_t kBlock = 79;
  constexpr int kFade = 1440;  // 30 ms at 48 kHz
  rpdspx86::XorShift32 noise(0x1cf7b5u);
  std::array<float, kBlock> left{}, right{}, outL{}, outR{};
  std::array<float, 3> weights{1.0f, 0.0f, 0.0f}, start = weights;
  int fade = kFade;
  std::size_t target = 0;
  std::array<double, 3> energy{};
  double fdnDifference = 0.0;
  for (int b = 0; b < 600; ++b) {
    const std::size_t next = b < 100 ? 0u : b < 103 ? 1u : b < 300 ? 2u : 1u;
    if (next != target) {
      start = weights;
      fade = 0;
      target = next;
      scalar.setVoicing(kVoices[target]);
    }
    // A GUI may send the same choice every block. It must not restart the fade.
    block.setVoicing(kVoices[target]);
    for (std::size_t i = 0; i < kBlock; ++i) {
      left[i] = b < 80 ? 0.1f * noise.nextBipolar() : 0.0f;
      right[i] = -left[i];
    }
    block.process(left.data(), right.data(), outL.data(), outR.data(), kBlock);
    for (std::size_t i = 0; i < kBlock; ++i) {
      const auto selected = scalar.process(left[i], right[i]);
      equivalent(outL[i], selected[0]);
      equivalent(outR[i], selected[1]);
      if (fade < kFade) ++fade;
      std::array<float, 2> expected{};
      std::array<std::array<float, 2>, 3> voices{};
      for (std::size_t v = 0; v < refs.size(); ++v) {
        const float end = v == target ? 1.0f : 0.0f;
        weights[v] = fade == kFade ? end : rpdspx86::lerp(start[v], end, static_cast<float>(fade) / kFade);
        voices[v] = refs[v].process(left[i], right[i]);
        energy[v] += voices[v][0] * voices[v][0] + voices[v][1] * voices[v][1];
        expected[0] += weights[v] * voices[v][0];
        expected[1] += weights[v] * voices[v][1];
      }
      const double delta = voices[1][0] - voices[2][0];
      fdnDifference += delta * delta;
      // Reference mixes after the width transform; implementation mixes before it.
      check(std::fabs(expected[0] - selected[0]) < 1.0e-6f &&
            std::fabs(expected[1] - selected[1]) < 1.0e-6f, "switch crossfades uninterrupted, already-running tails");
    }
  }
  for (double e : energy) check(e > 0.01 && e < 1000.0, "all voicings render bounded anti-phase wet audio");
  check(fdnDifference > 0.01, "8-line and 12-line voicings differ");
}

void decayBands(Voicing voice) {
  FloatReverb reverb;
  reverb.setVoicing(voice);
  reverb.setMix(1.0f);
  reverb.setDecaySeconds(4.0f);
  reverb.setDecayCrossovers(400.0f, 1700.0f);
  reverb.setDampingHz(21000.0f);
  reverb.setLowCutHz(10.0f);
  reverb.setModDepth(0.0f);
  reverb.prepare(48000.0f);
  reverb.setDecayRatios(-1.0f, 2.0f);
  check(reverb.lowDecayRatio() == 0.1f && reverb.highDecayRatio() == 1.0f, "decay ratios clamp independently");
  const auto measure = [&reverb](double hz, float bass, float treble) {
    reverb.setLowDecayRatio(bass);
    reverb.setHighDecayRatio(treble);
    reverb.reset();
    double energy = 0.0;
    constexpr int burst = 48000;
    for (int i = 0; i < 3 * burst; ++i) {
      const double window = i < burst ? 0.5 - 0.5 * std::cos(2.0 * rpdspx86::kPi * i / burst) : 0.0;
      const float x = static_cast<float>(0.5 * window * std::sin(2.0 * rpdspx86::kPi * hz * i / burst));
      const auto wet = reverb.process(x, 0.0f);
      if (i >= 2 * burst) energy += wet[0] * wet[0] + wet[1] * wet[1];
    }
    return energy;
  };
  const double bass = measure(100.0, 1.0f, 1.0f), treble = measure(7000.0, 1.0f, 1.0f);
  const double bassWithBassCut = measure(100.0, 0.2f, 1.0f), bassWithTrebleCut = measure(100.0, 1.0f, 0.2f);
  const double trebleWithBassCut = measure(7000.0, 0.2f, 1.0f), trebleWithTrebleCut = measure(7000.0, 1.0f, 0.2f);
  if (!(bass > 1.0e-6 && treble > 1.0e-8 && bassWithBassCut < 0.25 * bass &&
        trebleWithTrebleCut < 0.25 * treble && bassWithTrebleCut > 0.5 * bass && trebleWithBassCut > 0.5 * treble)) {
    std::fprintf(stderr, "decay bands voice %d: bass %.6g (bass cut %.6g, treble cut %.6g), "
                         "treble %.6g (bass cut %.6g, treble cut %.6g)\n",
                 static_cast<int>(voice), bass, bassWithBassCut, bassWithTrebleCut,
                 treble, trebleWithBassCut, trebleWithTrebleCut);
    check(false, "bass and treble trims shorten their own band without cutting the other");
  }
}
} // namespace

int main(int argc, char** argv) {
  check(argc <= 2, "usage: dark_reverb_test [output-f32-trace]");
  if (argc == 2) {
    trace = std::fopen(argv[1], "wb");
    check(trace != nullptr, "open trace");
  }
  using rpdspx86::DarkReverbStorage;
#if defined(__x86_64__) || defined(_M_X64)
  check(rpdspx86::DarkReverb<>::kBufferBytes == FloatReverb::kBufferBytes, "x86-64 defaults to Float storage");
#endif
  for (float rate : {8000.0f, 44100.0f, 48000.0f, 96000.0f}) {
    exercise<4096, DarkReverbStorage::Half>(rate);
    exercise<16384, DarkReverbStorage::Half>(rate);
    exercise<65536, DarkReverbStorage::Half>(rate);
    exercise<4096, DarkReverbStorage::Float>(rate);
    exercise<16384, DarkReverbStorage::Float>(rate);
    exercise<65536, DarkReverbStorage::Float>(rate);
  }
  tail<DarkReverbStorage::Half>();
  tail<DarkReverbStorage::Float>();
  stereoAndTiming();
  wetBandwidth();
  checkMatrix<8>();
  checkMatrix<12>();
  switchVoicings<DarkReverbStorage::Half>();
  switchVoicings<DarkReverbStorage::Float>();
  freezeTail(Voicing::Character, 0.5f, 0.5f);
  for (const auto voicing : kVoices) {
    freezeTail(voicing, 1.0f, 5.0f);
    decayBands(voicing);
  }
  std::printf("PASS dark reverb; deterministic output hash %016llx\n", static_cast<unsigned long long>(hash));
  std::printf("object bytes: Half=%zu Float=%zu\n", sizeof(rpdspx86::DarkReverb<16384, DarkReverbStorage::Half>),
              sizeof(rpdspx86::DarkReverb<16384, DarkReverbStorage::Float>));
  if (trace) check(std::fclose(trace) == 0, "close trace");
}

#endif  // !ARDUINO
