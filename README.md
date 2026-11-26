# rpDSPx86

Header-only, real-time C++17 audio DSP for Windows x64 and AMD Ryzen, based on
[rpDSP](https://github.com/IC-Alchemy/rpdsp). Processing uses native floating
point and has no third-party dependencies or audio-thread allocations. The
`rpdsp` namespace and header paths are shared with upstream.

## Windows build

Open a Visual Studio Developer PowerShell configured for x64 with Clang and
Ninja on `PATH`. These commands target the Ryzen 9 6900HX (Zen 3).

```powershell
cmake -S . -B build-ryzen -G Ninja -DCMAKE_CXX_COMPILER=clang-cl -DCMAKE_BUILD_TYPE=Release -DRPDSP_CPU=znver3 -DRPDSP_BUILD_BENCHMARKS=ON
cmake --build build-ryzen
ctest --test-dir build-ryzen --output-on-failure
.\build-ryzen\dark_reverb_benchmark.exe
```

`RPDSP_CPU` defaults to `portable`. Use `avx2` for an AVX2 build with MSVC.
With Clang or GCC, `znver1` through `znver5` select the corresponding Zen
generation, subject to compiler support. Tuned binaries require a CPU that
supports the selected instruction set. The profiles leave the compiler's
floating-point model unchanged.

Add the checkout with CMake's `add_subdirectory()` and link
`rpdsp::rpdsp` to inherit the include path, C++17 requirement, and selected
CPU flags. For direct header use, add `src/` to your include path. Define
`NOMINMAX` before including `windows.h` in the same translation unit.

## Amblemic

Point the existing `ALEMBIC_RPDSP_DIR` cache entry at the rpDSPx86 checkout
and build Amblemic as usual.

```powershell
cmake -S C:/path/to/Amblemic -B build-amblemic -G "Visual Studio 17 2022" -A x64 "-DALEMBIC_RPDSP_DIR=C:/path/to/rpDSPx86"
cmake --build build-amblemic --config Release
ctest --test-dir build-amblemic -C Release --output-on-failure
```

This uses Amblemic's existing compile flags. Apply the CPU profile in
Amblemic's own build settings to tune its executable. Its existing
`DarkReverb<65536, DarkReverbStorage::Float>`, `Delay<Capacity>`, and
`TapeDelay<Capacity>` calls work through the include-path override. The app's
free-time delay limit is 2 seconds. Showing longer times in Amblemic requires
changing its parameter ranges and delay capacities.

## Float reverb and long delays

`DarkReverb<>` defaults to IEEE binary32 tank storage on x64. The half-rate
tank and its filters still shape the wet signal. Explicit
`DarkReverbStorage::Half` selects the original binary16 storage.

Delay buffers store IEEE binary32 samples with a 24-bit significand and a
floating exponent. Use `LongDelay`, `LongTapeDelay`, `LongBbdDelay`, or
`LongDelayLine` to choose the heap buffer size at runtime. Construct and
prepare these on the control thread. Delay storage takes 4 bytes per sample
per channel and supports up to 16,777,216 samples per buffer. The 30-second
delay below takes about 11 MiB per channel at 96 kHz.

```cpp
#include <rpdsp/effects.h>

rpdsp::LongDelay makeDelay() {
  constexpr float sampleRate = 96000.0f;
  constexpr auto capacity = rpdsp::delayCapacityForSeconds(30.0, sampleRate);
  rpdsp::LongDelay delay(capacity);
  delay.prepare(sampleRate);
  delay.setDelayMilliseconds(30000.0);
  return delay;
}
```

`delayCapacityForSeconds()` includes two guard samples. Check for a zero
return value when sizing from user input. Runtime-sized clean and tape
delays accept double-precision positions so long fractional taps stay
accurate. For BBD, the buffer capacity is the stage count and the delay
is approximately `stages / (clock * sampleRate)` seconds. The low-level
`delay_bbd_precise()` takes a `BbdDelayState` for accurate clock steps over
long buffers.

## Quick start

```cpp
#include <rpdsp/oscillator.h>
#include <rpdsp/filter.h>

rpdsp::BSplineSawOsc osc;
rpdsp::StateVariableFilter filter;

void setup() {
  osc.prepare(48000.0f);
  osc.setFreq(220.0f);
  filter.prepare(48000.0f);
  filter.setCutoffResonance(1200.0f, 0.3f);
}

float renderSample() {
  return filter.process(osc.process()).lowpass;
}
```

Most modules follow the same lifecycle: construct, `prepare(sampleRate)` once, then `process(...)` per sample or block.

## What's in the box

* **Generators & Voices:** `oscillator.h` (naive + band-limited B-spline/sync/noise), `hypersaw.h`, `voice.h`, `waveguide.h` (Karplus-Strong).
* **Filters & Effects:** `filter.h` (one-pole, DC blocker, biquad, SVF), `ladder.h`, `effects.h`, `dark_reverb.h`, `delay_line.h`, `interpolation.h`.
* **Dynamics & Envelopes:** `dynamics.h` (envelope follower, mono/stereo compressor), `envelope.h` (self-contained `ADSR`).
* **Patchable Recipes (`DSPFunctions.h`):** Free-function DSP blocks (oscillators, filters, resonators, delays, granulator, freq shifter, LFOs, chaos) using caller-owned `float*` state. Optional class wrappers in `analog_adsr.h`, `bbd_delay.h`, `tape_delay.h`, `frequency_shifter.h`.
* **RP2350/RP2040 Hardware:** `hardware_interpolator.h` (integer-sample SIO wrappers).
* **Sequencing, UI & Utils:** `gate_pattern.h`, `rhythm_sequencer.h`, `parameter_track.h`, `scale_table.h`, `control_surface.h`, `knob_bank.h`, `pickup_knob.h`, `joystick_recorder.h`, `parameter_smoother.h`, `analysis.h`, `algorithm.h`, `realtime.h`, `config.h`.

Host checks and benchmark details live in [tests/README.md](tests/README.md).
The original hardware integration notes are in [docs/](docs/).

## Conventions & gotchas

* **Aliasing:** `SawOsc`, `SquareOsc`, and `TriangleOscillator` are naive. Use `BSpline*` or `HardSyncSaw` for band-limited output.
* **Defaults:** `RPDSP_BLOCK_SIZE` (`config.h`) must be `16`, `32`, or `64`. Default sample rate is `48000.0f`.
* **API exceptions:** Sample-rate-independent classes skip `prepare()`. A few use different method names (`LinearSmoother::next()`, `KarplusStrongVoice::pluck()`, `ParameterTrack::init()`, slider `scan()`). `StateVariableFilter` returns a struct, stereo reverbs return `std::array<float, 2>`, `Compressor::processStereo` modifies in place, and `hardware_interpolator.h` uses `int16_t`/`int32_t`. `SineOscillator` has no `setAmp()`, and `ADSR` is self-contained (doesn't pull in `config.h`).

## Free-function recipes (`DSPFunctions.h`)

No classes or `prepare()`—just pass a zero-init `float*` state array and `inc = freq / fs` (plus a `uint32_t*` RNG seed for random helpers). Timing-sensitive recipes default to 48 kHz; for other rates, precompute coefficients at setup/control rate:

```cpp
const auto comp = rpdsp::make_comp_feedback_coefficients(96000.0f);
float state[2]{};
float y = rpdsp::comp_feedback(input, 0.3f, 0.5f, comp, state);
```

Check the comments in `DSPFunctions.h` for exact state sizes and control bounds.
