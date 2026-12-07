# rpDSPx86

Header-only, real-time C++17 audio DSP for Windows x64, based on
[rpDSP](https://github.com/IC-Alchemy/rpdsp). Processing uses native floating
point and has no third-party dependencies or audio-thread allocations. The
`rpdspx86` namespace and header paths distinguish this fork from upstream.

## Windows build

Open a Visual Studio Developer PowerShell configured for x64 with Clang and
Ninja on `PATH`. These commands target the Ryzen 9 6900HX (Zen 3).

```powershell
cmake -S . -B build-ryzen -G Ninja -DCMAKE_CXX_COMPILER=clang-cl -DCMAKE_BUILD_TYPE=Release -DRPDSPX86_CPU=znver3 -DRPDSPX86_BUILD_BENCHMARKS=ON
cmake --build build-ryzen
ctest --test-dir build-ryzen --output-on-failure
.\build-ryzen\dark_reverb_benchmark.exe
```

`RPDSPX86_CPU` defaults to `portable`. Use `avx2` for an AVX2 build with MSVC.
With Clang or GCC, `znver1` through `znver5` select the corresponding Zen
generation, subject to compiler support. Tuned binaries require a CPU that
supports the selected instruction set. The profiles leave the compiler's
floating-point model unchanged.

Add the checkout with CMake's `add_subdirectory()` and link
`rpdspx86::rpdspx86` to inherit the include path, C++17 requirement, and selected
CPU flags. For direct header use, add `src/` to your include path. Define
`NOMINMAX` before including `windows.h` in the same translation unit.

## Alembic

Point the existing `ALEMBIC_RPDSP_DIR` cache entry at the rpDSPx86 checkout.
Alembic must also update its `rpdsp` includes, namespace references, and any
configuration macros to use the `rpdspx86` / `RPDSPX86` names before building.

```powershell
cmake -S C:/path/to/Alembic -B build-alembic -G "Visual Studio 17 2022" -A x64 "-DALEMBIC_RPDSP_DIR=C:/path/to/rpDSPx86"
cmake --build build-alembic --config Release
ctest --test-dir build-alembic -C Release --output-on-failure
```

This uses Alembic's existing compile flags. Apply the CPU profile in
Alembic's own build settings to tune its executable. After updating the names,
its `DarkReverb<65536, DarkReverbStorage::Float>`, `Delay<Capacity>`, and
`TapeDelay<Capacity>` calls can use this fork. The app's
free-time delay limit is 2 seconds. Showing longer times in Alembic requires
changing its parameter ranges and delay capacities.

## Full-rate stereo reverb and long delays

`DarkReverb<>` runs at the host sample rate, with separate left and right
input diffusion paths. The damping control shapes the dark tail without a
fixed half-band cutoff. On x64, tank storage defaults to IEEE binary32;
`DarkReverbStorage::Half` selects binary16 storage, not the old half-rate sound.

Three voicings share the same stereo input diffusers and controls:

- `DarkReverbVoicing::Character` (0, default): the original four-stage ring.
- `DarkReverbVoicing::Fdn8` (1): an eight-line, fully mixed feedback network.
- `DarkReverbVoicing::Fdn12` (2): a twelve-line network with more overlapping paths.

Bind a GUI menu to `setVoicing()` and `voicing()`. The wet signal crossfades
for 30 ms without interrupting the dry signal. All three tanks stay warm, so
switching does not reset tails and also works while frozen.

Bind bass and treble decay knobs to `setLowDecayRatio()` and
`setHighDecayRatio()`; read their targets with `lowDecayRatio()` and
`highDecayRatio()`. `setDecayRatios(low, high)` sets both at once. The range is
`0.1..1.0`: `1.0` leaves that band unchanged, while `0.5` targets half the base
RT60 before other damping. Use `setDecaySeconds()` for the base RT60. The
shelf defaults are 250 Hz and 4000 Hz; `setDecayCrossovers(lowHz, highHz)`
accepts 40–500 Hz and 1000–12000 Hz, subject to the prepared rate. Damping
remains a separate control. Freeze fades out the shelf losses as well as the
input and normal feedback losses.

Send GUI changes to the audio owner and apply them at block boundaries;
setters do not allocate but are not synchronized across threads. Call
`prepare(sampleRate)` off the audio thread: it allocates all three tanks and
clears their tails. Both `process()` overloads render without allocating.
`Capacity` sets room size, not RT60. At the default capacity, the Character
ring cycles in about 0.64 seconds. Timing stays consistent across sample rates.
`kBufferBytes` reports combined delay storage at 48 kHz. Higher rates require
proportionally more memory. The prepared rate is limited to 1–384 kHz.

Delay buffers store IEEE binary32 samples with a 24-bit significand and a
floating exponent. Use `LongDelay`, `LongTapeDelay`, `LongBbdDelay`, or
`LongDelayLine` to choose the heap buffer size at runtime. Construct and
prepare these on the control thread. Delay storage takes 4 bytes per sample
per channel and supports up to 16,777,216 samples per buffer. The 30-second
delay below takes about 11 MiB per channel at 96 kHz.

```cpp
#include <rpdspx86/effects.h>

rpdspx86::LongDelay makeDelay() {
  constexpr float sampleRate = 96000.0f;
  constexpr auto capacity = rpdspx86::delayCapacityForSeconds(30.0, sampleRate);
  rpdspx86::LongDelay delay(capacity);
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
#include <rpdspx86/oscillator.h>
#include <rpdspx86/filter.h>

rpdspx86::BSplineSawOsc osc;
rpdspx86::StateVariableFilter filter;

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

## Conventions & gotchas

* **Aliasing:** `SawOsc`, `SquareOsc`, and `TriangleOscillator` are naive. Use `BSpline*` or `HardSyncSaw` for band-limited output.
* **Defaults:** `RPDSPX86_BLOCK_SIZE` (`config.h`) must be `16`, `32`, or `64`. Default sample rate is `48000.0f`.
* **API exceptions:** Sample-rate-independent classes skip `prepare()`. A few use different method names (`LinearSmoother::next()`, `KarplusStrongVoice::pluck()`, `ParameterTrack::init()`, slider `scan()`). `StateVariableFilter` returns a struct, stereo reverbs return `std::array<float, 2>`, `Compressor::processStereo` modifies in place, and `hardware_interpolator.h` uses `int16_t`/`int32_t`. `SineOscillator` has no `setAmp()`, and `ADSR` is self-contained (doesn't pull in `config.h`).

## Free-function recipes (`DSPFunctions.h`)

No classes or `prepare()`—just pass a zero-init `float*` state array and `inc = freq / fs` (plus a `uint32_t*` RNG seed for random helpers). Timing-sensitive recipes default to 48 kHz; for other rates, precompute coefficients at setup/control rate:

```cpp
const auto comp = rpdspx86::make_comp_feedback_coefficients(96000.0f);
float state[2]{};
float y = rpdspx86::comp_feedback(input, 0.3f, 0.5f, comp, state);
```

Check the comments in `DSPFunctions.h` for exact state sizes and control bounds.
