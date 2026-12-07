// Host-only regression checks.
#ifndef ARDUINO

#include <rpdspx86/envelope.h>
#include <rpdspx86/voice.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace {

using rpdspx86::ADSR;
using Stage = ADSR::Stage;

void check(bool ok, const char* message) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", message);
    std::exit(1);
  }
}

void near(float actual, float expected, const char* message) {
  check(std::fabs(actual - expected) <= 1e-6f, message);
}

void checkRamp(ADSR& env, int samples, float target, Stage end, float midpoint) {
  const Stage stage = env.stage();
  const float start = env.value();
  float previous = start;
  for (int i = 1; i <= samples; ++i) {
    const float value = env.process();
    check(env.value() == value, "value accessor matches output");
    check(start <= target ? previous <= value && value <= target
                          : previous >= value && value >= target,
          "ramp is monotonic and bounded");
    check(env.stage() == (i == samples ? end : stage), "sample-exact stage transition");
    if (i * 2 == samples) {
      near(value, start + (target - start) * midpoint, "ramp midpoint shape");
    }
    previous = value;
  }
  check(previous == target, "ramp reaches exact endpoint");
}

void testDefaultTiming() {
  ADSR env;
  env.prepare(96000.0f);
  env.noteOn();
  for (int i = 1; i < 960; ++i) {
    near(env.process(), static_cast<float>(i) / 960.0f, "default attack stays linear");
    check(env.stage() == Stage::kAttack, "default duration scales with sample rate");
  }
  check(env.process() == 1.0f && env.stage() == Stage::kDecay, "default peak");
  checkRamp(env, 9600, 0.5f, Stage::kSustain, 0.5f);
  check(env.process() == 0.5f && env.isActive(), "sustain holds indefinitely");
  env.noteOff();
  checkRamp(env, 19200, 0.0f, Stage::kIdle, 0.5f);
  check(!env.isActive() && env.process() == 0.0f, "idle holds zero");

  env.prepare(44100.0f);
  env.setAttack(0.005f);
  env.noteOn();
  checkRamp(env, 221, 1.0f, Stage::kDecay, 0.5f);
}

void testSlopes() {
  constexpr float slopes[] = {-2.0f, 0.0f, 1e-8f, 2.0f};
  constexpr float midpoints[] = {0.07585818f, 0.5f, 0.5f, 0.92414182f};
  for (int i = 0; i < 4; ++i) {
    ADSR env;
    env.set(0.125f, 0.125f, 0.25f, 0.125f);
    env.setAttackSlope(slopes[i]);
    env.setDecaySlope(slopes[3 - i]);
    env.setReleaseSlope(slopes[i]);
    env.prepare(128.0f);
    env.noteOn();
    checkRamp(env, 16, 1.0f, Stage::kDecay, midpoints[i]);
    checkRamp(env, 16, 0.25f, Stage::kSustain, midpoints[3 - i]);
    env.noteOff();
    checkRamp(env, 16, 0.0f, Stage::kIdle, midpoints[i]);
  }
}

void testGateAndRetrigger() {
  ADSR env;
  env.prepare(64.0f);
  env.set(0.0625f, 0.0625f, 0.25f, 0.0625f);
  check(env.process(false) == 0.0f, "low gate is idle");
  check(env.process(true) == 0.25f && env.process(true) == 0.5f, "high gate advances attack");
  check(env.process(false) == 0.375f, "low gate releases from mid-attack");
  env.noteOff();
  check(env.process(false) == 0.25f, "repeated note-off does not restart release");
  check(env.process(true) == 0.4375f, "rising gate retriggers from mid-release");
  check(env.process(true) == 0.625f, "held gate keeps advancing retrigger");
  env.noteOn();
  check(env.value() == 0.625f, "explicit retrigger does not change current value");
  check(env.process() == 0.71875f, "explicit retrigger starts from current level");
  env.reset();
  check(env.stage() == Stage::kIdle && env.value() == 0.0f, "reset silences the envelope");
  check(env.process(true) == 0.25f, "reset also clears gate state, not settings");
}

void testRetimingAndBounds() {
  ADSR env;
  env.prepare(64.0f);
  env.setAttack(0.125f);
  env.noteOn();
  for (int i = 0; i < 4; ++i) {
    env.process();
  }
  env.prepare(128.0f);
  check(env.value() == 0.5f && env.process() == 0.5625f, "rate change preserves attack phase");
  env.setAttack(0.25f);
  check(env.process() == 0.59375f, "duration change preserves attack phase");

  constexpr float nan = std::numeric_limits<float>::quiet_NaN();
  constexpr float inf = std::numeric_limits<float>::infinity();
  constexpr float huge = (std::numeric_limits<float>::max)();
  env.reset();
  env.prepare(inf);
  env.set(nan, -1.0f, 0.25f, 0.0f);
  env.setSustain(nan);
  env.noteOn();
  check(env.process() == 1.0f && env.stage() == Stage::kDecay, "NaN attack becomes one sample");
  check(env.process() == 0.25f && env.stage() == Stage::kSustain, "negative decay is one sample");
  env.noteOff();
  check(env.process() == 0.0f && !env.isActive(), "zero release becomes one sample");

  env.setAttack(0.01f);
  env.setAttackSlope(inf);
  env.noteOn();
  near(env.process(), 1.0f / 480.0f, "invalid rate and slope use default rate and linear shape");
  env.reset();
  env.setAttack(huge);
  env.noteOn();
  const float sample = env.process();
  check(sample > 0.0f && sample < 1e-8f && env.stage() == Stage::kAttack,
        "huge finite durations clamp before integer conversion");
}

void testVoiceSlopes() {
  auto preset = rpdspx86::noisePluckPreset();
  preset.ampEnvelope = {0.01f, 0.01f, 0.25f, 0.01f};
  rpdspx86::TriggeredSynthVoice<1> linear, viaPreset, viaSetter;
  linear.prepare(48000.0f);
  viaPreset.prepare(48000.0f);
  viaSetter.prepare(48000.0f);
  linear.applyPreset(preset);
  viaSetter.applyPreset(preset);
  preset.ampEnvelope.attackSlope = 1.0f;
  preset.ampEnvelope.decaySlope = 1.0f;
  preset.ampEnvelope.releaseSlope = 1.0f;
  viaPreset.applyPreset(preset);
  viaSetter.setAmpEnvelope(preset.ampEnvelope);

  linear.noteOn(69);
  viaPreset.noteOn(69);
  viaSetter.noteOn(69);
  for (int stage = 0; stage < 3; ++stage) {
    if (stage == 2) {
      linear.noteOff();
      viaPreset.noteOff();
      viaSetter.noteOff();
    }
    float curvedLevel = 0.0f;
    float linearLevel = 0.0f;
    for (int i = 0; i < 480; ++i) {
      const float a = viaPreset.process();
      near(a, viaSetter.process(), "voice preset and setter apply identical curves");
      curvedLevel += std::fabs(a);
      linearLevel += std::fabs(linear.process());
    }
    check(stage == 0 ? curvedLevel > linearLevel : curvedLevel < linearLevel,
          "positive slope reaches stage target sooner in the voice output");
  }
  check(!viaPreset.isActive() && !viaSetter.isActive(), "voice curves do not extend release");
}

} // namespace

int main() {
  testDefaultTiming();
  testSlopes();
  testGateAndRetrigger();
  testRetimingAndBounds();
  testVoiceSlopes();
}

#endif
