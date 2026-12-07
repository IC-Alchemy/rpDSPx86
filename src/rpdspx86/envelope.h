#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace rpdspx86 {

class ADSR {
public:
  enum class Stage { kIdle, kAttack, kDecay, kSustain, kRelease };

  // Keep times in seconds across sample-rate changes, even if set before prepare().
  void prepare(float sampleRate) {
    sampleRate_ = std::isfinite(sampleRate) && sampleRate > 1.0f
                      ? sampleRate : kDefaultSampleRate;
    setAttack(attack_.seconds);
    setDecay(decay_.seconds);
    setRelease(release_.seconds);
  }

  void reset() {
    value_ = 0.0f;
    begin(Stage::kIdle);
  }

  // Durations round to whole samples, with a one-sample minimum. Editing
  // an active duration preserves its normalized progress to within a sample.
  void setAttack(float seconds) {
    setDuration(attack_, Stage::kAttack, seconds);
  }
  void setDecay(float seconds) {
    setDuration(decay_, Stage::kDecay, seconds);
  }
  void setSustain(float level) {
    if (!std::isnan(level)) {
      sustain_ = std::clamp(level, 0.0f, 1.0f);
    }
  }
  void setRelease(float seconds) {
    setDuration(release_, Stage::kRelease, seconds);
  }

  // Slopes are clamped to [-1, 1]: 0 is linear, positive moves faster at
  // the start, and negative moves faster at the end. Slopes change shape,
  // not duration. Slope and sustain edits can affect the next sample.
  void setAttackSlope(float slope) { attack_.setSlope(slope); }
  void setDecaySlope(float slope) { decay_.setSlope(slope); }
  void setReleaseSlope(float slope) { release_.setSlope(slope); }

  void set(float attackSeconds, float decaySeconds, float sustain,
           float releaseSeconds) {
    setAttack(attackSeconds);
    setDecay(decaySeconds);
    setSustain(sustain);
    setRelease(releaseSeconds);
  }

  // Explicit retriggers start a full attack from the current level. Call
  // reset() first if the new attack should start from silence.
  void noteOn() { begin(Stage::kAttack); }

  void noteOff() {
    if (gateIsHigh()) {
      begin(Stage::kRelease);
    }
  }

  // A held gate does not retrigger. Use noteOn() for event-style retriggers.
  float process(bool gate) {
    if (gate && !gateIsHigh()) {
      noteOn();
    } else if (!gate) {
      noteOff();
    }
    return process();
  }

  float process() {
    switch (stage_) {
    case Stage::kIdle:
      break;
    case Stage::kAttack:
      advance(attack_, 1.0f, Stage::kDecay);
      break;
    case Stage::kDecay:
      advance(decay_, sustain_, Stage::kSustain);
      break;
    case Stage::kSustain:
      value_ = sustain_;
      break;
    case Stage::kRelease:
      advance(release_, 0.0f, Stage::kIdle);
      break;
    }
    return value_;
  }

  [[nodiscard]] bool isActive() const { return stage_ != Stage::kIdle; }
  [[nodiscard]] Stage stage() const { return stage_; }
  [[nodiscard]] float value() const { return value_; }

private:
  static constexpr float kDefaultSampleRate = 48000.0f;

  static int secondsToSamples(float seconds, float sampleRate) {
    if (!std::isfinite(seconds) || seconds <= 0.0f) {
      return 1;
    }
    constexpr double maxSamples = (std::numeric_limits<int>::max)();
    const double samples = static_cast<double>(seconds) * sampleRate;
    // Keep the original float time-to-sample rounding at common half-sample
    // boundaries (e.g. 5 ms at 44.1 kHz), but saturate before conversion.
    const float phaseLength = static_cast<float>(std::min(samples, maxSamples));
    return static_cast<int>(std::clamp(static_cast<double>(std::round(phaseLength)),
                                       1.0, maxSamples));
  }

  struct Ramp {
    float seconds;
    int samples = secondsToSamples(seconds, kDefaultSampleRate);
    double exponent = 0.0;
    double scale = 1.0;

    void setSlope(float slope) {
      exponent = std::isfinite(slope) ? -5.0 * std::clamp(slope, -1.0f, 1.0f) : 0.0;
      // Normalize the exponential to reach 1 at phase 1; expm1 keeps
      // shallow curves accurate near the linear setting.
      scale = exponent == 0.0 ? 1.0 : 1.0 / std::expm1(exponent);
    }
  };

  void setDuration(Ramp& ramp, Stage stage, float seconds) {
    const int samples = secondsToSamples(seconds, sampleRate_);
    if (stage_ == stage && samples != ramp.samples) {
      const double scaled = static_cast<double>(progress_) * samples / ramp.samples;
      progress_ = std::min(samples - 1, static_cast<int>(std::round(scaled)));
    }
    ramp.seconds = seconds;
    ramp.samples = samples;
  }

  bool gateIsHigh() const { return stage_ != Stage::kIdle && stage_ != Stage::kRelease; }

  void begin(Stage stage) {
    stage_ = stage;
    start_ = value_;
    progress_ = 0;
  }

  void advance(const Ramp& ramp, float target, Stage next) {
    if (++progress_ >= ramp.samples) {
      value_ = target;
      begin(next);
      return;
    }
    double phase = static_cast<double>(progress_) / ramp.samples;
    if (ramp.exponent != 0.0) {
      phase = std::expm1(ramp.exponent * phase) * ramp.scale;
    }
    value_ = static_cast<float>(start_ + (static_cast<double>(target) - start_) * phase);
  }

  float sampleRate_ = kDefaultSampleRate;
  float sustain_ = 0.5f;
  float value_ = 0.0f;
  float start_ = 0.0f;
  Ramp attack_{0.01f};
  Ramp decay_{0.1f};
  Ramp release_{0.2f};
  int progress_ = 0;
  Stage stage_ = Stage::kIdle;
};

} // namespace rpdspx86
