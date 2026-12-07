#ifndef ARDUINO

#include <rpdspx86/DSPFunctions.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

constexpr double twoPi = 6.2831853071795864769;

void check(bool ok, const char* message) {
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        std::exit(1);
    }
}

template <std::size_t N>
double toneAmplitude(const std::array<float, N>& samples, double freq) {
    double real = 0.0, imag = 0.0;
    for (std::size_t i = 0; i < N; ++i) {
        const double angle = twoPi * freq * i;
        real += samples[i] * std::cos(angle);
        imag += samples[i] * std::sin(angle);
    }
    return 2.0 * std::sqrt(real * real + imag * imag) / N;
}

void dsfSpectrum() {
    constexpr float inc = 0.15625f, bright = 0.94f;
    float state[2]{};
    std::array<float, 1024> samples{};
    for (float& sample : samples) sample = rpdspx86::osc_dsf(inc, 1.0f, bright, state);
    const double fundamental = toneAmplitude(samples, inc);
    const double alias = toneAmplitude(samples, 1.0 - 4.0 * inc);
    const double t = (0.5 - 3.0 * inc) * 20.0;
    check(std::fabs(fundamental - (1.0 - bright)) < 1e-7, "DSF keeps the fundamental");
    check(std::fabs(toneAmplitude(samples, 3.0 * inc) - fundamental * bright * bright * t * t * (3.0 - 2.0 * t)) < 1e-7,
          "DSF fades the near-Nyquist partial");
    check(alias < 1e-7, "DSF rejects the fourth partial's alias");

    // Independent direct sum, including negative-frequency partials and the
    // low-frequency region where the closed-form path runs.
    for (float step : {-0.5f, -0.203125f, 0.0f, 0.0001f, 0.203125f, 0.5f}) {
        for (float ratio : {-2.25f, 0.0f, 1.375f}) {
            float phases[2] = {0.345f, 0.678f};
            for (int i = 0; i < 16; ++i) {
                const float out = rpdspx86::osc_dsf(step, ratio, bright, phases);
                double expected = 0.0, gain = 1.0 - bright;
                for (int h = 0; h < 360; ++h, gain *= bright) {
                    const double freq = step * (1.0 + h * static_cast<double>(ratio));
                    const double fade = std::max(0.0, std::min(1.0, (0.5 - std::fabs(freq)) * 20.0));
                    expected += gain * fade * fade * (3.0 - 2.0 * fade) *
                                std::sin(twoPi * (phases[0] + h * static_cast<double>(phases[1])));
                }
                check(std::fabs(out - expected) < 1e-7, "DSF matches the band-limited geometric sum");
            }
        }
    }
    std::printf("DSF: fundamental %.8f, fourth-partial alias %.2g\n", fundamental, alias);
}

void filters() {
    for (float sampleRate : {8000.0f, 44100.0f, 48000.0f, 96000.0f, 192000.0f}) {
        auto coeff = rpdspx86::make_filt_vowel_coefficients(2.0f, sampleRate);
        coeff.first = 0.0f;  // Measure the upper formant by itself.
        const double formant = (0.223f * 48000.0) / (twoPi * sampleRate);
        for (double scale : {0.75, 1.0, 1.25}) {
            const double freq = formant * scale;
            float state[4]{};
            std::array<float, 4096> samples{};
            for (int i = 0; i < 8192; ++i) {
                const float x = static_cast<float>(0.01 * std::sin(twoPi * freq * i));
                const float y = rpdspx86::filt_vowel(x, coeff, state);
                if (i >= 4096) samples[i - 4096] = y;
            }
            const double amp = toneAmplitude(samples, freq);
            if (scale == 1.0) check(std::fabs(amp - 0.0875) < 0.001, "vowel keeps its formant at each sample rate");
            else check(amp < 0.018, "vowel formant is selective");
        }
    }

    for (float w : {0.01f, 0.5f, 1.6f, 2.8f, 0.99f * rpdspx86::kPi}) {
        for (float res : {0.0f, 0.5f, 0.99f, 1.0f}) {
            for (float x : {-10.0f, -0.21f, 0.0f, 0.77f, 10.0f}) {
                float state[2] = {0.23f, -0.15f};
                const double g = std::tan(0.5 * w);
                const double rhs = state[0] + g * (static_cast<double>(x) - state[1]);
                // Bisection is independent of the production Newton solve.
                double lo = -20.0, hi = 20.0;
                for (int i = 0; i < 64; ++i) {
                    const double bp = (lo + hi) * 0.5;
                    const double lhs = (1.0 + g * g) * bp + 2.0 * g * (1.0 - res) * std::tanh(bp);
                    if (lhs < rhs) lo = bp;
                    else hi = bp;
                }
                const double bp = (lo + hi) * 0.5;
                const double lp = state[1] + g * bp;
                const double bpMemory = 2.0 * bp - state[0];
                const double lpMemory = 2.0 * lp - state[1];
                const float out = rpdspx86::filt_diodesvf(x, w, res, state);
                check(std::fabs(out - lp) < 1e-6 && std::fabs(state[0] - bpMemory) < 1e-6 &&
                      std::fabs(state[1] - lpMemory) < 2e-6, "diode SVF solves the nonlinear feedback loop");
            }
        }
    }

    constexpr float w = 1.15f;
    constexpr double freq = w / twoPi;
    float string[3]{}, guitar[4]{};
    std::array<float, 4096> stringOut{}, guitarWet{};
    for (int i = 0; i < 8192; ++i) {
        const float x = static_cast<float>(0.001 * std::sin(twoPi * freq * i));
        const float y = rpdspx86::res_tension(x, w, 0.025f, 0.0f, string);
        const float wet = rpdspx86::gtr_feedback(x, w, 0.0f, guitar) - x;
        if (i >= 4096) {
            stringOut[i - 4096] = y;
            guitarWet[i - 4096] = wet;
        }
    }
    check(std::fabs(toneAmplitude(stringOut, freq) - 0.04) < 1e-4, "string resonates at its requested pitch");
    check(std::fabs(toneAmplitude(guitarWet, freq) - 0.01) < 1e-4, "guitar feedback filter resonates at its requested pitch");
}

void fractionalDelays() {
    float ring[32]{}, tape[4]{};
    std::array<float, 1024> samples{};
    for (int i = 0; i < 1056; ++i) {
        constexpr float quarterRateSine[] = {0.0f, 1.0f, 0.0f, -1.0f};
        const float y = rpdspx86::delay_tape(quarterRateSine[i % 4], ring, 32, 7.5f, 0.0f, 0.0f, tape);
        if (i >= 32) samples[i - 32] = y;
    }
    const double amp = toneAmplitude(samples, 0.25);
    check(std::fabs(amp - 0.8838834765) < 1e-7, "cubic tape delay retains more treble than linear");

    float smallRing[4]{}, smallTape[4]{};
    float x = 1.0f;
    for (float expected : {0.0f, 0.75f, 0.25f, 0.0f, 0.0f, 0.0f}) {
        check(rpdspx86::delay_tape(x, smallRing, 4, 1.25f, 0.0f, 0.0f, smallTape) == expected,
              "short tape reads history only, including across wrap");
        x = 0.0f;
    }

    // Fill the ring with a cubic in sample age: this exercises the actual
    // diffuse/cloud readers and both sides of the write-index wrap.
    for (int wp : {0, 1, 31}) {
        for (int age = 0; age < 32; ++age) ring[(wp - age + 32) % 32] = static_cast<float>(age * age * age);
        float diffuse[1] = {static_cast<float>(wp)};
        constexpr float size = 0.004f;
        constexpr int offsets[] = {241, 563, 1181, 1979};
        constexpr double gains[] = {0.45, -0.38, 0.31, -0.26};
        double expected = 0.0;
        for (int i = 0; i < 4; ++i) {
            const double age = 1.0 + offsets[i] * static_cast<double>(size);
            expected += gains[i] * age * age * age;
        }
        check(std::fabs(rpdspx86::fx_diffuse(0.0f, ring, 32, size, 1.0f, diffuse) - expected) < 3e-5,
              "diffuser preserves fractional positions at the ring seam");

        float cloud[4] = {static_cast<float>(wp), 2.5f, 3.5f, 4.5f};
        uint32_t rng = 0;
        const float out = rpdspx86::gran_cloud(0.0f, ring, 32, 0.0f, &rng, cloud);
        expected = 0.0;
        for (int i = 1; i <= 3; ++i) {
            const double age = cloud[i];
            expected += age * age * age / std::sqrt(3.0);
        }
        check(std::fabs(out - expected) < 2e-5, "cloud taps use cubic reads");
    }

    float minimumRing[4]{}, cloud[4]{};
    uint32_t rng = 0;
    check(rpdspx86::gran_cloud(1.0f, minimumRing, 4, 0.0f, &rng, cloud) == 0.0f, "cloud has no direct feedthrough");
    check(rpdspx86::gran_cloud(0.0f, minimumRing, 4, 0.0f, &rng, cloud) == 0.0f, "cloud starts with two samples of lag");
    check(std::fabs(rpdspx86::gran_cloud(0.0f, minimumRing, 4, 0.0f, &rng, cloud) - std::sqrt(3.0)) < 1e-6,
          "minimum cloud ring returns the integer tap exactly");
    std::printf("Tape: half-sample delay amplitude at fs/4 %.6f (linear reference %.6f)\n", amp, std::sqrt(0.5));
}

void phaseAndChaos() {
    constexpr float edge = 0x1.fffffep-1f;
    float nearWrap[3] = {edge, 0.25f, 1.0f};
    rpdspx86::osc_revsync(0x1p-25f, 1.0f, nearWrap);
    check(nearWrap[0] == edge && nearWrap[2] == 1.0f, "reverse sync does not lose the master edge to rounding");
    for (float inc : {-0.25f, 0.25f}) {
        float sync[3] = {inc > 0.0f ? 0.9375f : 0.0625f, 0.5f, 1.0f};
        rpdspx86::osc_revsync(inc, 2.0f, sync);
        check(sync[2] == -1.0f && sync[1] == 0.5f - inc, "reverse sync splits travel at the master edge");
    }

    constexpr double input = 128.0 / 1024.0;
    constexpr float shift = 13.0f / 1024.0f;
    const auto coeff = rpdspx86::make_fx_freqshift_coefficients(shift);
    float prepared[35]{}, raw[35]{};
    std::array<float, 1024> samples{};
    for (int i = 0; i < 8192; ++i) {
        const float x = static_cast<float>(std::sin(twoPi * input * i));
        const float y = rpdspx86::fx_freqshift(x, coeff, prepared);
        check(std::fabs(y - rpdspx86::fx_freqshift(x, shift, raw)) < 1e-7, "frequency-shift paths agree");
        if (i >= 7168) samples[i - 7168] = y;
    }
    check(toneAmplitude(samples, input - shift) > 0.99 && toneAmplitude(samples, input + shift) < 0.01,
          "positive frequency rotation shifts down without a strong mirror");

    float lorenz[4]{};
    check(rpdspx86::chaos_lorenz(0.0f, lorenz) == 0.0f, "Lorenz pause does not seed or advance the attractor");
    constexpr double dt = 0.00001;
    double x = 0.01, y = 0.0, z = 0.0;
    for (int i = 0; i < 1000; ++i) {
        const double a = 10.0 * (y - x), b = x * (28.0 - z) - y, c = x * y - (8.0 / 3.0) * z;
        const double mx = x + 0.5 * dt * a, my = y + 0.5 * dt * b, mz = z + 0.5 * dt * c;
        x += dt * 10.0 * (my - mx);
        y += dt * (mx * (28.0 - mz) - my);
        z += dt * (mx * my - (8.0 / 3.0) * mz);
    }
    rpdspx86::chaos_lorenz(0.01f, lorenz);
    check(std::fabs(lorenz[0] - x) < 1e-7 && std::fabs(lorenz[1] - y) < 1e-7 && std::fabs(lorenz[2] - z) < 1e-7,
          "Lorenz RK4 agrees with a fine-step midpoint reference");
    for (int i = 0; i < 96000; ++i) {
        const float out = rpdspx86::chaos_lorenz(1.0f, lorenz);
        check(std::fabs(out) <= 1.5f && std::fabs(lorenz[0]) < 40.0f && std::fabs(lorenz[2]) < 65.0f,
              "Lorenz stays bounded at its maximum integration step");
    }
}

}  // namespace

int main() {
    dsfSpectrum();
    filters();
    fractionalDelays();
    phaseAndChaos();
    std::puts("PASS DSP recipes");
}

#endif
