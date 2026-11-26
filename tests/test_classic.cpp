// Classic engine DSP: cycle repeat/drop shifter (pitch accuracy, clicks, bit-exact transparency).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "dsp/cycle_shifter.h"
#include "pitch/yin.h"

static int failures = 0;
#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
            ++failures;                                                 \
        }                                                               \
    } while (0)

static const double kRate = 48000;
static const double kPi = 3.14159265358979323846;

// Voice-like tone: harmonics with 1/k rolloff and a little vibrato-free buzz.
static std::vector<float> tone(double hz, double seconds, double amp = 0.3) {
    std::vector<float> x(static_cast<std::size_t>(seconds * kRate));
    double phase = 0;
    for (auto& v : x) {
        double s = 0;
        for (int k = 1; k <= 8; ++k) s += std::sin(k * phase) / k;
        v = static_cast<float>(amp * s / 2.0);
        phase += 2 * kPi * hz / kRate;
    }
    return x;
}

// Measure pitch of a segment with a high-resolution YIN at full rate.
static double measureHz(const std::vector<float>& y, std::size_t start) {
    ta::Yin yin(2048, 40, 1200, 0.1f);
    auto e = yin.estimate(&y[start], 0.5f, 0.0f);
    return e.voiced ? kRate / e.periodSamples : 0.0;
}

static double cents(double a, double b) { return 1200.0 * std::log2(a / b); }

static double maxStep(const std::vector<float>& v, std::size_t from) {
    double m = 0;
    for (std::size_t i = from + 1; i < v.size(); ++i) m = std::max(m, (double)std::fabs(v[i] - v[i - 1]));
    return m;
}

// Count samples from `from` on where y[n] != x[n - L] (exact float comparison).
static std::size_t mismatches(const std::vector<float>& x, const std::vector<float>& y, std::size_t L, std::size_t from) {
    std::size_t bad = 0;
    for (std::size_t n = std::max(from, L); n < y.size(); ++n) bad += y[n] != x[n - L];
    return bad;
}

static void shifter_ratio_one_is_a_bit_exact_delay() {
    auto x = tone(220.0, 1.0);
    std::vector<float> y(x.size());
    ta::CycleShifter s(kRate);
    CHECK(s.latency() == 8);
    for (std::size_t i = 0; i < x.size(); ++i) y[i] = s.tick(x[i], 1.0, kRate / 220.0);
    const auto bad = mismatches(x, y, 8, 1000);
    std::printf("  ratio 1: %zu samples differ from x[n-8]\n", bad);
    CHECK(bad == 0);
    CHECK(s.transparent());
}

static void shifter_moves_pitch_by_ratio() {
    for (double hz : {220.0, 90.0}) {
        for (double c : {50.0, -50.0}) {
            const double ratio = std::pow(2.0, c / 1200.0);
            auto x = tone(hz, 1.5);
            std::vector<float> y(x.size());
            ta::CycleShifter s(kRate);
            for (std::size_t i = 0; i < x.size(); ++i) y[i] = s.tick(x[i], ratio, kRate / hz);
            const double expect = hz * ratio;
            const double got = measureHz(y, static_cast<std::size_t>(0.9 * kRate));
            const double err = cents(got, expect);
            std::printf("  %5.1f Hz %+3.0fc -> %.3f Hz (target %.3f, error %+.3f cents)\n", hz, c, got, expect, err);
            CHECK(std::fabs(err) < 2.0);
        }
    }
}

static void shifter_cycle_jumps_do_not_click() {
    // periodError: the detector's period is off by this factor, so jumps land out of
    // phase and only the crossfade keeps the seam smooth.
    for (double periodError : {1.0, 1.03}) {
        for (double hz : {220.0, 90.0}) {
            for (double c : {50.0, -50.0}) {
                const double ratio = std::pow(2.0, c / 1200.0);
                auto x = tone(hz, 1.5);
                std::vector<float> y(x.size());
                ta::CycleShifter s(kRate);
                double maxDelay = 0, minDelay = 1e9;
                for (std::size_t i = 0; i < x.size(); ++i) {
                    y[i] = s.tick(x[i], ratio, periodError * kRate / hz);
                    maxDelay = std::max(maxDelay, s.delay());
                    minDelay = std::min(minDelay, s.delay());
                }
                const double in = maxStep(x, 0), out = maxStep(y, 0);
                std::printf("  %5.1f Hz %+3.0fc period x%.2f: max step out/in %.3f, delay %.1f..%.1f samples (max %.2f ms)\n",
                            hz, c, periodError, out / in, minDelay, maxDelay, 1000.0 * maxDelay / kRate);
                CHECK(out <= 2.0 * in);
                CHECK(minDelay >= 8.0);
                CHECK(maxDelay - minDelay > 0.9 * kRate / hz);  // the run really jumped cycles
            }
        }
    }
}

static void shifter_resyncs_after_correction() {
    auto x = tone(220.0, 1.0);
    std::vector<float> y(x.size());
    ta::CycleShifter s(kRate);
    const double up = std::pow(2.0, 50.0 / 1200.0);
    const std::size_t half = x.size() / 2;
    bool shiftedOnce = false;
    for (std::size_t i = 0; i < x.size(); ++i) {
        y[i] = s.tick(x[i], i < half ? up : 1.0, kRate / 220.0);
        if (i < half && !s.transparent()) shiftedOnce = true;
    }
    const auto bad = mismatches(x, y, 8, x.size() - static_cast<std::size_t>(0.2 * kRate));
    std::printf("  resync: %zu samples differ from x[n-8] in the last 200 ms\n", bad);
    CHECK(shiftedOnce);
    CHECK(bad == 0);
    CHECK(s.transparent());
}

// A correction that hovers around the 0.5 cent threshold can restart in the middle
// of the 5 ms re-sync fade. The fading-out voice must not vanish in one sample.
static void shifter_resync_fade_interrupted_does_not_click() {
    double worst = 0;
    for (double c : {50.0, -50.0}) {
        const double ratio = std::pow(2.0, c / 1200.0);
        for (double startS = 0.20; startS < 0.40; startS += 0.0123) {
            for (int off : {1, 5, 40, 120, 239}) {
                auto x = tone(220.0, 0.7);
                std::vector<float> y(x.size());
                ta::CycleShifter s(kRate);
                // Steady (ratio 1) for 20 ms starts the re-sync fade; it is interrupted `off`
                // samples into the 5 ms fade.
                const auto a = static_cast<std::size_t>(startS * kRate), b = a + 960 + off;
                for (std::size_t i = 0; i < x.size(); ++i)
                    y[i] = s.tick(x[i], (i < a || i >= b) ? ratio : 1.0, kRate / 220.0);
                worst = std::max(worst, maxStep(y, 0) / maxStep(x, 0));
            }
        }
    }
    std::printf("  re-sync fade interrupted: worst max step out/in %.3f\n", worst);
    CHECK(worst <= 2.0);
}

static void shifter_noise_passes_delayed() {
    std::mt19937 rng(11);
    std::normal_distribution<float> g(0.0f, 0.05f);
    // Cold start: pure noise, period 0.
    {
        std::vector<float> x(24000), y(x.size());
        for (auto& v : x) v = g(rng);
        ta::CycleShifter s(kRate);
        for (std::size_t i = 0; i < x.size(); ++i) y[i] = s.tick(x[i], 1.0, 0.0);
        const auto bad = mismatches(x, y, 8, static_cast<std::size_t>(0.025 * kRate));
        std::printf("  noise (cold): %zu samples differ from x[n-8]\n", bad);
        CHECK(bad == 0);
    }
    // After a shifted voiced segment: unvoiced input (period 0) ignores the ratio and
    // re-syncs to the plain delay within 25 ms.
    {
        auto x = tone(220.0, 0.3);
        const std::size_t onset = x.size();
        for (int i = 0; i < 24000; ++i) x.push_back(g(rng));
        std::vector<float> y(x.size());
        ta::CycleShifter s(kRate);
        const double up = std::pow(2.0, 50.0 / 1200.0);
        for (std::size_t i = 0; i < x.size(); ++i) y[i] = s.tick(x[i], up, i < onset ? kRate / 220.0 : 0.0);
        const auto bad = mismatches(x, y, 8, onset + static_cast<std::size_t>(0.025 * kRate));
        std::printf("  noise (after shift): %zu samples differ from x[n-8] 25 ms after onset\n", bad);
        CHECK(bad == 0);
        CHECK(s.transparent());
    }
}

int main() {
    shifter_ratio_one_is_a_bit_exact_delay();
    shifter_moves_pitch_by_ratio();
    shifter_cycle_jumps_do_not_click();
    shifter_resyncs_after_correction();
    shifter_resync_fade_interrupted_does_not_click();
    shifter_noise_passes_delayed();
    if (failures) { std::printf("%d check(s) failed\n", failures); return 1; }
    std::printf("all classic tests passed\n");
    return 0;
}
