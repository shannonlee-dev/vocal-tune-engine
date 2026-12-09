// Classic engine DSP: cycle repeat/drop shifter (pitch accuracy, clicks, bit-exact transparency)
// and ClassicTune (detector, target selection, retune smoothing).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <utility>
#include <vector>

#include "api/ta_tune.h"
#include "dsp/classic_tune.h"
#include "dsp/cycle_shifter.h"
#include "dsp/engine_switch.h"
#include "dsp/vocal_chain.h"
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

// ---------------------------------------------------------------------------------------
// ClassicTune

// Voice-like tone whose frequency follows hz(t) (phase-continuous).
static std::vector<float> fmTone(const std::function<double(double)>& hz, double seconds, double amp = 0.3) {
    std::vector<float> x(static_cast<std::size_t>(seconds * kRate));
    double phase = 0;
    for (std::size_t i = 0; i < x.size(); ++i) {
        double s = 0;
        for (int k = 1; k <= 8; ++k) s += std::sin(k * phase) / k;
        x[i] = static_cast<float>(amp * s / 2.0);
        phase += 2 * kPi * hz(static_cast<double>(i) / kRate) / kRate;
    }
    return x;
}

// Short-window pitch measurement: YIN over `window` samples centred on `center`.
static double pitchAt(const std::vector<float>& y, std::size_t center, std::size_t window) {
    const std::size_t maxTau = 700;
    ta::Yin yin(window, 40, maxTau, 0.1f);
    const std::size_t first = center - window / 2;  // first sample of the compared window
    auto e = yin.estimate(&y[first - maxTau - 1], 0.5f, 0.0f);
    return e.voiced ? kRate / e.periodSamples : 0.0;
}

static double semis(double hz, double c) { return hz * std::pow(2.0, c / 1200.0); }

static ta::ClassicParams classic(float retuneMs, float humanize = 0, float flex = 0, float hyst = 3,
                                 bool ignoreVibrato = false) {
    ta::ClassicParams p;
    p.retuneMs = retuneMs;
    p.humanize = humanize;
    p.flex = flex;
    p.hysteresisCents = hyst;
    p.ignoreVibrato = ignoreVibrato;
    return p;
}

// Runs the tuner one sample at a time, recording the correction (cents) and targetHz.
struct ClassicRun {
    std::vector<float> y;
    std::vector<double> corr, target, detected;
    std::vector<char> voiced;
    std::size_t firstVoiced = 0;
};
static ClassicRun runClassic(ta::ClassicTune& t, const std::vector<float>& x,
                             const std::function<void(std::size_t)>& at = nullptr) {
    ClassicRun r;
    r.y.resize(x.size());
    r.corr.resize(x.size());
    r.target.resize(x.size());
    r.detected.resize(x.size());
    r.voiced.resize(x.size());
    r.firstVoiced = x.size();
    for (std::size_t i = 0; i < x.size(); ++i) {
        if (at) at(i);
        t.process(&x[i], &r.y[i], 1);
        r.corr[i] = t.correctionCents();
        r.target[i] = t.state().targetHz;
        r.detected[i] = t.state().detectedHz;
        r.voiced[i] = t.state().voiced;
        if (r.voiced[i] && r.firstVoiced == x.size()) r.firstVoiced = i;
    }
    return r;
}

// Number of times the (voiced) target note changes.
static int targetFlips(const ClassicRun& r) {
    int flips = 0;
    double last = 0;
    for (std::size_t i = 0; i < r.target.size(); ++i) {
        if (!r.voiced[i] || r.target[i] <= 0) continue;
        if (last > 0 && r.target[i] != last) ++flips;
        last = r.target[i];
    }
    return flips;
}

static bool allFinite(const std::vector<float>& v) {
    for (float f : v) if (!std::isfinite(f)) return false;
    return true;
}

static void classic_detects_pitch() {
    for (double hz : {98.0, 220.0, 660.0}) {
        auto x = tone(hz, 1.0);
        ta::ClassicTune t(kRate);
        CHECK(t.latency() == 8);
        auto r = runClassic(t, x);
        const auto from = static_cast<std::size_t>(0.3 * kRate);
        double worst = 0;
        bool allVoiced = true;
        for (std::size_t i = from; i < x.size(); ++i) {
            allVoiced = allVoiced && r.voiced[i];
            if (r.voiced[i]) worst = std::max(worst, std::fabs(cents(r.detected[i], hz)));
        }
        std::printf("  %5.1f Hz: first tracked after %.1f ms, detectedHz error after 0.3 s <= %.3f cents\n", hz,
                    1000.0 * r.firstVoiced / kRate, worst);
        CHECK(allVoiced);
        CHECK(worst < 5.0);
        if (hz == 220.0) {  // A3 exactly: no correction, the output is the plain delay
            const auto bad = mismatches(x, r.y, 8, static_cast<std::size_t>(0.5 * kRate));
            std::printf("  220 Hz in tune: %zu samples differ from x[n-8] after 0.5 s\n", bad);
            CHECK(bad == 0);
        }
    }
}

static void classic_retune_law() {
    const double inHz = semis(220.0, -30.0);  // 30 cents flat of A3
    auto x = tone(inHz, 1.0);
    {
        ta::ClassicTune t(kRate);
        t.setParams(classic(20));
        auto r = runClassic(t, x);
        const std::size_t at = r.firstVoiced + static_cast<std::size_t>(0.040 * kRate);
        const double internal = r.corr[at] / 30.0;
        const double outFrac = cents(pitchAt(r.y, at, 480), inHz) / 30.0;
        const double settled = cents(measureHz(r.y, static_cast<std::size_t>(0.5 * kRate)), 220.0);
        std::printf("  tau 20: tracked at %.1f ms; 40 ms later correction %.1f%% (internal), %.1f%% (output, 10 ms window); "
                    "settled %+.2f cents from A3\n",
                    1000.0 * r.firstVoiced / kRate, 100 * internal, 100 * outFrac, settled);
        CHECK(internal >= 0.80 && internal <= 0.90);
        CHECK(outFrac >= 0.80 && outFrac <= 0.90);
        CHECK(std::fabs(settled) < 3.0);
    }
    {
        ta::ClassicTune t(kRate);
        t.setParams(classic(0));
        auto r = runClassic(t, x);
        const auto P = static_cast<std::size_t>(kRate / inHz);
        const double first = r.corr[r.firstVoiced], onePeriod = r.corr[r.firstVoiced + P];
        // Window of 3 periods starting one period after the note is first tracked.
        const double out = cents(pitchAt(r.y, r.firstVoiced + P + 3 * P / 2, 3 * P), 220.0);
        std::printf("  tau 0: correction %.2f cents when first tracked, %.2f cents one period later (target 30); "
                    "output from then on %+.2f cents from A3\n",
                    first, onePeriod, out);
        CHECK(std::fabs(onePeriod - 30.0) < 3.0);
        CHECK(std::fabs(out) < 3.0);
    }
}

// Output vibrato depth relative to the input: amplitude of the 5.5 Hz component of the
// short-window pitch track (in cents) over 11 whole cycles.
static double vibratoAmp(const std::vector<float>& y, double rateHz) {
    const double t0 = 0.5, t1 = t0 + 11.0 / rateHz;
    double a = 0, b = 0;
    int n = 0;
    for (double t = t0; t < t1; t += 0.0025) {
        const double hz = pitchAt(y, static_cast<std::size_t>(t * kRate), 480);
        if (hz <= 0) continue;
        const double c = cents(hz, 220.0);
        a += c * std::cos(2 * kPi * rateHz * t);
        b += c * std::sin(2 * kPi * rateHz * t);
        ++n;
    }
    return 2.0 * std::hypot(a, b) / n;
}

static ClassicRun vibratoRun(const ta::ClassicParams& p, double centerCents, double depthCents,
                             std::vector<float>* input = nullptr) {
    auto x = fmTone([&](double t) { return semis(220.0, centerCents + depthCents * std::sin(2 * kPi * 5.5 * t)); }, 3.0);
    ta::ClassicTune t(kRate);
    t.setParams(p);
    auto r = runClassic(t, x);
    if (input) *input = x;
    return r;
}

static void classic_vibrato_passthrough() {
    for (float tau : {20.0f, 35.0f}) {
        std::vector<float> x;
        auto r = vibratoRun(classic(tau, 0, 0, 12, true), 0.0, 40.0, &x);
        const double depth = vibratoAmp(r.y, 5.5) / vibratoAmp(x, 5.5);
        const int flips = targetFlips(r);
        std::printf("  +-40c 5.5 Hz vibrato, ignore on, tau %2.0f: output depth %.1f%% of input, target changes %d\n",
                    tau, 100 * depth, flips);
        if (tau == 20.0f) CHECK(depth >= 0.45 && depth <= 0.70);
        else CHECK(depth >= 0.65 && depth <= 0.90);
        CHECK(flips == 0);
    }
    // Contrast: vibrato centred 25c sharp swings past the A3/A#3 boundary. Targeting on the
    // raw pitch flips notes; with "ignore vibrato" the note centre stays on A3.
    const int rawFlips = targetFlips(vibratoRun(classic(20, 0, 0, 12, false), 25.0, 40.0));
    const int centreFlips = targetFlips(vibratoRun(classic(20, 0, 0, 12, true), 25.0, 40.0));
    std::printf("  vibrato centred +25c: target changes %d (ignore off), %d (ignore on)\n", rawFlips, centreFlips);
    CHECK(rawFlips > 0);
    CHECK(centreFlips == 0);
}

// Legato note changes with "ignore vibrato" (the VER2 presets): the note centre is a 3 Hz
// low-pass, so on its own it needs ~110 ms to cross to the new note while the correction
// pulls the voice back toward the old one. A raw pitch far past any vibrato swing is a
// note change: the new note must be targeted within a few analyses of the glide.
static void classic_ignore_vibrato_follows_legato_steps() {
    struct Preset { const char* name; ta::ClassicParams p; } presets[] = {
        {"VER2 ON ", classic(35, 30, 30, 12, true)},
        {"VER2 MAX", classic(20, 20, 20, 12, true)},
    };
    for (int keyed = 0; keyed < 2; ++keyed) {
        const double step = keyed ? 200.0 : 100.0;  // C major: A3 -> B3; chromatic: A3 -> A#3
        auto x = fmTone([&](double t) { return semis(220.0, t < 0.6 ? 0.0 : (t < 0.62 ? step * (t - 0.6) / 0.02 : step)); },
                        1.2);
        for (auto& pr : presets) {
            ta::ClassicTune t(kRate);
            t.setParams(pr.p);
            if (keyed) t.setKey(0, false);
            auto r = runClassic(t, x);
            const auto glideEnd = static_cast<std::size_t>(0.62 * kRate);
            // Switch: the target stops being the old note (the new note, or 0 while Flex
            // leaves the new note alone); `onNew`: the new note is first reported.
            std::size_t sw = 0, onNew = 0;
            for (std::size_t i = static_cast<std::size_t>(0.6 * kRate); i < x.size() && !onNew; ++i) {
                if (!sw && r.voiced[i] && std::fabs(r.target[i] - 220.0) > 1.0) sw = i;
                if (r.target[i] > semis(220.0, 50.0)) onNew = i;
            }
            // The input sits exactly on the new note after the glide, so any correction
            // there drags the voice off it (the bug pulled it 30-70c back to the old note).
            double worstCorr = 0;
            for (std::size_t i = glideEnd + static_cast<std::size_t>(0.010 * kRate); i < glideEnd + static_cast<std::size_t>(0.110 * kRate); ++i)
                worstCorr = std::max(worstCorr, std::fabs(r.corr[i]));
            double worstOut = 0;
            std::printf("  %s %s +%3.0fc legato: target leaves the old note %.1f ms after the glide starts (new note "
                        "from %.1f ms); correction 10-110 ms after the glide <= %.1fc; output (c re A3)",
                        pr.name, keyed ? "C major  " : "chromatic", step, sw ? 1000.0 * (sw / kRate - 0.6) : -1.0,
                        onNew ? 1000.0 * (onNew / kRate - 0.6) : -1.0, worstCorr);
            for (int ms : {30, 50}) {
                const double o = cents(pitchAt(r.y, glideEnd + static_cast<std::size_t>(ms * kRate / 1000), 480), 220.0);
                std::printf(" +%dms %+.0f", ms, o);
                worstOut = std::max(worstOut, std::fabs(o - step));
            }
            std::printf("\n");
            CHECK(sw > 0 && sw < static_cast<std::size_t>(0.63 * kRate));
            CHECK(worstCorr <= 10.0);
            CHECK(worstOut <= 10.0);
        }
    }
}

// Wide vibrato (+-60c) sung off-centre with "ignore vibrato" (the VER2 presets): every
// half cycle the raw pitch swings more than the note-change threshold (75c) from the held
// note, but it stays near the vibrato centre, so it is not a legato step. The note-change
// escape must not restart the centre there: that flipped the target every half cycle and
// left the output ~30c sharp with the vibrato squashed.
static void classic_ignore_vibrato_survives_wide_offcentre_vibrato() {
    struct Preset { const char* name; ta::ClassicParams p; } presets[] = {
        {"VER2 ON ", classic(35, 30, 30, 12, true)},
        {"VER2 MAX", classic(20, 20, 20, 12, true)},
    };
    for (double centre : {20.0, 25.0}) {
        for (auto& pr : presets) {
            CHECK(pr.p.eps == 0.10f);
            auto r = vibratoRun(pr.p, centre, 60.0);  // chromatic, 3 s, 5.5 Hz
            int flips = 0;
            double last = 0;
            for (std::size_t i = static_cast<std::size_t>(0.5 * kRate); i < r.target.size(); ++i) {
                if (!r.voiced[i] || r.target[i] <= 0) continue;
                if (last > 0 && r.target[i] != last) ++flips;
                last = r.target[i];
            }
            // Output pitch centre (c re A3) over 13 whole vibrato cycles from 0.5 s.
            const double t0 = 0.5, t1 = t0 + 13.0 / 5.5;
            double sum = 0, lo = 1e9, hi = -1e9;
            int n = 0;
            for (double t = t0; t < t1; t += 0.0025) {
                const double hz = pitchAt(r.y, static_cast<std::size_t>(t * kRate), 480);
                if (hz <= 0) continue;
                const double c = cents(hz, 220.0);
                sum += c;
                lo = std::min(lo, c);
                hi = std::max(hi, c);
                ++n;
            }
            const double mean = n ? sum / n : 1e9;
            std::printf("  %s +-60c vibrato centred %+.0fc: target changes after 0.5 s %d; output centre %+.1fc "
                        "(range %+.0f..%+.0fc)\n",
                        pr.name, centre, flips, mean, lo, hi);
            CHECK(flips == 0);
            CHECK(std::fabs(mean) <= 10.0);
        }
    }
}

// Cuts short gaps into x: silence and noise alternately, each `ms` long, at the given times.
static void cutGaps(std::vector<float>& x, std::initializer_list<double> at, double ms) {
    std::mt19937 rng(17);
    std::uniform_real_distribution<float> u(-0.05f, 0.05f);
    int k = 0;
    for (double t : at) {
        const auto a = static_cast<std::size_t>(t * kRate), b = a + static_cast<std::size_t>(ms * kRate / 1000);
        for (std::size_t i = a; i < b && i < x.size(); ++i) x[i] = k % 2 ? u(rng) : 0.0f;
        ++k;
    }
}

// Real singing makes the detector fail for 5-20 ms many times a second (a rough cycle, a
// consonant). A short failure inside a note must not ramp the correction away or restart
// the note: correction, note, vibrato centre and Humanize's hold survive it. A real note
// end still releases the correction.
static void classic_short_dropouts_keep_the_note() {
    {  // Correction survives 5 and 8 ms gaps; the note end still releases it.
        const double inHz = semis(220.0, -30.0);
        auto x = tone(inHz, 1.0);
        cutGaps(x, {0.40, 0.60}, 5.0);
        cutGaps(x, {0.70, 0.80}, 8.0);
        x.resize(x.size() + static_cast<std::size_t>(0.2 * kRate), 0.0f);
        ta::ClassicTune t(kRate);
        t.setParams(classic(20));
        auto r = runClassic(t, x);
        double minCorr = 1e9;
        bool allVoiced = true;
        for (double g : {0.40, 0.60, 0.70, 0.80}) {
            for (std::size_t i = static_cast<std::size_t>(g * kRate); i < static_cast<std::size_t>((g + 0.04) * kRate); ++i) {
                minCorr = std::min(minCorr, r.corr[i]);
                allVoiced = allVoiced && r.voiced[i];
            }
        }
        const auto end = static_cast<std::size_t>(1.0 * kRate), after = end + static_cast<std::size_t>(0.035 * kRate);
        std::printf("  5/8 ms gaps in a 30c-flat note: correction stays >= %.1fc (target 30), voiced throughout %s; "
                    "35 ms after the note ends: correction %.1fc, voiced %s\n",
                    minCorr, allVoiced ? "yes" : "no", r.corr[after], r.voiced[after] ? "yes" : "no");
        CHECK(minCorr >= 25.0);
        CHECK(allVoiced);
        CHECK(r.corr[after] == 0.0 && !r.voiced[after]);
    }
    {  // Humanize's 200 ms hold survives a gap 100 ms before a step.
        auto x = fmTone([](double t) { return semis(220.0, t < 1.0 ? -30.0 : -10.0); }, 1.6);
        cutGaps(x, {0.90}, 5.0);
        const auto step = static_cast<std::size_t>(1.0 * kRate);
        double resid[2] = {};
        for (int h = 0; h < 2; ++h) {
            ta::ClassicTune t(kRate);
            t.setParams(classic(20, h ? 30.0f : 0.0f));
            auto r = runClassic(t, x);
            resid[h] = cents(pitchAt(r.y, step + static_cast<std::size_t>(0.040 * kRate), 480), 220.0);
        }
        std::printf("  gap 100 ms before a +20c step: 40 ms after the step %+.1fc (H 0) vs %+.1fc (H 30) from A3\n",
                    resid[0], resid[1]);
        CHECK(resid[1] > resid[0] + 4.0);
    }
    {  // The vibrato centre survives: vibrato centred +25c with gaps every 250 ms.
        auto x = fmTone([](double t) { return semis(220.0, 25.0 + 40.0 * std::sin(2 * kPi * 5.5 * t)); }, 3.0);
        cutGaps(x, {0.50, 0.75, 1.00, 1.25, 1.50, 1.75, 2.00, 2.25, 2.50, 2.75}, 5.0);
        ta::ClassicTune t(kRate);
        t.setParams(classic(20, 0, 0, 12, true));
        const int flips = targetFlips(runClassic(t, x));
        std::printf("  vibrato centred +25c, ignore on, 5 ms gaps every 250 ms: target changes %d\n", flips);
        CHECK(flips == 0);
    }
}

static void classic_hard_vibrato_flips() {
    // +-60c around the midpoint between A3 and A#3, tau 0, no vibrato ignoring: the
    // target follows the raw pitch across the boundary (the intended instant-retune warble).
    auto r = vibratoRun(classic(0, 0, 0, 3, false), 50.0, 60.0);
    double lo = 1e9, hi = 0;
    for (std::size_t i = 0; i < r.target.size(); ++i)
        if (r.voiced[i]) { lo = std::min(lo, r.target[i]); hi = std::max(hi, r.target[i]); }
    const int flips = targetFlips(r);
    std::printf("  +-60c vibrato between A3 and A#3, tau 0: target changes %d (%.2f .. %.2f Hz)\n", flips, lo, hi);
    CHECK(flips >= 5);
    CHECK(std::fabs(cents(lo, 220.0)) < 0.1 && std::fabs(cents(hi, semis(220.0, 100))) < 0.1);
}

static void classic_flex_leaves_far_notes() {
    for (double off : {45.0, 15.0}) {
        const double inHz = semis(220.0, off);
        auto x = tone(inHz, 1.5);
        std::vector<float> y(x.size());
        ta::ClassicTune t(kRate);
        t.setParams(classic(20, 0, 30));
        t.process(x.data(), y.data(), x.size());
        const auto at = static_cast<std::size_t>(1.0 * kRate);
        const double out = measureHz(y, at), in = measureHz(x, at);
        // state().targetHz is the note actually applied: 0 while flex leaves the note alone.
        const auto& st = t.state();
        std::printf("  flex 30, %2.0fc sharp: output %+.2f cents from input, %+.2f cents from A3; voiced %d, targetHz %.2f\n",
                    off, cents(out, in), cents(out, 220.0), st.voiced, st.targetHz);
        CHECK(st.voiced && st.detectedHz > 0);
        if (off == 45.0) {
            CHECK(std::fabs(cents(out, in)) < 3.0);
            CHECK(st.targetHz == 0.0f);
        } else {
            CHECK(std::fabs(cents(out, 220.0)) < 3.0);
            CHECK(std::fabs(cents(st.targetHz, 220.0)) < 0.1);
        }
    }
}

static void classic_humanize_slows_long_notes() {
    // 2 s held note, 30c flat for 1 s, then a +20c step (10c flat): the target stays A3.
    auto x = fmTone([](double t) { return semis(220.0, t < 1.0 ? -30.0 : -10.0); }, 2.0);
    const auto step = static_cast<std::size_t>(1.0 * kRate);
    double resid[2][2] = {};
    double settle[2] = {};
    for (int h = 0; h < 2; ++h) {
        ta::ClassicTune t(kRate);
        t.setParams(classic(20, h ? 30.0f : 0.0f));
        auto r = runClassic(t, x);
        resid[h][0] = cents(pitchAt(r.y, step + static_cast<std::size_t>(0.040 * kRate), 480), 220.0);
        resid[h][1] = cents(pitchAt(r.y, step + static_cast<std::size_t>(0.500 * kRate), 480), 220.0);
        // Settling: first 2.5 ms point after which the output stays within 2c of A3.
        settle[h] = 0;
        for (double dt = 0.3; dt >= 0; dt -= 0.0025) {
            const double c = cents(pitchAt(r.y, step + static_cast<std::size_t>(dt * kRate), 480), 220.0);
            if (std::fabs(c) > 2.0) { settle[h] = dt + 0.0025; break; }
        }
    }
    std::printf("  2 s note, +20c step at 1 s: 40 ms after the step %+.1fc (H 0) vs %+.1fc (H 30) from A3; "
                "settled within 2c after %.1f ms vs %.1f ms; 500 ms after %+.2fc vs %+.2fc\n",
                resid[0][0], resid[1][0], 1000 * settle[0], 1000 * settle[1], resid[0][1], resid[1][1]);
    CHECK(resid[1][0] > resid[0][0] + 4.0);
    CHECK(settle[1] > settle[0] + 0.030);
    CHECK(std::fabs(resid[0][1]) < 2.0 && std::fabs(resid[1][1]) < 2.0);

    // 150 ms note (30c flat) between silences: humanize never engages.
    const double inHz = semis(220.0, -30.0);
    auto n = fmTone([&](double) { return inHz; }, 0.15);
    std::vector<float> s(static_cast<std::size_t>(0.2 * kRate), 0.0f);
    s.insert(s.end(), n.begin(), n.end());
    s.resize(s.size() + static_cast<std::size_t>(0.2 * kRate), 0.0f);
    double out[2] = {};
    std::vector<float> ys[2];
    for (int h = 0; h < 2; ++h) {
        ta::ClassicTune t(kRate);
        t.setParams(classic(20, h ? 30.0f : 0.0f));
        ys[h].resize(s.size());
        t.process(s.data(), ys[h].data(), s.size());
        out[h] = cents(pitchAt(ys[h], static_cast<std::size_t>(0.32 * kRate), 1920), 220.0);
    }
    double maxDiff = 0;
    for (std::size_t i = 0; i < s.size(); ++i) maxDiff = std::max(maxDiff, (double)std::fabs(ys[0][i] - ys[1][i]));
    std::printf("  150 ms note: output %+.2fc (H 0) vs %+.2fc (H 30) from A3, max sample difference %.2e\n", out[0],
                out[1], maxDiff);
    CHECK(std::fabs(out[0] - out[1]) <= 1.0);
}

static void classic_key_change_moves_smoothly() {
    // A3 + 20c held. C major -> A3 (-20c); at 1 s switch to B major (no A): A#3 (+80c).
    const double inHz = semis(220.0, 20.0);
    auto x = tone(inHz, 2.0);
    const auto change = static_cast<std::size_t>(1.0 * kRate);
    ta::ClassicTune t(kRate);
    t.setParams(classic(20));
    t.setKey(0, false);
    CHECK(t.keyTonic() == 0);
    auto r = runClassic(t, x, [&](std::size_t i) { if (i == change) t.setKey(11, false); });
    CHECK(t.keyTonic() == 11);
    double maxJump = 0;
    for (std::size_t i = 1; i < x.size(); ++i) maxJump = std::max(maxJump, std::fabs(r.corr[i] - r.corr[i - 1]));
    const double before = r.target[change - 1], after = r.target[x.size() - 1];
    const double mid = r.corr[change + static_cast<std::size_t>(0.020 * kRate)];  // one tau later
    const double out = cents(measureHz(r.y, static_cast<std::size_t>(1.5 * kRate)), semis(220.0, 100));
    const double click = maxStep(r.y, 0) / maxStep(x, 0);
    std::printf("  key C -> B: target %.2f -> %.2f Hz, correction 20 ms after %+.1fc (from -20 to +80), "
                "largest per-sample correction step %.3fc, output %+.2fc from A#3, max step out/in %.3f\n",
                before, after, mid, maxJump, out, click);
    CHECK(std::fabs(cents(before, 220.0)) < 0.1);
    CHECK(std::fabs(cents(after, semis(220.0, 100))) < 0.1);
    CHECK(mid > 20.0 && mid < 60.0);
    CHECK(maxJump <= 10.0);
    CHECK(std::fabs(out) < 3.0);
    CHECK(click <= 2.0);
    t.setKey(-1, false);
    CHECK(t.keyTonic() == -1);
    t.setKey(9, true);  // A minor = C major's notes
    CHECK(t.keyTonic() == 0);
}

// Out-of-key mode: D#4 + 10c held in E minor stays D#; strict goes to E. A quick D -> E
// glide never targets D#.
static void classic_out_of_key_mode() {
    const double dSharp = 440.0 * std::pow(2.0, -6.0 / 12), e4 = 440.0 * std::pow(2.0, -5.0 / 12);
    auto x = tone(semis(dSharp, 10), 1.0);
    double ends[2];
    for (int loose = 0; loose < 2; ++loose) {
        ta::ClassicTune t(kRate);
        t.setParams(classic(20));
        t.setKey(4, true);
        t.setOutOfKey(loose != 0);
        auto r = runClassic(t, x);
        ends[loose] = r.target[x.size() - 1];
    }
    std::vector<float> g;
    double phase = 0;
    auto sing = [&](double from, double to, double seconds) {
        const std::size_t n = static_cast<std::size_t>(seconds * kRate);
        for (std::size_t i = 0; i < n; ++i) {
            const double m = from + (to - from) * i / n;
            g.push_back(static_cast<float>(0.15 * std::sin(phase)));
            phase += 2 * kPi * 440.0 * std::pow(2.0, (m - 69) / 12) / kRate;
        }
    };
    sing(62, 62, 0.4);
    sing(62, 64, 0.1);
    sing(64, 64, 0.4);
    ta::ClassicTune t(kRate);
    t.setParams(classic(20));
    t.setKey(4, true);
    t.setOutOfKey(true);
    auto r = runClassic(t, g);
    bool targetedDSharp = false;
    for (double hz : r.target) targetedDSharp |= hz > 0 && std::fabs(cents(hz, dSharp)) < 1.0;
    std::printf("  out of key: D#+10c in E minor target strict %+.1fc from E, loose %+.1fc from D#; "
                "quick glide %s D#\n", cents(ends[0], e4), cents(ends[1], dSharp),
                targetedDSharp ? "TARGETED" : "never targeted");
    CHECK(std::fabs(cents(ends[0], e4)) < 0.1);
    CHECK(std::fabs(cents(ends[1], dSharp)) < 0.1);
    CHECK(!targetedDSharp);
}

static void classic_out_of_range_is_safe() {
    std::mt19937 rng(5);
    std::normal_distribution<float> g(0.0f, 0.05f);
    std::vector<float> noise(48000);
    for (auto& v : noise) v = g(rng);
    struct Case { const char* name; std::vector<float> x; } cases[] = {
        {"1200 Hz", tone(1200.0, 1.0)},
        {"  50 Hz", tone(50.0, 1.0)},
        {"  noise", noise},
    };
    for (auto& c : cases) {
        ta::ClassicTune t(kRate);
        t.setParams(classic(0));
        auto r = runClassic(t, c.x);
        const auto bad = mismatches(c.x, r.y, 8, 0);
        const bool anyVoiced = r.firstVoiced < c.x.size();
        std::printf("  %s: voiced %s, %zu samples differ from x[n-8], finite %s\n", c.name, anyVoiced ? "yes" : "no",
                    bad, allFinite(r.y) ? "yes" : "no");
        CHECK(!anyVoiced);
        CHECK(bad == 0);
        CHECK(allFinite(r.y));
    }
    // Hard-clipped 220 Hz tone: still periodic, must not produce NaN.
    auto x = tone(220.0, 1.0, 1.0);
    for (auto& v : x) v = std::clamp(v, -0.3f, 0.3f);
    std::vector<float> y(x.size());
    ta::ClassicTune t(kRate);
    t.setParams(classic(0));
    t.process(x.data(), y.data(), x.size());
    std::printf("  clipped 220 Hz: detected %.2f Hz, finite %s\n", t.state().detectedHz, allFinite(y) ? "yes" : "no");
    CHECK(allFinite(y));
    CHECK(std::fabs(cents(t.state().detectedHz, 220.0)) < 5.0);
}

// A steady upward correction only ever repeats cycles (the read pointer runs ahead).
// The period handed to the shifter must be stable: a raw estimate that jitters by a
// fraction of a sample between analyses makes the jump window fire a drop right after
// a repeat (an extra, audible cycle seam).
static void classic_steady_correction_never_drops() {
    int worstDrops = 0;
    for (double flat : {3.0, 10.0, 30.0}) {
        for (double jitter : {0.0, 0.002}) {
            for (double noise : {0.003, 0.01}) {
                std::mt19937 rng(1);
                std::normal_distribution<double> g(0, 1);
                const double hz = semis(220.0, -flat);
                std::vector<float> x(static_cast<std::size_t>(6 * kRate));
                double phase = 0, drift = 0;
                for (auto& v : x) {
                    double s = 0;
                    for (int k = 1; k <= 8; ++k) s += std::sin(k * phase) / k;
                    v = static_cast<float>(0.15 * s + noise * g(rng));
                    drift = 0.999 * drift + 0.001 * g(rng) * jitter * 30;  // slow pitch wander
                    phase += 2 * kPi * hz * (1 + drift) / kRate;
                }
                for (float tau : {0.0f, 20.0f}) {
                    ta::ClassicTune t(kRate);
                    t.setParams(classic(tau));
                    int repeats = 0, drops = 0;
                    double last = t.shifterDelay();
                    std::size_t lowAt = 0;  // last sample where the correction was under 1c
                    for (std::size_t i = 0; i < x.size(); ++i) {
                        float y;
                        t.process(&x[i], &y, 1);
                        const double d = t.shifterDelay();
                        if (t.correctionCents() < 1.0) lowAt = i;
                        // Only while the correction has stayed upward (>= 1c) for 2000 samples:
                        // wander can cross 0 (a legitimate drop) or settle into a re-sync.
                        if (i > 0.3 * kRate && i - lowAt > 2000) {
                            if (d - last > 50) ++repeats;
                            if (last - d > 50) ++drops;
                        }
                        last = d;
                    }
                    if (drops) {
                        std::printf("  %2.0fc flat, noise %.3f, wander %.3f, tau %2.0f: %d repeats, %d drops\n", flat, noise,
                                    jitter, tau, repeats, drops);
                    }
                    worstDrops = std::max(worstDrops, drops);
                }
            }
        }
    }
    std::printf("  steady upward correction (3/10/30c flat, noise, pitch wander, tau 0/20): worst %d drops in 6 s\n",
                worstDrops);
    CHECK(worstDrops == 0);
}

// ---------------------------------------------------------------------------------------
// C API (version 6): engine 0 is exactly HardTune, engine 1 exactly ClassicTune.

// Glide + vibrato + a noise burst + silence: exercises voiced, unvoiced and key paths.
static std::vector<float> apiSignal() {
    auto x = fmTone([](double t) { return t < 1.0 ? 180.0 * std::pow(2.0, t * 0.4) : 240.0 * (1 + 0.02 * std::sin(2 * kPi * 5.5 * t)); },
                    2.0);
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> u(-0.1f, 0.1f);
    for (std::size_t i = 60000; i < 66000; ++i) x[i] = u(rng);
    for (std::size_t i = 80000; i < 84000; ++i) x[i] = 0;
    return x;
}

// Feeds x through the API in uneven chunks (as a caller would), f32 or i16.
static std::vector<float> apiRun(ta_tuner* t, const std::vector<float>& x, bool i16) {
    std::vector<float> y(x.size());
    std::vector<int16_t> qi(x.size()), qo(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) qi[i] = static_cast<int16_t>(std::lrint(x[i] * 32767.0f));
    const std::size_t chunks[] = {480, 1, 333, 2048, 64};
    for (std::size_t i = 0, k = 0; i < x.size(); ++k) {
        const std::size_t n = std::min(chunks[k % 5], x.size() - i);
        if (i16) ta_process_i16(t, &qi[i], &qo[i], static_cast<int32_t>(n));
        else ta_process_f32(t, &x[i], &y[i], static_cast<int32_t>(n));
        i += n;
    }
    if (i16) for (std::size_t i = 0; i < x.size(); ++i) y[i] = qo[i];
    return y;
}

// Same input through a tuner object directly, converted like ta_process_i16 does.
template <class Tune>
static std::vector<float> directRun(Tune& tune, const std::vector<float>& x, bool i16) {
    std::vector<float> in(x), y(x.size());
    if (i16) for (auto& v : in) v = static_cast<int16_t>(std::lrint(v * 32767.0f)) * (1.0f / 32768.0f);
    tune.process(in.data(), y.data(), in.size());
    if (i16)
        for (auto& v : y) v = static_cast<int16_t>(std::lrint(std::clamp(v * 32768.0f, -32768.0f, 32767.0f)));
    return y;
}

static std::size_t firstDiff(const std::vector<float>& a, const std::vector<float>& b) {
    for (std::size_t i = 0; i < a.size(); ++i)
        if (a[i] != b[i]) return i;
    return a.size();
}

static bool sameState(ta_tuner* t, const ta::TuneState& s) {
    float d = -1, g = -1, c = -1;
    ta_state(t, &d, &g, &c);
    return d == s.detectedHz && g == s.targetHz && c == s.confidence;
}

static void api_engine_switch() {
    const auto x = apiSignal();
    for (int lowLatency : {0, 1}) {
        for (bool i16 : {false, true}) {
            // Engine 0 (default and explicit) == HardTune, bit for bit.
            for (int explicitZero : {0, 1}) {
                ta_tuner* t = ta_create_ex(kRate, lowLatency);
                if (explicitZero) ta_set_engine(t, 0);
                ta_set_strength(t, 1.0f);
                ta::HardTune h(kRate, lowLatency != 0);
                h.setStrength(1.0f);
                CHECK(ta_latency(t) == h.latency());
                const auto a = apiRun(t, x, i16);
                const auto b = directRun(h, x, i16);
                const std::size_t d = firstDiff(a, b);
                if (d != a.size()) std::printf("  engine 0 (ll %d, i16 %d) differs at %zu\n", lowLatency, i16, d);
                CHECK(d == a.size());
                CHECK(sameState(t, h.state()));
                CHECK(ta_key(t) == h.keyTonic());
                ta_destroy(t);
            }
            // Engine 1 + parameters + key == ClassicTune, bit for bit.
            // Every field distinct and eps off its default, so a swapped field shows.
            const ta_classic_params cp{35, 40, 25, 12, 0.15f, 1};
            for (int tonic : {-1, 9}) {
                ta_tuner* t = ta_create_ex(kRate, lowLatency);
                ta_set_engine(t, 1);
                ta_set_classic(t, &cp);
                ta_set_classic(t, nullptr);  // ignored
                ta_set_key(t, tonic, 1);
                ta::ClassicTune c(kRate);
                auto cpp = classic(35, 40, 25, 12, true);
                cpp.eps = 0.15f;
                c.setParams(cpp);
                c.setKey(tonic, true);
                CHECK(ta_latency(t) == c.latency());
                CHECK(ta_latency(t) == 8);
                CHECK(ta_key(t) == c.keyTonic());
                const auto a = apiRun(t, x, i16);
                const auto b = directRun(c, x, i16);
                const std::size_t d = firstDiff(a, b);
                if (d != a.size()) std::printf("  engine 1 (ll %d, i16 %d, key %d) differs at %zu\n", lowLatency, i16, tonic, d);
                CHECK(d == a.size());
                CHECK(sameState(t, c.state()));
                ta_destroy(t);
            }
        }
        // Switching engines on a used tuner starts the new engine fresh; unknown engines are ignored.
        ta_tuner* t = ta_create_ex(kRate, lowLatency);
        apiRun(t, x, false);
        ta_set_engine(t, 1);
        ta_set_engine(t, 7);
        ta::ClassicTune c(kRate);
        CHECK(firstDiff(apiRun(t, x, false), directRun(c, x, false)) == x.size());
        ta_set_engine(t, 0);
        ta::HardTune h(kRate, lowLatency != 0);
        CHECK(firstDiff(apiRun(t, x, false), directRun(h, x, false)) == x.size());
        CHECK(ta_latency(t) == h.latency());
        ta_destroy(t);
    }
    std::printf("  C API v6: engine 0 == HardTune, engine 1 == ClassicTune (f32/i16, live/offline, switching)\n");
}


// C API v7: engine 2 is exactly VocalChain (mode3) at the level set by ta_set_level; the
// level does not touch engines 0 and 1.
static void api_engine2() {
    CHECK(ta_version() >= 7);
    const auto x = apiSignal();
    for (int lowLatency : {0, 1}) {
        for (bool i16 : {false, true}) {
            for (int level : {1, 2}) {
                for (int tonic : {-1, 9}) {
                    const bool hint = tonic == 9;
                    ta_tuner* t = ta_create_ex(kRate, lowLatency);
                    ta_set_engine(t, 2);
                    ta_set_level(t, level);
                    ta_set_key(t, tonic, 1);
                    if (hint) ta_set_level_hint(t, -27.5f);
                    ta::VocalChain v(kRate);
                    v.setLevel(level);
                    v.setKey(tonic, true);
                    if (hint) v.setLevelHint(-27.5f);
                    CHECK(ta_latency(t) == v.latency());
                    CHECK(ta_latency(t) == 59);
                    CHECK(ta_key(t) == v.keyTonic());
                    const auto a = apiRun(t, x, i16);
                    const auto b = directRun(v, x, i16);
                    const std::size_t d = firstDiff(a, b);
                    if (d != a.size())
                        std::printf("  engine 2 (ll %d, i16 %d, level %d, key %d) differs at %zu\n", lowLatency, i16, level, tonic, d);
                    CHECK(d == a.size());
                    CHECK(sameState(t, v.state()));
                    CHECK(ta_key(t) == v.keyTonic());
                    ta_destroy(t);
                }
            }
        }
    }
    // The default level of engine 2 is ON; a level set before the switch is kept; unknown
    // levels are ignored.
    {
        ta_tuner* t = ta_create(kRate);
        ta_set_engine(t, 2);
        ta::VocalChain on(kRate);
        on.setLevel(1);
        CHECK(firstDiff(apiRun(t, x, false), directRun(on, x, false)) == x.size());
        ta_destroy(t);
        t = ta_create(kRate);
        ta_set_level(t, 2);
        ta_set_level(t, 7);
        ta_set_level(t, -1);
        ta_set_engine(t, 2);
        ta::VocalChain max(kRate);
        max.setLevel(2);
        CHECK(firstDiff(apiRun(t, x, false), directRun(max, x, false)) == x.size());
        ta_destroy(t);
    }
    // ta_set_level and ta_set_level_hint leave engines 0 and 1 exactly as before.
    {
        const ta_classic_params cp{35, 30, 30, 12, 0.10f, 1};
        ta_tuner* t = ta_create(kRate);
        ta_set_level(t, 2);
        ta_set_level_hint(t, -30.0f);
        ta::HardTune h(kRate, true);
        CHECK(firstDiff(apiRun(t, x, false), directRun(h, x, false)) == x.size());
        ta_destroy(t);
        t = ta_create(kRate);
        ta_set_engine(t, 1);
        ta_set_classic(t, &cp);
        ta_set_level(t, 2);
        ta_set_level_hint(t, -30.0f);
        ta::ClassicTune c(kRate);
        c.setParams(classic(35, 30, 30, 12, true));
        CHECK(firstDiff(apiRun(t, x, false), directRun(c, x, false)) == x.size());
        ta_destroy(t);
    }
    // Switching into engine 2 on a used tuner starts the chain from a reset state, and
    // ta_reset resets it too (the level hint is cleared; the level is kept).
    {
        ta_tuner* t = ta_create(kRate);
        ta_set_engine(t, 2);
        ta_set_level(t, 2);
        ta_set_level_hint(t, -30.0f);
        apiRun(t, x, false);
        ta_set_engine(t, 1);
        apiRun(t, x, false);
        ta_set_engine(t, 2);
        ta::VocalChain v(kRate);
        v.setLevel(2);
        CHECK(firstDiff(apiRun(t, x, false), directRun(v, x, false)) == x.size());
        ta_reset(t);
        ta::VocalChain w(kRate);
        w.setLevel(2);
        CHECK(firstDiff(apiRun(t, x, false), directRun(w, x, false)) == x.size());
        CHECK(ta_latency(t) == 59);
        ta_set_engine(t, 0);
        ta::HardTune h(kRate, true);
        CHECK(firstDiff(apiRun(t, x, false), directRun(h, x, false)) == x.size());
        CHECK(ta_latency(t) == h.latency());
        ta_destroy(t);
    }
    std::printf("  C API v7: engine 2 == VocalChain (levels, key, hint, f32/i16), engines 0/1 untouched\n");
}

// ---------------------------------------------------------------------------------------
// Live engine switch (EngineSwitch, used by the WASAPI engine).

// RMS of y over [from, from + n).
static double rmsOf(const std::vector<float>& y, std::size_t from, std::size_t n) {
    double e = 0;
    for (std::size_t i = from; i < from + n; ++i) e += static_cast<double>(y[i]) * y[i];
    return std::sqrt(e / static_cast<double>(n));
}

// Runs a steady in-tune tone on `fromEngine`, switches to `toEngine` at 1 s with a level
// on, and reports the lowest 5 ms RMS around the switch (relative to steady) and the
// largest sample step there (relative to the input's largest step).
static void switchRun(double hz, int fromEngine, int toEngine, double& minRms, double& stepRatio) {
    const auto x = tone(hz, 1.5);
    ta::HardTune h(kRate, true);
    ta::ClassicTune c(kRate);
    ta::EngineSwitch sw(h, c, kRate, 16384);
    sw.select(fromEngine);
    std::vector<float> y(x.size());
    const std::size_t block = 144, at = 333 * block;  // ~1 s, on a block boundary
    for (std::size_t i = 0; i < x.size(); i += block) {
        if (i == at) sw.select(toEngine);
        CHECK(sw.engine() == (i < at ? fromEngine : toEngine));
        const std::size_t n = std::min(block, x.size() - i);
        sw.process(&x[i], &y[i], n, true);
    }
    const std::size_t win = 240;
    double steady = 1e9;
    for (std::size_t i = at - 9600; i + win <= at; i += 48) steady = std::min(steady, rmsOf(y, i, win));
    minRms = 1e9;
    for (std::size_t i = at - win; i < at + 4800; i += 48) minRms = std::min(minRms, rmsOf(y, i, win));
    minRms /= steady;
    double inStep = 0;
    for (std::size_t i = 1; i < x.size(); ++i) inStep = std::max(inStep, (double)std::fabs(x[i] - x[i - 1]));
    double outStep = 0;
    for (std::size_t i = at - win; i < at + 4800; ++i) outStep = std::max(outStep, (double)std::fabs(y[i] - y[i - 1]));
    stepRatio = outStep / inStep;
}

static void engine_switch_crossfades_without_dropout() {
    for (double hz : {220.0, 146.83}) {
        for (int to : {0, 1}) {
            double minRms = 0, step = 0;
            switchRun(hz, 1 - to, to, minRms, step);
            std::printf("  switch %s -> %s at %.0f Hz: lowest 5 ms RMS %.0f%% of steady, max step %.2f x input\n",
                        to ? "VER1" : "Classic", to ? "Classic" : "VER1", hz, 100 * minRms, step);
            CHECK(minRms >= 0.5);
            CHECK(step <= 2.0);
        }
    }
}


// Same with the mode3 chain as engine 2. The chain is much louder than the bare tuners
// (AutoLevel + make-up), so steps are measured against the larger of the two engines' own
// steady output steps, and the RMS dip against the quieter engine's steady level.
static void switchRun3(double hz, int fromEngine, int toEngine, double& minRms, double& stepRatio) {
    const auto x = tone(hz, 1.5);
    ta::HardTune h(kRate, true);
    ta::ClassicTune c(kRate);
    ta::VocalChain v(kRate);
    ta::EngineSwitch sw(h, c, v, kRate, 16384);
    sw.select(fromEngine);
    std::vector<float> y(x.size());
    const std::size_t block = 144, at = 333 * block;
    for (std::size_t i = 0; i < x.size(); i += block) {
        if (i == at) sw.select(toEngine);
        CHECK(sw.engine() == (i < at ? fromEngine : toEngine));
        const std::size_t n = std::min(block, x.size() - i);
        sw.process(&x[i], &y[i], n, true);
    }
    const std::size_t win = 240;
    double before = 1e9, after = 1e9;
    for (std::size_t i = at - 9600; i + win <= at - win; i += 48) before = std::min(before, rmsOf(y, i, win));
    for (std::size_t i = at + 9600; i + win <= y.size(); i += 48) after = std::min(after, rmsOf(y, i, win));
    minRms = 1e9;
    for (std::size_t i = at - win; i < at + 4800; i += 48) minRms = std::min(minRms, rmsOf(y, i, win));
    minRms /= std::min(before, after);
    double refStep = 0;
    for (std::size_t i = at - 9600; i < at - win; ++i) refStep = std::max(refStep, (double)std::fabs(y[i] - y[i - 1]));
    for (std::size_t i = at + 9600; i < y.size(); ++i) refStep = std::max(refStep, (double)std::fabs(y[i] - y[i - 1]));
    double outStep = 0;
    for (std::size_t i = at - win; i < at + 4800; ++i) outStep = std::max(outStep, (double)std::fabs(y[i] - y[i - 1]));
    stepRatio = outStep / refStep;
}

static void engine_switch_to_and_from_the_chain() {
    static const char* names[] = {"VER1", "Classic", "mode3"};
    for (double hz : {220.0, 146.83}) {
        for (auto [from, to] : {std::pair{1, 2}, std::pair{2, 1}, std::pair{0, 2}, std::pair{2, 0}}) {
            double minRms = 0, step = 0;
            switchRun3(hz, from, to, minRms, step);
            std::printf("  switch %s -> %s at %.0f Hz: lowest 5 ms RMS %.0f%% of the quieter engine, max step %.2f x steady\n",
                        names[from], names[to], hz, 100 * minRms, step);
            CHECK(minRms >= 0.5);
            CHECK(step <= 2.0);
        }
    }
    // The 0 <-> 1 paths through the three-engine switch are the two-engine switch, bit for bit.
    const auto x = tone(220.0, 1.5);
    for (int to : {0, 1}) {
        ta::HardTune h2(kRate, true), h3(kRate, true);
        ta::ClassicTune c2(kRate), c3(kRate);
        ta::VocalChain v(kRate);
        ta::EngineSwitch two(h2, c2, kRate, 16384), three(h3, c3, v, kRate, 16384);
        two.select(1 - to);
        three.select(1 - to);
        std::vector<float> a(x.size()), b(x.size());
        for (std::size_t i = 0; i < x.size(); i += 144) {
            if (i == 333 * 144) {
                two.select(to);
                three.select(to);
            }
            const std::size_t n = std::min<std::size_t>(144, x.size() - i);
            two.process(&x[i], &a[i], n, true);
            three.process(&x[i], &b[i], n, true);
        }
        CHECK(firstDiff(a, b) == a.size());
        CHECK(two.latency() == three.latency());
    }
}

// A switch back into the chain keeps its AutoLevel gain: the chain does not restart from
// 0 dB (seconds to converge) every time the user comes back to it.
static void engine_switch_keeps_the_chain_level() {
    // A quiet voice (~-38 dBFS RMS) the AutoLevel boosts by ~20 dB: 0.4 s notes with
    // 0.1 s gaps of -70 dBFS noise (the expander learns the floor in the gaps and opens on
    // the notes, so the AutoLevel tracks them).
    auto x = tone(220.0, 11.0, 0.03);
    std::mt19937 rng(3);
    std::normal_distribution<float> hiss(0.0f, 3.2e-4f);
    for (std::size_t i = 0; i < x.size(); ++i)
        if (i % 24000 >= 19200) x[i] = hiss(rng);
    ta::HardTune h(kRate, true);
    ta::ClassicTune c(kRate);
    ta::VocalChain v(kRate);
    ta::EngineSwitch sw(h, c, v, kRate, 16384);
    sw.select(2);
    std::vector<float> y(x.size());
    const std::size_t block = 160, away = 8 * 48000, back = 10 * 48000;  // on block boundaries
    double gainBefore = 0;
    for (std::size_t i = 0; i < x.size(); i += block) {
        if (i == away) {
            gainBefore = v.autoLevel().gainDb();
            sw.select(1);
        }
        if (i == back) sw.select(2);
        CHECK(sw.engine() == (i >= away && i < back ? 1 : 2));
        const std::size_t n = std::min(block, x.size() - i);
        sw.process(&x[i], &y[i], n, true);
    }
    // The note 0.1-0.4 s after the switch back vs the same part of the last note before.
    const double before = 20 * std::log10(rmsOf(y, away - 24000 + 4800, 14400));
    const double after = 20 * std::log10(rmsOf(y, back + 4800, 14400));
    std::printf("  mode3 -> Classic -> mode3: AutoLevel %.1f dB before, output %.1f dBFS before, %.1f dBFS 0.1-0.4 s after\n",
                gainBefore, before, after);
    CHECK(gainBefore > 15.0);
    CHECK(std::fabs(after - before) <= 3.0);
}

// ---- C API v8: noise gate in front of every engine ----------------------------------

static std::vector<float> gateSignal() {
    std::mt19937 rng(21);
    std::normal_distribution<double> n(0.0, std::pow(10.0, -65.0 / 20.0));
    std::vector<float> x(static_cast<std::size_t>(2.5 * kRate));
    for (auto& v : x) v = static_cast<float>(n(rng));
    const auto t = tone(220.0, 0.5, 0.1);
    for (std::size_t i = 0; i < t.size(); ++i) x[static_cast<std::size_t>(kRate) + i] += t[i];
    return x;
}

static void api_version_11() { CHECK(ta_version() == 11); }

// C API v11: the mix is mode3's chain without its tuner after engines 0/1 or after mode3
// at level 0; nothing is added while mode3 tunes; level 0 leaves the output untouched.
static void api_mix() {
    const auto x = apiSignal();
    // Engines 0 and 1: exactly tuner -> tune-less chain.
    for (int engine : {0, 1}) {
        for (int level : {1, 2}) {
            ta_tuner* t = ta_create_ex(kRate, 0);
            ta_set_engine(t, engine);
            ta_set_mix(t, level);
            ta_set_level_hint(t, -27.5f);
            ta::HardTune hard(kRate, false);
            ta::ClassicTune classic(kRate);
            ta::VocalChain mix(kRate, false);
            mix.setLevel(level);
            mix.setLevelHint(-27.5f);
            std::vector<float> tuned(x.size()), want(x.size());
            if (engine == 0) hard.process(x.data(), tuned.data(), x.size());
            else classic.process(x.data(), tuned.data(), x.size());
            mix.process(tuned.data(), want.data(), x.size());
            const auto got = apiRun(t, x, false);
            CHECK(firstDiff(got, want) == x.size());
            CHECK(ta_latency(t) == (engine == 0 ? hard.latency() : classic.latency()) + 51);
            ta_destroy(t);
        }
    }
    // mode3 tuning: the chain alone, latency 59. mode3 at level 0 (SELF): dry + mix.
    {
        ta_tuner* t = ta_create(kRate);
        ta_set_engine(t, 2);
        ta_set_mix(t, 1);
        ta::VocalChain on(kRate);
        CHECK(firstDiff(apiRun(t, x, false), directRun(on, x, false)) == x.size());
        CHECK(ta_latency(t) == 59);
        ta_destroy(t);
        t = ta_create(kRate);
        ta_set_engine(t, 2);
        ta_set_level(t, 0);
        ta_set_mix(t, 1);
        ta::VocalChain off(kRate), mix(kRate, false);
        off.setLevel(0);
        std::vector<float> dry(x.size()), want(x.size());
        off.process(x.data(), dry.data(), x.size());
        mix.process(dry.data(), want.data(), x.size());
        CHECK(firstDiff(apiRun(t, x, false), want) == x.size());
        CHECK(ta_latency(t) == 59 + 51);
        ta_destroy(t);
    }
    // Mix 0 (and unknown levels) change nothing.
    {
        ta_tuner* a = ta_create(kRate);
        ta_tuner* b = ta_create(kRate);
        ta_set_mix(b, 1);
        ta_set_mix(b, 0);
        ta_set_mix(b, 5);
        CHECK(firstDiff(apiRun(a, x, false), apiRun(b, x, false)) == x.size());
        CHECK(ta_latency(b) == ta_latency(a));
        ta_destroy(a);
        ta_destroy(b);
    }
    // The tune-less chain: level 0 is the input delayed by 51 frames, bit for bit.
    {
        ta::VocalChain mix(kRate, false);
        mix.setLevel(0);
        std::vector<float> y(x.size());
        mix.process(x.data(), y.data(), x.size());
        CHECK(mix.latency() == 51);
        bool exact = true;
        for (std::size_t i = 51; i < x.size(); ++i) exact = exact && y[i] == x[i - 51];
        CHECK(exact);
    }
    std::printf("  C API v11: mix = tuner -> tune-less mode3 chain (+51 frames); none while mode3 tunes\n");
}

static void api_gate_off_is_bit_identical() {
    const auto x = apiSignal();
    for (int engine : {0, 1, 2}) {
        for (bool i16 : {false, true}) {
            ta_tuner* a = ta_create_ex(kRate, 1);
            ta_tuner* b = ta_create_ex(kRate, 1);
            ta_set_engine(a, engine);
            ta_set_engine(b, engine);
            ta_set_gate(b, 1);
            ta_set_gate(b, 0);
            ta_set_gate_floor_hint(b, -70.0f);
            CHECK(apiRun(a, x, i16) == apiRun(b, x, i16));
            ta_destroy(a);
            ta_destroy(b);
        }
    }
}

static void api_gate_only_render() {
    const auto x = gateSignal();
    ta_tuner* t = ta_create_ex(kRate, 0);
    ta_set_engine(t, 2);
    ta_set_level(t, 0);
    ta_set_gate(t, 1);
    ta_set_gate_floor_hint(t, -65.0f);
    std::vector<float> y(x.size());
    ta_process_f32(t, x.data(), y.data(), static_cast<int32_t>(x.size()));
    const auto lat = static_cast<std::size_t>(ta_latency(t));
    ta::fx::NoiseGate g(kRate);
    g.setFloorHint(-65.0);
    std::vector<float> ref(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) ref[i] = g.tick(x[i]);
    bool same = true;
    for (std::size_t i = 0; i + lat < y.size(); ++i) same = same && y[i + lat] == ref[i];
    CHECK(lat > 0);
    CHECK(same);
    ta_destroy(t);
}

static void api_reset_clears_gate() {
    std::mt19937 rng(22);
    std::normal_distribution<double> n(0.0, std::pow(10.0, -75.0 / 20.0));
    std::vector<float> low(static_cast<std::size_t>(kRate));
    for (auto& v : low) v = static_cast<float>(n(rng));
    const auto x = gateSignal();
    auto make = [] {
        ta_tuner* t = ta_create_ex(kRate, 0);
        ta_set_engine(t, 2);
        ta_set_level(t, 0);
        ta_set_gate(t, 1);
        return t;
    };
    ta_tuner* used = make();
    std::vector<float> scratch(low.size());
    ta_process_f32(used, low.data(), scratch.data(), static_cast<int32_t>(low.size()));
    ta_reset(used);
    ta_set_level(used, 0);
    ta_tuner* fresh = make();
    CHECK(apiRun(used, x, false) == apiRun(fresh, x, false));
    ta_destroy(used);
    ta_destroy(fresh);
}

int main() {
    shifter_ratio_one_is_a_bit_exact_delay();
    shifter_moves_pitch_by_ratio();
    shifter_cycle_jumps_do_not_click();
    shifter_resyncs_after_correction();
    shifter_resync_fade_interrupted_does_not_click();
    shifter_noise_passes_delayed();
    classic_detects_pitch();
    classic_retune_law();
    classic_vibrato_passthrough();
    classic_ignore_vibrato_follows_legato_steps();
    classic_ignore_vibrato_survives_wide_offcentre_vibrato();
    classic_short_dropouts_keep_the_note();
    classic_hard_vibrato_flips();
    classic_flex_leaves_far_notes();
    classic_humanize_slows_long_notes();
    classic_key_change_moves_smoothly();
    classic_out_of_key_mode();
    classic_out_of_range_is_safe();
    classic_steady_correction_never_drops();
    api_engine_switch();
    api_engine2();
    engine_switch_crossfades_without_dropout();
    engine_switch_to_and_from_the_chain();
    engine_switch_keeps_the_chain_level();
    api_version_11();
    api_mix();
    api_gate_off_is_bit_identical();
    api_gate_only_render();
    api_reset_clears_gate();
    if (failures) { std::printf("%d check(s) failed\n", failures); return 1; }
    std::printf("all classic tests passed\n");
    return 0;
}
