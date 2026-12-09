// mode3 vocal effect blocks (src/dsp/vocal_fx.h): expander, hum filter, de-esser,
// compressors, auto level, limiter, saturator/exciter and block-size invariance; and the
// assembled chain (src/dsp/vocal_chain.h): latency, block size, level, tail, tuning, silence.
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "dsp/denoiser.h"
#include "dsp/vocal_chain.h"
#include "dsp/vocal_fx.h"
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

static std::size_t at(double seconds) { return static_cast<std::size_t>(seconds * kRate); }

static double rmsDb(const std::vector<float>& v, std::size_t from, std::size_t to) {
    double s = 0;
    for (std::size_t i = from; i < to; ++i) s += static_cast<double>(v[i]) * v[i];
    return 10.0 * std::log10(s / static_cast<double>(to - from) + 1e-30);
}

static double peakAbs(const std::vector<float>& v, std::size_t from = 0) {
    double m = 0;
    for (std::size_t i = from; i < v.size(); ++i) m = std::max(m, (double)std::fabs(v[i]));
    return m;
}

static bool allFinite(const std::vector<float>& v) {
    for (float s : v)
        if (!std::isfinite(s)) return false;
    return true;
}

// Voice-like tone: harmonics with 1/k rolloff, scaled to the given RMS in dBFS.
static std::vector<float> voice(double hz, double seconds, double rmsDbfs) {
    std::vector<float> x(at(seconds));
    std::vector<double> d(x.size());
    double phase = 0, s2 = 0;
    for (auto& v : d) {
        double s = 0;
        for (int k = 1; k <= 8; ++k) s += std::sin(k * phase) / k;
        v = s;
        s2 += s * s;
        phase += 2 * kPi * hz / kRate;
    }
    const double scale = std::pow(10.0, rmsDbfs / 20.0) / std::sqrt(s2 / static_cast<double>(d.size()));
    for (std::size_t i = 0; i < x.size(); ++i) x[i] = static_cast<float>(d[i] * scale);
    return x;
}

// Sine with the given peak level in dBFS.
static std::vector<float> sine(double hz, double seconds, double peakDbfs) {
    std::vector<float> x(at(seconds));
    const double a = std::pow(10.0, peakDbfs / 20.0);
    for (std::size_t i = 0; i < x.size(); ++i) x[i] = static_cast<float>(a * std::sin(2 * kPi * hz * i / kRate));
    return x;
}

static std::vector<float> noise(double seconds, double rmsDbfs, unsigned seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> n(0.0, std::pow(10.0, rmsDbfs / 20.0));
    std::vector<float> x(at(seconds));
    for (auto& v : x) v = static_cast<float>(n(rng));
    return x;
}

static void append(std::vector<float>& a, const std::vector<float>& b) { a.insert(a.end(), b.begin(), b.end()); }

template <class Block>
static std::vector<float> run(Block& b, const std::vector<float>& x) {
    std::vector<float> y(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) y[i] = b.tick(x[i]);
    return y;
}

// Amplitude of the k-th harmonic of f0 over [from, from + n) (n = whole periods).
static double harmonic(const std::vector<float>& y, std::size_t from, std::size_t n, double hz) {
    double re = 0, im = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const double ph = 2 * kPi * hz * static_cast<double>(from + i) / kRate;
        re += y[from + i] * std::cos(ph);
        im += y[from + i] * std::sin(ph);
    }
    return 2.0 * std::hypot(re, im) / static_cast<double>(n);
}

static double phaseAt(const std::vector<float>& y, std::size_t from, std::size_t n, double hz) {
    double re = 0, im = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const double ph = 2 * kPi * hz * static_cast<double>(from + i) / kRate;
        re += y[from + i] * std::cos(ph);
        im += y[from + i] * std::sin(ph);
    }
    return std::atan2(re, im);
}

static void expander_reduces_noise_without_pumping() {
    ta::fx::Expander e(kRate);
    auto x = noise(2.0, -60.0, 7);
    const std::size_t toneAt = x.size();
    append(x, voice(220.0, 0.5, -20.0));
    std::vector<float> y(x.size());
    double gainAt5ms = 0;
    for (std::size_t i = 0; i < x.size(); ++i) {
        y[i] = e.tick(x[i]);
        if (i == toneAt + at(0.005)) gainAt5ms = e.gainDb();
    }
    const std::size_t from = at(0.5);
    const double att = rmsDb(x, from, toneAt) - rmsDb(y, from, toneAt);
    double lo = 1e9, hi = -1e9;
    for (std::size_t w = from; w + at(0.1) <= toneAt; w += at(0.1)) {
        const double r = rmsDb(y, w, w + at(0.1));
        lo = std::min(lo, r);
        hi = std::max(hi, r);
    }
    const std::size_t t0 = toneAt + at(0.005);
    const double toneAtt = rmsDb(x, t0, x.size()) - rmsDb(y, t0, x.size());
    std::printf("  noise -60 dBFS: attenuation %.2f dB, 100 ms RMS spread %.2f dB; tone -20 dBFS: attenuation %+.3f dB, gain 5 ms after onset %+.3f dB\n",
                att, hi - lo, toneAtt, gainAt5ms);
    CHECK(att >= 10.0);
    CHECK(hi - lo <= 1.0);
    CHECK(std::fabs(toneAtt) <= 0.5);
    CHECK(std::fabs(gainAt5ms) <= 0.5);
}

static void hum_notch_cuts_60hz() {
    for (double hz : {60.0, 1000.0}) {
        ta::fx::Cleanup c(kRate);
        auto x = sine(hz, 2.0, -6.0);
        auto y = run(c, x);
        const double g = rmsDb(y, at(1.0), x.size()) - rmsDb(x, at(1.0), x.size());
        std::printf("  HPF + hum notch at %6.0f Hz: %+.2f dB\n", hz, g);
        if (hz == 60.0) CHECK(g <= -20.0);
        else CHECK(std::fabs(g) <= 0.5);
    }
    // 120/180 Hz hum harmonics are cut too (report).
    for (double hz : {120.0, 180.0}) {
        ta::fx::Cleanup c(kRate);
        auto x = sine(hz, 2.0, -6.0);
        auto y = run(c, x);
        std::printf("  HPF + hum notch at %6.0f Hz: %+.2f dB\n", hz, rmsDb(y, at(1.0), x.size()) - rmsDb(x, at(1.0), x.size()));
    }
}

static void deesser_cuts_sibilance_only() {
    // A then B, as in the chain (A: 4.5-9 kHz max 3 dB, B: 5-9 kHz max 6 dB).
    auto measure = [](double hz, bool useA, bool useB) {
        ta::fx::DeEsser a(kRate, 4500.0, 9000.0, 3.0), b(kRate, 5000.0, 9000.0, 6.0);
        std::vector<float> x(at(0.2), 0.0f);
        const std::size_t on = x.size();
        append(x, sine(hz, 0.2, -10.0));
        append(x, std::vector<float>(at(0.2), 0.0f));
        std::vector<float> y(x.size());
        for (std::size_t i = 0; i < x.size(); ++i) {
            float v = x[i];
            if (useA) v = a.tick(v);
            if (useB) v = b.tick(v);
            y[i] = v;
        }
        const std::size_t from = on + at(0.005), to = on + at(0.2);
        return rmsDb(x, from, to) - rmsDb(y, from, to);
    };
    const double sib = measure(6500.0, true, true), tone = measure(1000.0, true, true);
    std::printf("  6.5 kHz burst -10 dBFS: cut %.2f dB (A alone %.2f, B alone %.2f); 1 kHz tone: %+.3f dB\n", sib,
                measure(6500.0, true, false), measure(6500.0, false, true), -tone);
    CHECK(sib >= 3.0);
    CHECK(std::fabs(tone) <= 0.5);
}

static void compressors_reduce_dynamic_range() {
    ta::fx::Comp1176 c1(kRate);
    ta::fx::LevelerLA2A c2(kRate, 3.0);
    std::vector<float> x;
    for (int k = 0; k < 6; ++k) append(x, voice(220.0, 1.0, k % 2 ? -24.0 : -6.0));
    std::vector<float> y(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) y[i] = c2.tick(c1.tick(x[i]));
    // Steady part of the last loud/quiet pair.
    const double inLoud = rmsDb(x, at(4.7), at(5.0)), inQuiet = rmsDb(x, at(5.7), at(6.0));
    const double outLoud = rmsDb(y, at(4.7), at(5.0)), outQuiet = rmsDb(y, at(5.7), at(6.0));
    std::printf("  -6/-24 dBFS alternating: in diff %.2f dB, out diff %.2f dB (loud GR %.2f dB, quiet GR %.2f dB)\n",
                inLoud - inQuiet, outLoud - outQuiet, inLoud - outLoud, inQuiet - outQuiet);
    CHECK(outLoud - outQuiet <= inLoud - inQuiet - 6.0);
    CHECK(allFinite(y));
}

static void autolevel_converges_and_holds_in_silence() {
    {
        ta::fx::AutoLevel a(kRate);
        auto x = voice(220.0, 8.0, -30.0);  // boosts follow with a 3 s time constant
        const std::size_t end = x.size();
        append(x, std::vector<float>(at(2.0), 0.0f));
        std::vector<float> y(x.size());
        double g0 = 0, worst = 0;
        for (std::size_t i = 0; i < x.size(); ++i) {
            y[i] = a.tick(x[i]);
            if (i == end) g0 = a.gainDb();
            if (i >= end) worst = std::max(worst, std::fabs(a.gainDb() - g0));
        }
        const double out = rmsDb(y, end - at(0.5), end);
        std::printf("  -30 dBFS voice 8 s: output %.2f dBFS (gain %+.2f dB); silence 2 s: gain moved %.3f dB\n", out, g0, worst);
        CHECK(std::fabs(out + 18.0) <= 2.0);
        CHECK(worst <= 0.5);
    }
    {
        ta::fx::AutoLevel a(kRate);
        a.setHintDb(-30.0f);
        auto x = voice(220.0, 0.1, -30.0);
        auto y = run(a, x);
        const double out = rmsDb(y, 0, y.size());
        std::printf("  setHintDb(-30): first 100 ms output %.2f dBFS\n", out);
        CHECK(std::fabs(out + 18.0) <= 3.0);
    }
    {
        // Freeze (the chain passes "expander closed"): a loud voice moves neither the gain
        // nor the voiced level; once released the gain adapts from where it was.
        ta::fx::AutoLevel a(kRate);
        a.setHintDb(-30.0f);
        const double g0 = a.gainDb();
        const auto x = voice(220.0, 2.0, -6.0);
        double worst = 0;
        for (const float v : x) {
            a.tick(v, true);
            worst = std::max(worst, std::fabs(a.gainDb() - g0));
        }
        for (std::size_t i = 0; i < at(0.1); ++i) a.tick(x[i], false);
        std::printf("  freeze: -6 dBFS voice 2 s frozen: gain moved %.3f dB (from %+.1f); 100 ms unfrozen: %+.2f dB\n",
                    worst, g0, a.gainDb());
        CHECK(worst == 0.0);
        CHECK(a.gainDb() < g0 - 0.5);
    }
    {
        // Cuts are much faster than boosts: excess gain (crept up on quiet bleed) comes off
        // within a syllable, missing gain is added slowly (no creep on short quiet spells).
        ta::fx::AutoLevel cut(kRate), boost(kRate);
        cut.setHintDb(-42.0f);    // +24 dB, then a -18 dBFS voice: needs 0 dB
        boost.setHintDb(-6.0f);   // -12 dB, then a -30 dBFS voice: needs +12 dB
        const auto loud = voice(220.0, 0.5, -18.0), quiet = voice(220.0, 0.5, -30.0);
        for (std::size_t i = 0; i < loud.size(); ++i) {
            cut.tick(loud[i]);
            boost.tick(quiet[i]);
        }
        std::printf("  0.5 s: cut +24 -> %+.1f dB (excess left %.1f dB); boost -12 -> %+.1f dB (%.1f dB gained)\n",
                    cut.gainDb(), cut.gainDb(), boost.gainDb(), boost.gainDb() + 12.0);
        CHECK(cut.gainDb() <= 24.0 * 0.5);          // over half the excess gone in 0.5 s
        CHECK(boost.gainDb() + 12.0 <= 12.0 * 0.2);  // under a fifth of the missing gain
    }
}

static void limiter_ceiling() {
    ta::fx::Limiter l(kRate);
    CHECK(l.latency() == 48);
    // Quiet lead-in, then a sudden +6 dBFS peak voice and a +6 dBFS 7 kHz sine (intersample peaks).
    auto x = voice(220.0, 0.3, -30.0);
    append(x, voice(220.0, 1.0, -30.0));
    const double scale = 2.0 / peakAbs(x, at(0.3));  // +6 dBFS peak
    for (std::size_t i = at(0.3); i < x.size(); ++i) x[i] = static_cast<float>(x[i] * scale);
    append(x, sine(7000.0, 0.5, 6.0));
    auto y = run(l, x);
    const double peak = peakAbs(y);
    std::printf("  +6 dBFS peaks: output peak %.4f (%.2f dBFS), safety clips %lld\n", peak, 20 * std::log10(peak),
                static_cast<long long>(l.safetyClips()));
    CHECK(peak <= 0.891);
    CHECK(l.safetyClips() == 0);
    CHECK(allFinite(y));

    // Delay: a small impulse comes out exactly 48 samples later, untouched.
    ta::fx::Limiter d(kRate);
    std::vector<float> imp(400, 0.0f);
    imp[100] = 0.25f;
    auto yi = run(d, imp);
    const auto it = std::max_element(yi.begin(), yi.end(), [](float p, float q) { return std::fabs(p) < std::fabs(q); });
    const long lag = static_cast<long>(it - yi.begin()) - 100;
    std::printf("  latency() %d, measured impulse delay %ld samples, value %.6f\n", d.latency(), lag, *it);
    CHECK(lag == 48);
    CHECK(*it == 0.25f);
}

static void saturator_and_exciter_are_gentle() {
    ta::fx::Saturator s(kRate);
    ta::fx::Exciter e(kRate);
    auto x = sine(1000.0, 1.0, -12.0);
    std::vector<float> y(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) y[i] = e.tick(s.tick(x[i]));
    const std::size_t from = at(0.5), n = at(0.5);
    const double h1 = harmonic(y, from, n, 1000.0);
    double hs = 0;
    for (int k = 2; k <= 15; ++k) {
        const double h = harmonic(y, from, n, 1000.0 * k);
        hs += h * h;
    }
    const double thd = 100.0 * std::sqrt(hs) / h1;
    std::printf("  1 kHz -12 dBFS: THD %.2f %% (H2 %.2f %%, H3 %.2f %%), level %+.2f dB\n", thd,
                100 * harmonic(y, from, n, 2000.0) / h1, 100 * harmonic(y, from, n, 3000.0) / h1,
                20 * std::log10(h1 / std::pow(10.0, -12.0 / 20.0)));
    CHECK(thd >= 0.5 && thd <= 4.0);

    // Small-signal group delay of the oversampled saturator (phase at 1 kHz and 5 kHz).
    for (double hz : {1000.0, 5000.0}) {
        ta::fx::Saturator g(kRate);
        auto xs = sine(hz, 0.5, -60.0);
        auto ys = run(g, xs);
        double dph = phaseAt(xs, at(0.25), at(0.2), hz) - phaseAt(ys, at(0.25), at(0.2), hz);
        while (dph < 0) dph += 2 * kPi;
        const double delay = dph / (2 * kPi * hz) * kRate;
        std::printf("  saturator group delay at %.0f Hz: %.2f samples (%.3f ms)\n", hz, delay, 1000 * delay / kRate);
        CHECK(delay <= 16.0);
    }

    // Digital silence stays exactly silent (no hiss from the generator or filters).
    ta::fx::Saturator s0(kRate);
    ta::fx::Exciter e0(kRate);
    std::vector<float> z(at(1.0), 0.0f);
    double m = 0;
    for (float v : z) m = std::max(m, (double)std::fabs(e0.tick(s0.tick(v))));
    std::printf("  silence in: max |out| %.3g\n", m);
    CHECK(m == 0.0);
}

static void additive_eq_stops_boosting_above_15khz() {
    for (double rate : {48000.0, 44100.0}) {
        ta::fx::AdditiveEq q(rate);
        auto db = [&](double hz) { return 20.0 * std::log10(q.magnitude(rate, hz)); };
        double worst = -1e9, worstHz = 0;
        for (double hz = 15000.0; hz < 0.5 * rate; hz += 25.0)
            if (db(hz) > worst) worst = db(hz), worstHz = hz;
        std::printf("  %.1f kHz: 3.5k %+.2f, 10k %+.2f, 12k %+.2f, 15k %+.2f, 16k %+.2f dB; max above 15 kHz %+.3f dB at %.0f Hz\n",
                    rate / 1000, db(3500), db(10000), db(12000), db(15000), db(16000), worst, worstHz);
        CHECK(worst <= 0.0);
        CHECK(std::fabs(db(3500) - 3.0) <= 0.5);
    }
}

// Every block in chain order; each stage runs over a whole block before the next stage.
struct Chain {
    ta::fx::Cleanup cleanup;
    ta::fx::Expander expander;
    ta::fx::AutoLevel level;
    ta::fx::SubtractiveEq cut;
    ta::fx::DynamicLowShelf shelf;
    ta::fx::DeEsser deessA;
    ta::fx::Comp1176 comp;
    ta::fx::LevelerLA2A leveler;
    ta::fx::Saturator sat;
    ta::fx::Exciter exciter;
    ta::fx::AdditiveEq boost;
    ta::fx::DeEsser deessB;
    ta::fx::Limiter limiter;
    explicit Chain(double r)
        : cleanup(r), expander(r), level(r), cut(r), shelf(r), deessA(r, 4500.0, 9000.0, 3.0), comp(r), leveler(r, 3.0),
          sat(r), exciter(r), boost(r), deessB(r, 5000.0, 9000.0, 6.0), limiter(r) {}

    void process(float* b, std::size_t n) {
        for (std::size_t i = 0; i < n; ++i) b[i] = cleanup.tick(b[i]);
        for (std::size_t i = 0; i < n; ++i) {
            b[i] = expander.tick(b[i]);
            b[i] = level.tick(b[i], expander.closed());
        }
        for (std::size_t i = 0; i < n; ++i) b[i] = cut.tick(b[i]);
        for (std::size_t i = 0; i < n; ++i) b[i] = shelf.tick(b[i]);
        for (std::size_t i = 0; i < n; ++i) b[i] = deessA.tick(b[i]);
        for (std::size_t i = 0; i < n; ++i) b[i] = comp.tick(b[i]);
        for (std::size_t i = 0; i < n; ++i) b[i] = leveler.tick(b[i]);
        for (std::size_t i = 0; i < n; ++i) b[i] = sat.tick(b[i]);
        for (std::size_t i = 0; i < n; ++i) b[i] = exciter.tick(b[i]);
        for (std::size_t i = 0; i < n; ++i) b[i] = boost.tick(b[i]);
        for (std::size_t i = 0; i < n; ++i) b[i] = deessB.tick(b[i]);
        for (std::size_t i = 0; i < n; ++i) b[i] = limiter.tick(b[i]);
    }
};

static void blocks_are_block_size_invariant() {
    auto x = noise(0.5, -60.0, 3);
    append(x, voice(196.0, 1.0, -20.0));
    auto sib = sine(6500.0, 0.15, -12.0);
    append(x, sib);
    append(x, voice(110.0, 0.8, -6.0));
    append(x, std::vector<float>(at(0.3), 0.0f));
    append(x, voice(330.0, 0.5, -35.0));
    std::vector<std::vector<float>> outs;
    for (std::size_t block : {std::size_t{1}, std::size_t{37}, std::size_t{480}}) {
        Chain c(kRate);
        std::vector<float> y = x;
        for (std::size_t i = 0; i < y.size(); i += block) c.process(&y[i], std::min(block, y.size() - i));
        outs.push_back(std::move(y));
    }
    std::size_t diff37 = 0, diff480 = 0;
    for (std::size_t i = 0; i < x.size(); ++i) {
        diff37 += outs[1][i] != outs[0][i];
        diff480 += outs[2][i] != outs[0][i];
    }
    std::printf("  chain over %zu samples: block 37 differs at %zu, block 480 at %zu samples; peak %.3f\n", x.size(), diff37,
                diff480, peakAbs(outs[0]));
    CHECK(diff37 == 0);
    CHECK(diff480 == 0);
    CHECK(allFinite(outs[0]));
}

// ---------------------------------------------------------------------------------------
// Assembled chain (ta::VocalChain).

// Synthetic singing: syllables of a harmonic voice (12 harmonics, 1/k, light 5.5 Hz
// vibrato) on a few notes, 0.3-0.7 s long with 20 ms attack / 80 ms release and levels
// over 6 dB, some starting with an 80 ms "s" (band-passed noise around 6.7 kHz), gaps of
// 80-230 ms, room noise 60 dB under the peak throughout. Scaled to the given peak.
static std::vector<float> song(double peakDbfs, double seconds, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::normal_distribution<double> g(0.0, 1.0);
    const double notes[] = {196.0, 220.0, 246.94, 261.63, 293.66, 329.63};
    std::vector<double> y(at(seconds), 0.0);
    ta::fx::Biquad sibBand = ta::fx::Biquad::bandpass(kRate, 6700.0, 1.5);
    std::size_t pos = at(0.3);
    double phase = 0;
    while (pos < y.size()) {
        const double hz = notes[rng() % 6];
        const double amp = std::pow(10.0, -6.0 * u(rng) / 20.0);
        if (u(rng) < 0.4) {  // sibilant consonant before the vowel
            const std::size_t n = at(0.08);
            for (std::size_t i = 0; i < n && pos < y.size(); ++i, ++pos) {
                const double env = std::min(1.0, std::min(i, n - i) / (double)at(0.01));
                y[pos] += 1.2 * amp * env * sibBand.run(g(rng));
            }
        }
        const std::size_t len = at(0.3 + 0.4 * u(rng));
        for (std::size_t i = 0; i < len && pos < y.size(); ++i, ++pos) {
            const double t = static_cast<double>(i) / kRate;
            const double env = std::min(1.0, i / (double)at(0.02)) * std::min(1.0, (len - i) / (double)at(0.08));
            double s = 0;
            for (int k = 1; k <= 12; ++k) s += std::sin(k * phase) / k;
            y[pos] += amp * env * s;
            phase += 2 * kPi * hz * std::pow(2.0, 15.0 / 1200.0 * std::sin(2 * kPi * 5.5 * t)) / kRate;
        }
        pos += at(0.08 + 0.15 * u(rng));
    }
    double peak = 0;
    for (auto& v : y) {
        v += 0.002 * g(rng);  // room noise (~-60 dB re the peak)
        peak = std::max(peak, std::fabs(v));
    }
    const double scale = std::pow(10.0, peakDbfs / 20.0) / peak;
    std::vector<float> x(y.size());
    for (std::size_t i = 0; i < y.size(); ++i) x[i] = static_cast<float>(y[i] * scale);
    return x;
}

static std::vector<float> runChain(int level, const std::vector<float>& x, std::size_t block = 480) {
    ta::VocalChain c(kRate);
    c.setLevel(level);
    std::vector<float> y(x.size());
    for (std::size_t i = 0; i < x.size(); i += block) c.process(&x[i], &y[i], std::min(block, x.size() - i));
    return y;
}

// Integrated loudness (ITU-R BS.1770-4 at 48 kHz: K-weighting, 400 ms blocks with 75 %
// overlap, absolute gate -70 LUFS, relative gate -10 LU).
static double lufs(const std::vector<float>& x, std::size_t from, std::size_t to) {
    ta::fx::Biquad shelf, hp;
    shelf.b0 = 1.53512485958697, shelf.b1 = -2.69169618940638, shelf.b2 = 1.19839281085285;
    shelf.a1 = -1.69065929318241, shelf.a2 = 0.73248077421585;
    hp.b0 = 1, hp.b1 = -2, hp.b2 = 1, hp.a1 = -1.99004745483398, hp.a2 = 0.99007225036621;
    std::vector<double> k(to - from);
    for (std::size_t i = from; i < to; ++i) {
        const double v = hp.run(shelf.run(x[i]));
        k[i - from] = v * v;
    }
    std::vector<double> blocks;
    for (std::size_t b = 0; b + at(0.4) <= k.size(); b += at(0.1)) {
        double s = 0;
        for (std::size_t i = b; i < b + at(0.4); ++i) s += k[i];
        blocks.push_back(s / static_cast<double>(at(0.4)));
    }
    auto gated = [&](double gateLufs) {
        double s = 0;
        int n = 0;
        for (double p : blocks)
            if (-0.691 + 10 * std::log10(p + 1e-30) > gateLufs) s += p, ++n;
        return n ? s / n : 1e-30;
    };
    const double rel = -0.691 + 10 * std::log10(gated(-70.0)) - 10.0;
    return -0.691 + 10 * std::log10(gated(rel));
}

static double centsOff(double hz, double ref) { return 1200.0 * std::log2(hz / ref); }

static void chain_latency_budget() {
    ta::VocalChain c(kRate);
    const auto L = c.latency();
    std::printf("  latency() %lld samples (%.3f ms)\n", static_cast<long long>(L), 1000.0 * L / kRate);
    CHECK(L >= 8 + 48 && L <= 72);

    // Level 0: the input delayed by exactly latency(), bit for bit.
    auto x = song(-6.0, 1.0, 11);
    auto y0 = runChain(0, x, 37);
    std::size_t bad = 0;
    for (std::size_t n = 0; n < x.size(); ++n) bad += y0[n] != (n >= static_cast<std::size_t>(L) ? x[n - L] : 0.0f);
    std::printf("  level 0: %zu samples differ from the input delayed by latency()\n", bad);
    CHECK(bad == 0);

    // The processed path lines up with that delay: cross-correlation peak of input and ON
    // output on broadband noise (the tuner passes unvoiced sound as a plain delay).
    auto nx = noise(1.0, -20.0, 5);
    auto ny = runChain(1, nx);
    long best = 0;
    double bestR = -1e300;
    for (long lag = 0; lag <= 200; ++lag) {
        double r = 0;
        for (std::size_t n = at(0.3); n < nx.size(); ++n) r += static_cast<double>(nx[n - lag]) * ny[n];
        if (r > bestR) bestR = r, best = lag;
    }
    std::printf("  ON output vs input: cross-correlation peak at %ld samples\n", best);
    CHECK(std::labs(best - static_cast<long>(L)) <= 2);
}

static void chain_block_size_invariant() {
    auto x = song(-6.0, 4.0, 21);
    for (int level : {1, 2}) {
        auto ref = runChain(level, x, 1);
        std::printf("  %s:", level == 1 ? "ON" : "MAX");
        for (std::size_t block : {std::size_t{37}, std::size_t{144}, std::size_t{480}, std::size_t{65536}}) {
            auto y = runChain(level, x, block);
            std::size_t diff = 0;
            for (std::size_t i = 0; i < x.size(); ++i) diff += y[i] != ref[i];
            std::printf(" block %zu differs at %zu;", block, diff);
            CHECK(diff == 0);
        }
        std::printf(" peak %.3f\n", peakAbs(ref));
        CHECK(allFinite(ref));
    }
}

static void chain_levels_match_across_gain() {
    for (int level : {1, 2}) {
        const auto quiet = song(-30.0, 10.0, 31), loud = song(-6.0, 10.0, 31);
        const auto yq = runChain(level, quiet), yl = runChain(level, loud);
        const double rq = rmsDb(yq, at(4.0), yq.size()), rl = rmsDb(yl, at(4.0), yl.size());
        const double pq = 20 * std::log10(peakAbs(yq)), pl = 20 * std::log10(peakAbs(yl));
        const double lq = lufs(yq, at(4.0), yq.size()), ll = lufs(yl, at(4.0), yl.size());
        std::printf("  %s: -30 dBFS peak in -> RMS %.2f dBFS, %.2f LUFS, peak %.2f dBFS; -6 dBFS peak in -> RMS %.2f dBFS, %.2f LUFS, peak %.2f dBFS; diff %.2f dB\n",
                    level == 1 ? "ON" : "MAX", rq, lq, pq, rl, ll, pl, std::fabs(rq - rl));
        CHECK(std::fabs(rq - rl) <= 4.0);
        CHECK(pq <= -1.0 && pl <= -1.0);
        CHECK(std::fabs(ll + 16.0) <= 3.0);  // make-up: vocal alone near -16 LUFS
    }
}

static void chain_reverb_tail_decays() {
    for (int level : {1, 2}) {
        auto x = voice(220.0, 0.5, -18.0);
        const std::size_t end = x.size();
        append(x, std::vector<float>(at(3.0), 0.0f));
        const auto y = runChain(level, x);
        const double at200 = rmsDb(y, end + at(0.2), end + at(0.25));
        std::size_t below = y.size();  // first 50 ms window from which on the RMS stays under -60 dBFS
        for (std::size_t w = y.size() - at(0.05); w >= end; w -= at(0.01)) {
            if (rmsDb(y, w, w + at(0.05)) > -60.0) break;
            below = w;
        }
        const double after2 = 20 * std::log10(peakAbs(y, end + at(2.0)) + 1e-30);
        std::printf("  %s: tail 200 ms after the tone %.2f dBFS; under -60 dBFS RMS from %.3f s; peak after 2 s %.2f dBFS\n",
                    level == 1 ? "ON" : "MAX", at200, (below - end) / kRate, after2);
        CHECK(at200 > -50.0);
        CHECK(after2 < -60.0);
        CHECK(allFinite(y));
    }
    // MAX: the 250 ms delay repeats. A short broadband burst, then the output's
    // autocorrelation over 100-400 ms lags peaks at the delay time.
    for (int level : {1, 2}) {
        auto x = noise(0.04, -12.0, 9);
        append(x, std::vector<float>(at(1.5), 0.0f));
        const auto y = runChain(level, x);
        long best = 0;
        double bestR = -1e300, r0 = 0;
        for (const float v : y) r0 += static_cast<double>(v) * v;
        for (long lag = static_cast<long>(at(0.1)); lag <= static_cast<long>(at(0.4)); ++lag) {
            double r = 0;
            for (std::size_t n = lag; n < y.size(); ++n) r += static_cast<double>(y[n - lag]) * y[n];
            if (r > bestR) bestR = r, best = lag;
        }
        std::printf("  %s burst: autocorrelation peak over 100-400 ms at %.2f ms (normalised %.3f)\n",
                    level == 1 ? "ON" : "MAX", 1000.0 * best / kRate, bestR / r0);
        if (level == 2) CHECK(std::fabs(1000.0 * best / kRate - 250.0) <= 2.0);
    }
}

static void chain_tunes_pitch() {
    const double target = 220.0, sung = target * std::pow(2.0, -30.0 / 1200.0);
    for (int level : {1, 2}) {
        auto x = voice(sung, 2.5, -18.0);
        const auto y = runChain(level, x);
        ta::Yin yin(2048, 40, 1200, 0.1f);
        double worst = 0;
        int n = 0;
        for (std::size_t s = at(0.5); s + yin.span() <= y.size(); s += at(0.1), ++n) {
            const auto e = yin.estimate(&y[s], 0.5f, 0.0f);
            const double c = e.voiced ? centsOff(kRate / e.periodSamples, target) : 1e9;
            worst = std::max(worst, std::fabs(c));
        }
        std::printf("  %s: input %+.1f c, output worst %.2f c from the target over %d windows after 0.5 s\n",
                    level == 1 ? "ON" : "MAX", centsOff(sung, target), worst, n);
        CHECK(worst <= 10.0);
    }
}

// Pre-singing bleed (a beat with a guide vocal in the headphones, picked up by the mic):
// gappy voice-like sound at -60 dBFS RMS that the expander lets through between its gaps,
// then the singer comes in at a normal level. The AutoLevel may creep up on the bleed, but
// the excess must come off fast: within 0.5 s of the first phrase the 1176 is back to
// normal gain reduction instead of crushing the phrase for seconds.
static void chain_first_phrase_after_bleed() {
    auto bleed = song(-6.0, 10.0, 51);
    const double scale = std::pow(10.0, (-60.0 - rmsDb(bleed, 0, bleed.size())) / 20.0);
    for (auto& v : bleed) v = static_cast<float>(v * scale);
    const auto sing = song(-6.0, 4.0, 52);
    for (const bool withBleed : {false, true}) {
        std::vector<float> x;
        if (withBleed) append(x, bleed);
        const std::size_t start = x.size() + at(0.3);  // song() starts singing after 0.3 s
        append(x, sing);
        ta::VocalChain c(kRate);
        c.setLevel(1);
        double alAtStart = 0, grFirst = 0, grAfter = 0, alMaxBleed = -1e9;
        for (std::size_t i = 0; i < x.size(); ++i) {
            float y;
            c.process(&x[i], &y, 1);
            if (i < start) alMaxBleed = std::max(alMaxBleed, c.autoLevel().gainDb());
            if (i == start) alAtStart = c.autoLevel().gainDb();
            if (i >= start && i < start + at(0.5)) grFirst = std::max(grFirst, c.comp().grDb());
            if (i >= start + at(0.5) && i < start + at(3.0)) grAfter = std::max(grAfter, c.comp().grDb());
        }
        std::printf("  %s: AutoLevel max before singing %+.1f dB, at singing start %+.1f dB; 1176 GR max first 0.5 s %.1f dB, 0.5-3 s %.1f dB\n",
                    withBleed ? "10 s bleed at -60 dBFS then voice" : "voice alone", alMaxBleed, alAtStart, grFirst, grAfter);
        CHECK(grAfter <= 10.0);
    }
    // The bleed's creep comes off within a syllable: AutoLevel cuts much faster than it boosts.
}

static void chain_silence_stays_silent() {
    for (int level : {0, 1, 2}) {
        const auto y = runChain(level, std::vector<float>(at(3.0), 0.0f));
        std::printf("  level %d, digital silence: max |out| %.3g\n", level, peakAbs(y));
        CHECK(peakAbs(y) == 0.0 || 20 * std::log10(peakAbs(y)) < -90.0);
        CHECK(allFinite(y));
    }
    // After singing: the tails die away to (near) zero, never denormal or NaN.
    for (int level : {1, 2}) {
        auto x = song(-6.0, 2.0, 41);
        append(x, std::vector<float>(at(8.0), 0.0f));
        const auto y = runChain(level, x);
        std::size_t denormal = 0;
        for (float v : y) denormal += v != 0.0f && std::fabs(v) < FLT_MIN;
        const double last = peakAbs(y, y.size() - at(2.0));
        std::printf("  %s, song then 8 s silence: max |out| over the last 2 s %.3g, denormal outputs %zu\n",
                    level == 1 ? "ON" : "MAX", last, denormal);
        CHECK(last == 0.0 || 20 * std::log10(last) < -90.0);
        CHECK(denormal == 0);
        CHECK(allFinite(y));
    }
}


// ---- NoiseGate (auto-floor gate in front of every engine) ----------------------------

static double frameDb(const std::vector<float>& v, std::size_t k) { return rmsDb(v, k * at(0.02), (k + 1) * at(0.02)); }

static void gate_cuts_steady_noise() {
    ta::fx::NoiseGate g(kRate);
    const auto x = noise(3.0, -65.0, 11);
    const auto y = run(g, x);
    const double out = rmsDb(y, at(2.0), at(3.0));
    std::printf("  -65 dBFS noise -> last second %.1f dBFS (floor %.1f)\n", out, g.floorDb());
    CHECK(out <= -93.0);
}

static void gate_passes_voice_after_noise() {
    ta::fx::NoiseGate g(kRate);
    auto x = noise(1.0, -65.0, 12);
    const std::size_t on = x.size();
    append(x, voice(220.0, 2.0, -20.0));
    const auto y = run(g, x);
    const double d = rmsDb(y, on + at(0.02), x.size()) - rmsDb(x, on + at(0.02), x.size());
    std::printf("  voice after noise: change %+.3f dB\n", d);
    CHECK(std::fabs(d) <= 0.5);
}

static void gate_floor_does_not_creep() {
    ta::fx::NoiseGate g(kRate);
    const auto n = noise(1.0, -65.0, 13);
    for (float v : n) g.tick(v);
    const double before = g.floorDb();
    const auto x = voice(220.0, 30.0, -20.0);
    for (float v : x) g.tick(v);
    std::printf("  floor after noise %.1f dBFS, after 30 s of voice %.1f dBFS\n", before, g.floorDb());
    CHECK(g.floorDb() <= before + 1.0);
}

static void gate_soft_onset() {
    ta::fx::NoiseGate g(kRate);
    auto x = noise(2.0, -60.0, 14);
    const std::size_t on = x.size();
    // voice level ramps -55 -> -30 dBFS over 200 ms, then holds -30 for 0.5 s, noise underneath
    auto v = voice(220.0, 0.7, 0.0);
    for (std::size_t i = 0; i < v.size(); ++i) {
        const double t = static_cast<double>(i) / kRate;
        const double db = t < 0.2 ? -55.0 + 25.0 * t / 0.2 : -30.0;
        v[i] = static_cast<float>(v[i] * std::pow(10.0, db / 20.0));
    }
    const auto under = noise(0.7, -60.0, 15);
    for (std::size_t i = 0; i < v.size(); ++i) v[i] += under[i];
    append(x, v);
    std::vector<float> y(x.size()), floors(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) { y[i] = g.tick(x[i]); floors[i] = static_cast<float>(g.floorDb()); }
    bool first = true;
    double worstFirst = 0, worstRest = 0;
    for (std::size_t k = on / at(0.02); (k + 1) * at(0.02) <= x.size(); ++k) {
        const double in = frameDb(x, k);
        if (in < floors[k * at(0.02)] + 15.0) continue;
        const double d = frameDb(y, k) - in;
        if (first) { worstFirst = d; first = false; }
        else if (std::fabs(d) > std::fabs(worstRest)) worstRest = d;
    }
    std::printf("  soft onset: first voiced frame %+.2f dB, worst later frame %+.3f dB\n", worstFirst, worstRest);
    CHECK(!first);
    CHECK(worstFirst >= -3.0);
    CHECK(std::fabs(worstRest) <= 0.5);
}

static void gate_no_clicks() {
    ta::fx::NoiseGate g(kRate);
    std::vector<float> x;
    for (int r = 0; r < 5; ++r) {
        auto burst = sine(440.0, 0.3, -20.0);
        const auto n1 = noise(0.3, -65.0, 20 + r);
        for (std::size_t i = 0; i < burst.size(); ++i) burst[i] += n1[i];
        append(x, burst);
        append(x, noise(0.7, -65.0, 40 + r));
    }
    const double maxStep = 30.0 * (1.0 - std::exp(-1.0 / (0.001 * kRate))) + 1e-9;
    double prev = g.gainDb(), worst = 0;
    bool finite = true;
    for (float v : x) {
        const float y = g.tick(v);
        finite = finite && std::isfinite(y);
        worst = std::max(worst, std::fabs(g.gainDb() - prev));
        prev = g.gainDb();
    }
    std::printf("  largest gain step %.3f dB/sample (limit %.3f)\n", worst, maxStep);
    CHECK(finite);
    CHECK(worst <= maxStep);
}

static void gate_disable_ramps() {
    ta::fx::NoiseGate g(kRate);
    for (float v : noise(1.0, -65.0, 16)) g.tick(v);
    CHECK(g.gainDb() <= -29.0);
    g.setEnabled(false);
    const double maxStep = 30.0 * (1.0 - std::exp(-1.0 / (0.001 * kRate))) + 1e-9;
    double prev = g.gainDb(), worst = 0;
    const auto n = noise(0.01, -65.0, 17);
    for (float v : n) {
        g.tick(v);
        worst = std::max(worst, std::fabs(g.gainDb() - prev));
        prev = g.gainDb();
    }
    std::printf("  disabled: gain after 10 ms %+.3f dB, largest step %.3f dB\n", g.gainDb(), worst);
    CHECK(g.gainDb() >= -0.1);
    CHECK(worst <= maxStep);
}

static void gate_block_size_invariant() {
    auto x = noise(1.0, -65.0, 18);
    append(x, voice(220.0, 0.5, -25.0));
    append(x, noise(1.0, -65.0, 19));
    std::vector<std::vector<float>> outs;
    for (std::size_t block : {std::size_t{1}, std::size_t{64}, std::size_t{1000}}) {
        ta::fx::NoiseGate g(kRate);
        std::vector<float> y(x.size());
        for (std::size_t s = 0; s < x.size(); s += block)
            for (std::size_t i = s; i < std::min(x.size(), s + block); ++i) y[i] = g.tick(x[i]);
        outs.push_back(y);
    }
    CHECK(outs[0] == outs[1]);
    CHECK(outs[0] == outs[2]);
}

static void gate_hint_clamps() {
    ta::fx::NoiseGate g(kRate);
    g.setFloorHint(-100.0);
    CHECK(g.floorDb() == -80.0);
    g.setFloorHint(-20.0);
    CHECK(g.floorDb() == -45.0);
    g.setFloorHint(-62.5);
    CHECK(g.floorDb() == -62.5);
    g.reset();
    CHECK(g.floorDb() == -50.0);
    CHECK(!g.open());
}

static void gate_hint_starts_closed() {
    ta::fx::NoiseGate g(kRate);
    g.setFloorHint(-65.0);
    const auto x = noise(0.2, -65.0, 23);
    const auto y = run(g, x);
    const double out = rmsDb(y, 0, at(0.2));
    std::printf("  hint -65, -65 dBFS noise from the first sample: first 200 ms %.1f dBFS\n", out);
    CHECK(!g.open());
    CHECK(out <= -90.0);
}

static void gate_recovers_after_input_dip() {
    struct Dip { double seconds, level; } dips[] = {{0.2, -200.0}, {0.5, -80.0}, {3.0, -200.0}};
    for (const auto& dip : dips) {
        ta::fx::NoiseGate g(kRate);
        for (float v : noise(2.0, -65.0, 31)) g.tick(v);
        if (dip.level < -150) for (std::size_t i = 0; i < at(dip.seconds); ++i) g.tick(0.0f);
        else for (float v : noise(dip.seconds, dip.level, 32)) g.tick(v);
        const auto after = noise(60.0, -65.0, 33);
        const auto y = run(g, after);
        const double out = rmsDb(y, at(59.0), at(60.0));
        std::printf("  dip %.1f s at %.0f dBFS: last second of 60 s noise %.1f dBFS (floor %.1f)\n", dip.seconds,
                    dip.level, out, g.floorDb());
        CHECK(out <= -90.0);
    }
}

// ---- SpectralDenoiser (live monitor: takes the noise out while the gate is open) -------

static std::vector<float> runDenoiser(ta::fx::SpectralDenoiser& d, const std::vector<float>& x, bool learn) {
    std::vector<float> y(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) y[i] = d.tick(x[i], learn);
    return y;
}

// Worst |y[i] - x[i - latency]| from `from` on.
static double delayedError(const std::vector<float>& x, const std::vector<float>& y, std::size_t latency,
                           std::size_t from) {
    double worst = 0;
    for (std::size_t i = std::max(from, latency); i < y.size(); ++i)
        worst = std::max(worst, std::fabs(static_cast<double>(y[i]) - x[i - latency]));
    return worst;
}

static void denoiser_is_transparent_before_learning() {
    ta::fx::SpectralDenoiser d(kRate);
    auto x = voice(220.0, 0.5, -20.0);
    const auto n = noise(0.5, -60.0, 51);
    for (std::size_t i = 0; i < x.size(); ++i) x[i] += n[i];
    const auto y = runDenoiser(d, x, false);
    const double err = delayedError(x, y, d.latency(), 0);
    std::printf("  latency %zu frames (%.2f ms), worst error %.2e\n", d.latency(), 1000.0 * d.latency() / kRate, err);
    CHECK(d.latency() <= at(0.006));
    CHECK(err <= 1e-5);
}

static void denoiser_cuts_learned_noise() {
    ta::fx::SpectralDenoiser d(kRate);
    const auto x = noise(3.0, -59.0, 52);
    const auto y = runDenoiser(d, x, true);
    const double out = rmsDb(y, at(2.0), at(3.0));
    std::printf("  -59 dBFS noise -> last second %.1f dBFS\n", out);
    CHECK(out <= -59.0 - 15.0);
}

static void denoiser_cleans_noise_under_voice() {
    ta::fx::SpectralDenoiser d(kRate);
    runDenoiser(d, noise(1.0, -59.0, 53), true);  // learned while the gate was closed
    const auto v = voice(220.0, 2.0, -22.0);
    const auto n = noise(2.0, -59.0, 54);
    std::vector<float> x(v.size());
    for (std::size_t i = 0; i < x.size(); ++i) x[i] = v[i] + n[i];
    const auto y = runDenoiser(d, x, false);  // gate open: no learning
    const std::size_t lat = d.latency(), from = at(0.5);
    std::vector<float> residual(y.size() - from);
    for (std::size_t i = from; i < y.size(); ++i) residual[i - from] = y[i] - v[i - lat];
    // Above 3 kHz the voice (8 harmonics of 220 Hz) has no energy: the noise there must go.
    // Below, the bins under the harmonics keep theirs (masked by the voice).
    std::vector<float> noiseHf(n.begin() + from - lat, n.end() - lat);
    for (auto* s : {&residual, &noiseHf}) {
        auto a = ta::fx::Biquad::highpass(kRate, 3000.0, 0.707), b = a;
        for (auto& e : *s) e = b.tick(a.tick(e));
    }
    const std::size_t settle = at(0.05);
    const double res = rmsDb(residual, settle, residual.size()), was = rmsDb(noiseHf, settle, noiseHf.size());
    std::vector<float> vy(y.begin() + from, y.end()), vv(v.begin() + from - lat, v.end() - lat);
    const double change = rmsDb(vy, 0, vy.size()) - rmsDb(vv, 0, vv.size());
    std::printf("  noise above 3 kHz under voice %.1f -> %.1f dBFS, voice level change %+.2f dB\n", was, res, change);
    CHECK(res <= was - 15.0);
    CHECK(std::fabs(change) <= 0.5);
}

static void denoiser_disable_returns_to_transparent() {
    ta::fx::SpectralDenoiser d(kRate);
    runDenoiser(d, noise(1.0, -59.0, 55), true);
    d.setEnabled(false);
    const auto x = noise(0.5, -59.0, 56);
    const auto y = runDenoiser(d, x, false);
    const double err = delayedError(x, y, d.latency(), at(0.1));
    std::printf("  disabled: worst error after 100 ms %.2e\n", err);
    CHECK(err <= 1e-5);
    d.setEnabled(true);
    const auto y2 = runDenoiser(d, noise(1.0, -59.0, 57), false);  // keeps what it learned
    const double out = rmsDb(y2, at(0.5), at(1.0));
    std::printf("  re-enabled: %.1f dBFS\n", out);
    CHECK(out <= -59.0 - 15.0);
}

static void denoiser_learns_only_when_told() {
    ta::fx::SpectralDenoiser d(kRate);
    runDenoiser(d, noise(1.0, -59.0, 58), true);
    runDenoiser(d, voice(220.0, 3.0, -15.0), false);  // a long phrase must not become "noise"
    const auto v = voice(220.0, 1.0, -22.0);
    const auto y = runDenoiser(d, v, false);
    const std::size_t lat = d.latency();
    std::vector<float> vy(y.begin() + at(0.3), y.end()), vv(v.begin() + at(0.3) - lat, v.end() - lat);
    const double change = rmsDb(vy, 0, vy.size()) - rmsDb(vv, 0, vv.size());
    std::printf("  voice after a long phrase: change %+.2f dB\n", change);
    CHECK(std::fabs(change) <= 0.5);
}

static void denoiser_silence_and_reset() {
    ta::fx::SpectralDenoiser d(kRate);
    const std::vector<float> z(at(1.0), 0.0f);
    const auto y = runDenoiser(d, z, true);
    CHECK(allFinite(y));
    CHECK(peakAbs(y) == 0.0);
    runDenoiser(d, noise(1.0, -59.0, 59), true);
    d.reset();
    const auto x = noise(0.3, -59.0, 60);
    CHECK(delayedError(x, runDenoiser(d, x, false), d.latency(), 0) <= 1e-5);
}

int main() {
    std::printf("expander_reduces_noise_without_pumping\n");
    expander_reduces_noise_without_pumping();
    std::printf("hum_notch_cuts_60hz\n");
    hum_notch_cuts_60hz();
    std::printf("deesser_cuts_sibilance_only\n");
    deesser_cuts_sibilance_only();
    std::printf("compressors_reduce_dynamic_range\n");
    compressors_reduce_dynamic_range();
    std::printf("autolevel_converges_and_holds_in_silence\n");
    autolevel_converges_and_holds_in_silence();
    std::printf("limiter_ceiling\n");
    limiter_ceiling();
    std::printf("saturator_and_exciter_are_gentle\n");
    saturator_and_exciter_are_gentle();
    std::printf("additive_eq_stops_boosting_above_15khz\n");
    additive_eq_stops_boosting_above_15khz();
    std::printf("blocks_are_block_size_invariant\n");
    blocks_are_block_size_invariant();
    std::printf("chain_latency_budget\n");
    chain_latency_budget();
    std::printf("chain_block_size_invariant\n");
    chain_block_size_invariant();
    std::printf("chain_levels_match_across_gain\n");
    chain_levels_match_across_gain();
    std::printf("chain_reverb_tail_decays\n");
    chain_reverb_tail_decays();
    std::printf("chain_tunes_pitch\n");
    chain_tunes_pitch();
    std::printf("chain_first_phrase_after_bleed\n");
    chain_first_phrase_after_bleed();
    std::printf("chain_silence_stays_silent\n");
    chain_silence_stays_silent();
    std::printf("gate_cuts_steady_noise\n");
    gate_cuts_steady_noise();
    std::printf("gate_passes_voice_after_noise\n");
    gate_passes_voice_after_noise();
    std::printf("gate_floor_does_not_creep\n");
    gate_floor_does_not_creep();
    std::printf("gate_soft_onset\n");
    gate_soft_onset();
    std::printf("gate_no_clicks\n");
    gate_no_clicks();
    std::printf("gate_disable_ramps\n");
    gate_disable_ramps();
    std::printf("gate_block_size_invariant\n");
    gate_block_size_invariant();
    std::printf("gate_hint_clamps\n");
    gate_hint_clamps();
    std::printf("gate_hint_starts_closed\n");
    gate_hint_starts_closed();
    std::printf("gate_recovers_after_input_dip\n");
    gate_recovers_after_input_dip();
    std::printf("denoiser_is_transparent_before_learning\n");
    denoiser_is_transparent_before_learning();
    std::printf("denoiser_cuts_learned_noise\n");
    denoiser_cuts_learned_noise();
    std::printf("denoiser_cleans_noise_under_voice\n");
    denoiser_cleans_noise_under_voice();
    std::printf("denoiser_disable_returns_to_transparent\n");
    denoiser_disable_returns_to_transparent();
    std::printf("denoiser_learns_only_when_told\n");
    denoiser_learns_only_when_told();
    std::printf("denoiser_silence_and_reset\n");
    denoiser_silence_and_reset();
    if (failures) { std::printf("%d check(s) failed\n", failures); return 1; }
    std::printf("all vocal tests passed\n");
    return 0;
}
