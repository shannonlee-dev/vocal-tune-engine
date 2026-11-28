// mode3 vocal effect blocks (src/dsp/vocal_fx.h): expander, hum filter, de-esser,
// compressors, auto level, limiter, saturator/exciter and block-size invariance.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "dsp/vocal_fx.h"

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
        auto x = voice(220.0, 6.0, -30.0);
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
        std::printf("  -30 dBFS voice 6 s: output %.2f dBFS (gain %+.2f dB); silence 2 s: gain moved %.3f dB\n", out, g0, worst);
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
    if (failures) { std::printf("%d check(s) failed\n", failures); return 1; }
    std::printf("all vocal tests passed\n");
    return 0;
}
