// Hard-tune DSP: pitch snapping accuracy, unvoiced transparency, fixed latency.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "dsp/hard_tune.h"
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

static void snaps_off_pitch_tones_to_nearest_semitone() {
    struct Case { double in, expect; } cases[] = {
        {226.0, 220.0},     // +46 cents above A3 -> A3
        {212.0, 207.652},   // closer to G#3 than A3
        {150.0, 146.832},   // D3 region
        {440.0 * std::pow(2.0, 0.3 / 12), 440.0},
        {98.0, 97.999},     // low male G2
        {660.0, 659.255},   // high E5
    };
    for (auto c : cases) {
        // Expected = nearest equal-tempered note, computed independently.
        const double midi = 69 + 12 * std::log2(c.in / 440.0);
        const double expect = 440.0 * std::pow(2.0, (std::lround(midi) - 69) / 12.0);
        auto x = tone(c.in, 1.5);
        std::vector<float> y(x.size());
        ta::HardTune tune(kRate);
        tune.process(x.data(), y.data(), x.size());
        const double got = measureHz(y, static_cast<std::size_t>(0.9 * kRate));
        const double err = cents(got, expect);
        std::printf("  in %.2f Hz -> out %.2f Hz (target %.2f, error %+.1f cents)\n", c.in, got, expect, err);
        CHECK(std::fabs(err) < 10.0);
    }
}

static void unvoiced_noise_passes_bit_exact_after_fixed_latency() {
    std::mt19937 rng(7);
    std::normal_distribution<float> n(0.0f, 0.05f);
    std::vector<float> x(48000), y(48000);
    for (auto& v : x) v = n(rng);
    ta::HardTune tune(kRate);
    tune.process(x.data(), y.data(), x.size());
    const auto L = static_cast<std::size_t>(tune.latency());
    double maxErr = 0;
    for (std::size_t i = L + 2048; i < x.size(); ++i) maxErr = std::max(maxErr, (double)std::fabs(y[i] - x[i - L]));
    std::printf("  noise: latency %zu frames (%.2f ms), max reconstruction error %.2e\n", L, 1000.0 * L / kRate, maxErr);
    CHECK(L == 144);  // 3.0 ms @48k live (files use 1024)
    CHECK(maxErr < 1e-5);
}

static void silence_stays_silent_and_block_size_does_not_matter() {
    auto x = tone(230, 1.0);
    std::vector<float> a(x.size()), b(x.size());
    ta::HardTune t1(kRate), t2(kRate);
    t1.process(x.data(), a.data(), x.size());
    for (std::size_t i = 0; i < x.size(); i += 37) {
        std::size_t n = std::min<std::size_t>(37, x.size() - i);
        t2.process(&x[i], &b[i], n);
    }
    double diff = 0;
    for (std::size_t i = 0; i < x.size(); ++i) diff = std::max(diff, (double)std::fabs(a[i] - b[i]));
    CHECK(diff == 0.0);  // live (small blocks) == offline (whole file)
    std::vector<float> z(24000, 0.0f), o(24000, 1.0f);
    ta::HardTune t3(kRate);
    t3.process(z.data(), o.data(), z.size());
    double peak = 0;
    for (float v : o) peak = std::max(peak, (double)std::fabs(v));
    CHECK(peak == 0.0);
}

static void works_at_44100() {
    const double rate = 44100;
    std::vector<float> x(static_cast<std::size_t>(rate * 1.5));
    double phase = 0;
    for (auto& v : x) {
        double s = 0;
        for (int k = 1; k <= 8; ++k) s += std::sin(k * phase) / k;
        v = static_cast<float>(0.15 * s);
        phase += 2 * kPi * 305.0 / rate;  // between D#4 (311.1) and D4 (293.7)
    }
    std::vector<float> y(x.size());
    ta::HardTune tune(rate);
    tune.process(x.data(), y.data(), x.size());
    ta::Yin yin(2048, 40, 1200, 0.1f);
    auto e = yin.estimate(&y[static_cast<std::size_t>(0.9 * rate)], 0.5f, 0.0f);
    const double got = rate / e.periodSamples;
    std::printf("  44.1 kHz: 305 Hz -> %.2f Hz (expect 311.13)\n", got);
    CHECK(std::fabs(cents(got, 311.127)) < 10.0);
}

static void cpu_budget() {
    auto x = tone(200, 10.0);
    std::vector<float> y(x.size());
    ta::HardTune tune(kRate);
    auto t0 = std::chrono::steady_clock::now();
    tune.process(x.data(), y.data(), x.size());
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("  CPU: 10 s of audio in %.3f s (%.1f%% of one core)\n", s, 100 * s / 10.0);
    CHECK(s < 2.0);
}

// An A-minor melody sung loosely (every note 25-40 cents off), then an
// out-of-key A#3. Chromatic tuning keeps the A#; MAX snaps it into the key.
static std::vector<double> sungPitches(float strength, int* key) {
    struct Note { double midi, seconds; };
    std::vector<Note> melody = {{57.3, .5}, {60.35, .5}, {62.25, .5}, {64.4, .5}, {67.3, .5}, {65.3, .5},
                                {64.35, .5}, {59.3, .5}, {57.25, .5}, {59.35, .5}, {64.3, .5}, {57.3, .5},
                                {58.2, .8}};  // A#3 + 20 cents: not in A minor
    std::vector<float> x;
    double phase = 0;
    for (auto& nt : melody) {
        const double hz = 440.0 * std::pow(2.0, (nt.midi - 69) / 12);
        for (std::size_t i = 0; i < static_cast<std::size_t>(nt.seconds * kRate); ++i) {
            double s = 0;
            for (int k = 1; k <= 8; ++k) s += std::sin(k * phase) / k;
            x.push_back(static_cast<float>(0.12 * s));
            phase += 2 * kPi * hz / kRate;
        }
    }
    std::vector<float> y(x.size());
    ta::HardTune tune(kRate);
    tune.setStrength(strength);
    tune.process(x.data(), y.data(), x.size());
    *key = tune.keyTonic();
    // Pitch in the middle of each note (output is delayed by the latency).
    std::vector<double> out;
    double t = 0;
    ta::Yin yin(2048, 40, 1200, 0.1f);
    for (auto& nt : melody) {
        const std::size_t mid = static_cast<std::size_t>((t + nt.seconds * 0.6) * kRate) + tune.latency();
        auto e = yin.estimate(&y[std::min(mid, y.size() - yin.span())], 0.5f, 0.0f);
        out.push_back(69 + 12 * std::log2(kRate / e.periodSamples / 440.0));
        t += nt.seconds;
    }
    return out;
}

static void max_strength_snaps_to_the_detected_key() {
    int keyOn = 0, keyMax = 0;
    auto on = sungPitches(0.0f, &keyOn);
    auto mx = sungPitches(1.0f, &keyMax);
    std::printf("  last note sung A#3+20c: ON -> midi %.2f, MAX -> midi %.2f (key tonic %d = C major / A minor)\n",
                on.back(), mx.back(), keyMax);
    CHECK(keyOn == -1);
    CHECK(keyMax == 0);
    CHECK(std::fabs(on.back() - 58.0) < 0.1);   // chromatic keeps A#
    CHECK(std::fabs(mx.back() - 59.0) < 0.1);   // 58.2 in A minor -> nearest in-key note B (0.8 away)
    for (std::size_t i = 0; i + 1 < mx.size(); ++i) {
        CHECK(std::fabs(mx[i] - std::round(mx[i])) < 0.1);  // every note lands exactly
    }
}

// A smooth slide A3 -> C4 (after the key is known) must come out as hard steps.
static void max_turns_a_slide_into_steps() {
    for (float strength : {0.0f, 1.0f}) {
        std::vector<float> x;
        double phase = 0;
        auto sing = [&](double midiFrom, double midiTo, double seconds) {
            const std::size_t n = static_cast<std::size_t>(seconds * kRate);
            for (std::size_t i = 0; i < n; ++i) {
                const double m = midiFrom + (midiTo - midiFrom) * i / n;
                double s = 0;
                for (int k = 1; k <= 8; ++k) s += std::sin(k * phase) / k;
                x.push_back(static_cast<float>(0.12 * s));
                phase += 2 * kPi * 440.0 * std::pow(2.0, (m - 69) / 12) / kRate;
            }
        };
        for (double m : {57.0, 60.0, 62.0, 64.0, 59.0, 65.0, 67.0, 57.0}) sing(m, m, 0.4);  // establish A minor
        const std::size_t slideStart = x.size();
        sing(57.0, 60.0, 0.6);
        std::vector<float> y(x.size());
        ta::HardTune tune(kRate);
        tune.setStrength(strength);
        tune.process(x.data(), y.data(), x.size());
        ta::Yin yin(1024, 40, 900, 0.1f);
        int frames = 0, onNote = 0;
        std::vector<int> visited;
        for (std::size_t i = slideStart + tune.latency(); i + yin.span() < y.size(); i += 240) {
            auto e = yin.estimate(&y[i], 0.9f, 0.0f);  // skip windows straddling a step
            if (!e.voiced) continue;
            const double m = 69 + 12 * std::log2(kRate / e.periodSamples / 440.0);
            ++frames;
            if (std::fabs(m - std::round(m)) < 0.12) ++onNote;
            const int note = static_cast<int>(std::lround(m));
            if (visited.empty() || visited.back() != note) visited.push_back(note);
        }
        std::printf("  slide A3->C4 %s: notes visited", strength > 0 ? "MAX" : "ON ");
        for (int v : visited) std::printf(" %d", v);
        std::printf("  (%d%% of frames exactly on a note)\n", frames ? 100 * onNote / frames : 0);
        CHECK(frames > 0 && onNote * 100 / frames >= 80);
        if (strength > 0) {
            for (int v : visited) CHECK(v == 57 || v == 59 || v == 60);  // only in-key steps: A, B, C
        }
    }
}

// Manual beat key: active from the first note, and major vs minor really differ.
static double tunedMidi(double sungMidi, int tonic, bool minor, float strength, bool outOfKey = false) {
    auto x = tone(440.0 * std::pow(2.0, (sungMidi - 69) / 12), 0.8);
    std::vector<float> y(x.size());
    ta::HardTune tune(kRate);
    tune.setStrength(strength);
    tune.setKey(tonic, minor);
    tune.setOutOfKey(outOfKey);
    tune.process(x.data(), y.data(), x.size());
    return 69 + 12 * std::log2(measureHz(y, static_cast<std::size_t>(0.5 * kRate)) / 440.0);
}

static void manual_key_and_scale() {
    // C sung 20 cents sharp (60.2): A minor has C, A major has C# instead.
    const double aMinor = tunedMidi(60.2, 9, true, 0.0f);
    const double aMajor = tunedMidi(60.2, 9, false, 0.0f);
    // A#3 + 20c in A minor -> B, no 2-second key detection wait (0.8 s tone).
    const double outOfKey = tunedMidi(58.2, 9, true, 1.0f);
    // D major (D E F# G A B C#): F natural sung (65.0) is exactly between E and F#.
    const double dMajorF = tunedMidi(65.3, 2, false, 0.0f);
    std::printf("  manual key: C+20c in A minor -> %.2f, in A major -> %.2f; A#+20c in A minor (MAX) -> %.2f; F+30c in D major -> %.2f\n",
                aMinor, aMajor, outOfKey, dMajorF);
    CHECK(std::fabs(aMinor - 60) < 0.1);
    CHECK(std::fabs(aMajor - 61) < 0.1);
    CHECK(std::fabs(outOfKey - 59) < 0.1);
    CHECK(std::fabs(dMajorF - 66) < 0.1);
    ta::HardTune t(kRate);
    t.setKey(9, true);
    CHECK(t.keyTonic() == 0);   // A minor uses C major's notes
    t.setKey(-1, false);
    CHECK(t.keyTonic() == -1);  // back to automatic (chromatic at ON)
}

// Out-of-key mode: D#4 (not in E minor) held 10 cents sharp stays D#; strict snaps to E.
// A quick D -> E glide in the same mode does not stop on D# on the way.
static void out_of_key_mode_keeps_held_notes() {
    const double strict = tunedMidi(63.1, 4, true, 0.0f);
    const double loose = tunedMidi(63.1, 4, true, 0.0f, true);
    const double looseMax = tunedMidi(63.1, 4, true, 1.0f, true);
    const double inKey = tunedMidi(64.2, 4, true, 0.0f, true);  // in-key notes still snap
    std::printf("  out of key: D#+10c in E minor strict -> %.2f, loose -> %.2f (MAX %.2f); E+20c loose -> %.2f\n",
                strict, loose, looseMax, inKey);
    CHECK(std::fabs(strict - 64) < 0.1);
    CHECK(std::fabs(loose - 63) < 0.1);
    CHECK(std::fabs(looseMax - 63) < 0.1);
    CHECK(std::fabs(inKey - 64) < 0.1);

    std::vector<float> x;
    double phase = 0;
    auto sing = [&](double from, double to, double seconds) {
        const std::size_t n = static_cast<std::size_t>(seconds * kRate);
        for (std::size_t i = 0; i < n; ++i) {
            const double m = from + (to - from) * i / n;
            double v = 0;
            for (int k = 1; k <= 8; ++k) v += std::sin(k * phase) / k;
            x.push_back(static_cast<float>(0.12 * v));
            phase += 2 * kPi * 440.0 * std::pow(2.0, (m - 69) / 12) / kRate;
        }
    };
    sing(62, 62, 0.4);
    sing(62, 64, 0.1);  // ~30 ms within 30 cents of D#: too short to count
    sing(64, 64, 0.4);
    std::vector<float> y(x.size());
    ta::HardTune tune(kRate);
    tune.setKey(4, true);
    tune.setOutOfKey(true);
    tune.process(x.data(), y.data(), x.size());
    ta::Yin yin(1024, 40, 900, 0.1f);
    bool visitedDSharp = false;
    for (std::size_t i = tune.latency(); i + yin.span() < y.size(); i += 240) {
        auto e = yin.estimate(&y[i], 0.9f, 0.0f);
        if (!e.voiced) continue;
        const double m = 69 + 12 * std::log2(kRate / e.periodSamples / 440.0);
        if (std::fabs(m - 63) < 0.12) visitedDSharp = true;
    }
    std::printf("  out of key: quick D -> E glide %s on D#\n", visitedDSharp ? "STOPPED" : "did not stop");
    CHECK(!visitedDSharp);
}

// Voice-like source: glottal pulses with natural 1.5% cycle-to-cycle jitter and
// shimmer, through two vowel formants ("ah": 700 / 1220 Hz).
static std::vector<float> jitteryVowel(double hz, double seconds, unsigned seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> jitter(0.0, 0.015), shimmer(0.0, 0.05);
    const std::size_t n = static_cast<std::size_t>(seconds * kRate);
    std::vector<double> src(n, 0.0);
    double t = 0;
    while (t < static_cast<double>(n) - 1) {
        const std::size_t i = static_cast<std::size_t>(t);
        src[i] += 1.0 + shimmer(rng);
        t += kRate / hz * (1.0 + jitter(rng));
    }
    std::vector<float> out(n);
    // Two-pole resonators in series.
    auto resonate = [&](std::vector<double>& x, double f, double bw) {
        const double r = std::exp(-kPi * bw / kRate), c = 2 * r * std::cos(2 * kPi * f / kRate);
        double y1 = 0, y2 = 0;
        for (auto& v : x) { const double y = v + c * y1 - r * r * y2; y2 = y1; y1 = y; v = y; }
    };
    resonate(src, 700, 110);
    resonate(src, 1220, 120);
    double peak = 0;
    for (double v : src) peak = std::max(peak, std::fabs(v));
    for (std::size_t i = 0; i < n; ++i) out[i] = static_cast<float>(0.25 * src[i] / peak);
    return out;
}

// Mean aperiodicity (YIN 1 - confidence) of the output: 0 = perfectly periodic.
// Grains whose pulses do not line up add roughness, which raises this number.
static double roughness(const std::vector<float>& y, std::size_t from) {
    ta::Yin yin(1024, 60, 800, 0.15f);
    double sum = 0;
    int frames = 0;
    for (std::size_t i = from; i + yin.span() < y.size(); i += 480) {
        sum += 1.0 - yin.estimate(&y[i], 0.0f, 0.0f).confidence;
        ++frames;
    }
    return frames ? sum / frames : 1.0;
}

static void epoch_alignment_makes_shifted_voice_cleaner() {
    // Shifted down (60.7 -> C) and up (61.3 -> D) by 0.7 semitone in C major. Not 61.0:
    // that is exactly between C and D, and the note would flip back and forth.
    std::printf("  roughness after a 0.7-semitone shift, 1.5%% vocal jitter (lower = cleaner):\n");
    double totalOld = 0, totalNew = 0, totalIn = 0;
    for (double midi : {60.7, 61.3, 48.7, 49.3}) {
        for (unsigned seed : {1u, 2u, 3u}) {
            auto x = jitteryVowel(440.0 * std::pow(2.0, (midi - 69) / 12), 2.0, seed);
            double r[2];
            for (int epochs = 0; epochs < 2; ++epochs) {
                std::vector<float> y(x.size());
                ta::HardTune tune(kRate);
                tune.setKey(0, false);
                tune.setEpochAlignment(epochs == 1);
                tune.process(x.data(), y.data(), x.size());
                r[epochs] = roughness(y, static_cast<std::size_t>(0.4 * kRate));
            }
            totalIn += roughness(x, static_cast<std::size_t>(0.4 * kRate));
            totalOld += r[0];
            totalNew += r[1];
        }
    }
    std::printf("    input %.3f  fixed-period marks %.3f  pulse-aligned marks %.3f (%.1fx cleaner)\n", totalIn / 12,
                totalOld / 12, totalNew / 12, totalOld / totalNew);
    CHECK(totalNew < totalOld * 0.6);
    CHECK(totalNew < totalIn);  // cleaner than the singer's own jitter
}

// Live delay you hear: note attacks / consonants (unvoiced path) and held notes.
static void live_delay_is_low() {
    for (double hz : {165.0, 220.0, 330.0}) {
        auto x = jitteryVowel(hz * std::pow(2.0, 0.4 / 12), 3.0, 1);
        const std::size_t period = static_cast<std::size_t>(0.15 * kRate), dip = 480;
        std::vector<std::size_t> dips;
        for (std::size_t s0 = period; s0 + dip < x.size(); s0 += period) {
            dips.push_back(s0);
            for (std::size_t i = s0; i < s0 + dip; ++i) x[i] *= 0.25f;
        }
        std::vector<float> y(x.size());
        ta::HardTune t(kRate);
        t.process(x.data(), y.data(), x.size());
        auto lowest = [&](const std::vector<float>& v, std::size_t from) {
            std::size_t best = from; double b = 1e30;
            for (std::size_t i = from; i < from + 2400; i += 4) {
                double e = 0; for (std::size_t k = 0; k < 96; ++k) e += v[i + k] * v[i + k];
                if (e < b) { b = e; best = i; }
            }
            return best;
        };
        std::vector<double> d;
        for (std::size_t k = 3; k < dips.size(); ++k)
            d.push_back((double(lowest(y, dips[k] - 200)) - double(lowest(x, dips[k] - 200))) / kRate * 1000);
        std::sort(d.begin(), d.end());
        std::printf("  live held-note delay %3.0f Hz: %.1f ms\n", hz, d[d.size() / 2]);
        CHECK(d[d.size() / 2] < (hz < 200 ? 8.0 : 7.0));
    }
}

int main() {
    live_delay_is_low();
    epoch_alignment_makes_shifted_voice_cleaner();
    manual_key_and_scale();
    out_of_key_mode_keeps_held_notes();
    max_turns_a_slide_into_steps();
    max_strength_snaps_to_the_detected_key();
    snaps_off_pitch_tones_to_nearest_semitone();
    unvoiced_noise_passes_bit_exact_after_fixed_latency();
    silence_stays_silent_and_block_size_does_not_matter();
    works_at_44100();
    cpu_budget();
    if (failures) { std::printf("%d check(s) failed\n", failures); return 1; }
    std::printf("all tune tests passed\n");
    return 0;
}
