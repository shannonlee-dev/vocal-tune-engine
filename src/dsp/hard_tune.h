// Real-time hard-tune: YIN pitch detection -> chromatic snap -> causal TD-PSOLA.
//
// Fixed algorithmic latency of latency() samples (1024 @ 48 kHz = 21.3 ms).
// PSOLA re-spaces pitch-synchronous grains, so pitch changes while duration and
// formants (vocal timbre) are preserved. Unvoiced sound (consonants, breath)
// goes through the same overlap-add path with ratio 1 = perfect reconstruction.
//
// Real-time safe: all buffers are allocated in the constructor.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <vector>

#include "pitch/yin.h"

namespace ta {

struct TuneState {
    float detectedHz = 0;
    float targetHz = 0;
    float confidence = 0;
    bool voiced = false;
};

class HardTune {
public:
    // lowLatency (default): one grain-half of look-ahead (~11 ms @48k) instead of two
    // (~21 ms). Grains come from the newest fully-arrived pitch period rather than one
    // aligned behind the synthesis point; the time offset stays within about a period.
    explicit HardTune(double sampleRate, bool lowLatency = true, int unvoicedHopOverride = 0)
        : rate_(sampleRate),
          decim_(4),
          decRate_(sampleRate / 4.0),
          yin_(static_cast<std::size_t>(decRate_ * 0.0213),           // ~21 ms window
               static_cast<std::size_t>(decRate_ / kMaxHz),
               static_cast<std::size_t>(decRate_ / kMinHz) + 1),
          hMax_(static_cast<std::int64_t>(sampleRate / 100.0)),      // grain half <= 10 ms
          // Unvoiced overlap-add hop: 64 @48k live, 256 for files. Note onsets and
          // consonants take this path, so it sets the delay you hear on every attack.
          unvoicedHop_(unvoicedHopOverride > 0 ? unvoicedHopOverride
                                               : static_cast<std::int64_t>(sampleRate / (lowLatency ? 750.0 : 187.5))),
          // Live: just enough for one unvoiced grain (2 x hop) - voiced grains read the
          // newest complete pitch period, so they need no extra look-ahead here.
          latency_(lowLatency ? 2 * unvoicedHop_ + 16 : 2 * hMax_ + 64),
          lowLatency_(lowLatency) {
        x_.assign(kSize, 0.0f);
        lpx_.assign(kSize, 0.0f);

        acc_.assign(kSize, 0.0f);
        wsum_.assign(kSize, 0.0f);
        dec_.assign(yin_.span() * 2, 0.0f);
        // Windowed-sinc low-pass for the 4x decimation of the pitch path.
        const int taps = 63;
        lp_.resize(taps);
        const double fc = 0.45 / decim_;
        double sum = 0;
        for (int i = 0; i < taps; ++i) {
            const double m = i - (taps - 1) / 2.0;
            const double sinc = m == 0 ? 2 * fc : std::sin(2 * kPi * fc * m) / (kPi * m);
            const double win = 0.54 - 0.46 * std::cos(2 * kPi * i / (taps - 1));
            lp_[i] = static_cast<float>(sinc * win);
            sum += lp_[i];
        }
        for (auto& c : lp_) c = static_cast<float>(c / sum);
        hop_ = std::max<std::size_t>(1, static_cast<std::size_t>(decRate_ * 0.0053));  // ~5 ms
        reset();
    }

    std::int64_t latency() const { return latency_; }

    // 0 = chromatic hard tune (every semitone allowed).
    // 1 = maximum: the key is detected from what is being sung and the voice snaps
    //     only to that key's 7 notes, so it jumps in bigger, more robotic steps.
    //     Until a key is clear (about 2 s of singing) it stays chromatic.
    void setStrength(float strength) { scaleSnap_ = strength >= 0.5f; }

    // Manual key from the beat: tonic pitch class 0..11 (C=0) and scale.
    // tonic < 0 returns to automatic. Natural minor uses its relative major's notes.
    void setKey(int tonic, bool minor) {
        if (tonic < 0) {
            manualKey_ = -1;
            return;
        }
        manualKey_ = ((tonic % 12) + (minor ? 3 : 0)) % 12;
        note_ = -1000;  // re-snap immediately in the new key
    }

    // Out-of-key notes (C API v10): with a key in use, a semitone outside it that is sung
    // within kLooseSemis of its centre for kLooseRuns analyses (~60 ms) is taken as meant
    // and becomes the target, held while the voice stays on it. Glides passing through
    // are too short to count. Off by default (strict key).
    void setOutOfKey(bool on) {
        if (on == loose_) return;
        loose_ = on;
        looseNote_ = -1000;
        looseRun_ = 0;
    }

    // Epoch alignment (default on): analysis marks snap to the glottal pulse (local
    // peak of a low-passed copy) instead of stepping by a fixed period. Keeps every
    // grain's pulse in the same place, so shifted voice stays clean instead of rough.
    void setEpochAlignment(bool on) { epochs_ = on; }
    // Test hook: disable dropout hold + octave guard to compare with the old behaviour.
    void setStabilityForTest(bool on) { stability_ = on; }
    // Live voiced-path tuning (exposed for measurement): grain half-length as a fraction
    // of the period, and whether mark refinement compares only past samples (no wait).
    // Live mark confirmation window: search radius and samples compared AFTER the mark,
    // both as fractions of a period (the before-side always covers half a period).
    void setMatchForTest(float radius, float after) {
        matchRadius_ = radius;
        matchAfter_ = after;
    }
    // Live grain lead-in before the pulse, as a fraction of the period.
    void setLeadInForTest(float periods) { leadIn_ = periods; }
    void setGrainForTest(float halfPeriods, bool pastOnlyMatch, int extrapolate = 0) {
        grainScale_ = halfPeriods;
        pastMatch_ = pastOnlyMatch;
        extrapolate_ = extrapolate;
    }

    // Notes in use, as the major-scale tonic pitch class 0..11 (A minor -> 0 = C);
    // -1 when snapping chromatically (no key yet / not in a key mode).
    int keyTonic() const { return activeKey(); }
    const TuneState& state() const { return state_; }

    void reset() {
        std::fill(x_.begin(), x_.end(), 0.0f);
        std::fill(acc_.begin(), acc_.end(), 0.0f);
        std::fill(wsum_.begin(), wsum_.end(), 0.0f);
        std::fill(dec_.begin(), dec_.end(), 0.0f);
        std::fill(lpx_.begin(), lpx_.end(), 0.0f);
        lpState_ = lpState2_ = 0;
        setEpochCutoff(900.0);
        markPending_ = false;
        grainCount_ = 0;
        n_ = 0;
        decCount_ = 0;
        sinceHop_ = 0;
        nextSynth_ = 0;
        mark_ = 0;
        period_ = 0;
        ratio_ = 1;
        voiced_ = false;
        note_ = -1000;
        holdFrames_ = octaveRun_ = 0;
        key_ = -1;
        sinceKey_ = 0;
        std::fill(std::begin(hist_), std::end(hist_), 0.0f);
        history_[0] = history_[1] = history_[2] = 0;
        state_ = {};
    }

    void process(const float* in, float* out, std::size_t frames) {
        for (std::size_t i = 0; i < frames; ++i) out[i] = tick(in[i]);
    }

private:
    static constexpr double kPi = 3.14159265358979323846;
    static constexpr double kMinHz = 70.0, kMaxHz = 1000.0;
    static constexpr std::size_t kSize = 1 << 14;  // power of two ring for input/output
    static constexpr std::size_t kMask = kSize - 1;

    float tick(float input) {
        x_[static_cast<std::size_t>(n_) & kMask] = input;
        // Low-passed copy for finding one pulse per period. The cutoff follows the
        // voice (~1.5 x f0, two poles) so formant ringing - several similar peaks per
        // period in low voices - is removed and the same peak is chosen every cycle.
        lpState_ += lpCoef_ * (input - lpState_);
        lpState2_ += lpCoef_ * (lpState_ - lpState2_);
        lpx_[static_cast<std::size_t>(n_) & kMask] = lpState2_;
        ++n_;
        if (n_ % decim_ == 0) decimate();

        // Output being finalized now: the input sample from exactly latency_ frames ago.
        const std::int64_t o = n_ - 1 - latency_;
        // Live path: grains are read lazily, one sample at a time, so a grain may use
        // source audio that arrives while it plays. Delay no longer scales with grain length.
        if (lowLatency_) {
            while (nextSynth_ - nextHalf() <= o) spawnGrain();
            if (o < 0) return 0.0f;
            float acc = 0, wsum = 0;
            int keep = 0;
            for (int g = 0; g < grainCount_; ++g) {
                const Grain& gr = grains_[g];
                const std::int64_t i = o - gr.s;
                if (i >= gr.hr) continue;  // finished: drop
                grains_[keep++] = gr;
                if (i < -gr.hl) continue;
                // Rises over hl before the pulse, decays over hr after it: the energy of a
                // voice period follows the pulse, so a short lead-in costs little.
                const double h = static_cast<double>(i < 0 ? gr.hl : gr.hr);
                const float w = static_cast<float>(0.5 * (1.0 + std::cos(kPi * static_cast<double>(i) / h)));
                const std::int64_t src = gr.a + i;
                if (src >= 0 && src < n_) acc += w * x_[static_cast<std::size_t>(src) & kMask];
                wsum += w;
            }
            grainCount_ = keep;
            return acc / std::max(1.0f, wsum);
        } else {
            while (nextSynth_ <= o + hMax_) placeGrain();
        }
        if (o < 0) return 0.0f;
        const std::size_t k = static_cast<std::size_t>(o) & kMask;
        const float y = acc_[k] / std::max(1.0f, wsum_[k]);
        acc_[k] = 0;
        wsum_[k] = 0;
        return y;
    }

    void decimate() {
        float y = 0;
        for (std::size_t t = 0; t < lp_.size(); ++t) {
            const std::int64_t idx = n_ - 1 - static_cast<std::int64_t>(t);
            if (idx >= 0) y += lp_[t] * x_[static_cast<std::size_t>(idx) & kMask];
        }
        // Shift-in (span is small: ~180 samples at 12 kHz).
        std::size_t span = yin_.span();
        if (decCount_ < span) {
            dec_[decCount_++] = y;
        } else {
            std::copy(dec_.begin() + 1, dec_.begin() + static_cast<std::ptrdiff_t>(span), dec_.begin());
            dec_[span - 1] = y;
        }
        if (decCount_ >= span && ++sinceHop_ >= hop_) {
            sinceHop_ = 0;
            analyze();
        }
    }

    void analyze() {
        PitchEstimate e = yin_.estimate(dec_.data(), 0.75f, 0.006f);
        state_.confidence = e.confidence;
        float period = 0;
        if (e.voiced) {
            const float hz = static_cast<float>(decRate_ / e.periodSamples);
            if (hz >= kMinHz && hz <= kMaxHz) period = static_cast<float>(rate_ / hz);
        }
        // Median of the last three estimates removes single-frame octave jumps.
        history_[0] = history_[1];
        history_[1] = history_[2];
        history_[2] = period;
        const float a = history_[0], b = history_[1], c = history_[2];
        const float med = std::max(std::min(a, b), std::min(std::max(a, b), c));
        if (period > 0 && med > 0) period = med;

        // Stability while a note is held (the main source of roughness on real voices):
        if (stability_ && voiced_ && period_ > 0) {
            if (period <= 0) {
                // Brief confidence dips mid-note: keep the note instead of dropping to the
                // untuned path for a few ms and back (an audible flutter).
                if (holdFrames_ < kMaxHold && e.rms >= 0.003f && e.confidence >= 0.35f) {
                    ++holdFrames_;
                    return;  // keep period_, ratio_, note_
                }
            } else {
                holdFrames_ = 0;
                // Octave (or 1/3, 3x) jumps are almost always detector errors: accept them
                // only if they persist; otherwise the output would crack an octave down/up.
                const float q = period / period_;
                const bool octave = std::fabs(q - 2.0f) < 0.12f || std::fabs(q - 0.5f) < 0.03f ||
                                    std::fabs(q - 3.0f) < 0.18f || std::fabs(q - 1.0f / 3.0f) < 0.02f;
                if (octave && ++octaveRun_ < kOctaveConfirm) return;
                if (!octave) octaveRun_ = 0;
            }
        }
        if (period > 0) {
            holdFrames_ = 0;
            octaveRun_ = 0;
        }

        if (period <= 0) {
            voiced_ = false;
            ratio_ = 1;
            state_.voiced = false;
            state_.detectedHz = state_.targetHz = 0;
            return;
        }
        const double hz = rate_ / period;
        const double midi = 69.0 + 12.0 * std::log2(hz / 440.0);
        trackKey(static_cast<int>(std::lround(midi)));
        // Hysteresis: hold the note until the voice is clearly closer to another.
        // MAX (scaleSnap_) switches almost immediately: more audible, mechanical steps.
        if (activeKey() >= 0) {
            const int candidate = nearestInKey(midi);
            const double margin = scaleSnap_ ? 0.05 : 0.15;
            const int chromatic = static_cast<int>(std::lround(midi));
            if (loose_ && !inKey(chromatic) && std::fabs(midi - chromatic) <= kLooseSemis) {
                looseRun_ = chromatic == looseNote_ ? looseRun_ + 1 : 1;
                looseNote_ = chromatic;
            } else {
                looseRun_ = 0;
                looseNote_ = -1000;
            }
            const bool holdingOut = loose_ && note_ > -100 && !inKey(note_) && std::fabs(midi - note_) < 0.5;
            if (loose_ && looseRun_ >= kLooseRuns) {
                note_ = looseNote_;
            } else if (!holdingOut && (note_ < -100 || !inKey(note_) ||
                                       std::fabs(midi - candidate) + margin < std::fabs(midi - note_))) {
                note_ = candidate;
            }
        } else if (std::fabs(midi - note_) > (scaleSnap_ ? 0.52 : 0.65)) {
            note_ = static_cast<int>(std::lround(midi));
        }
        const double target = 440.0 * std::pow(2.0, (note_ - 69) / 12.0);
        ratio_ = static_cast<float>(std::clamp(target / hz, 0.5, 2.0));
        period_ = static_cast<float>(period);
        setEpochCutoff(1.5 * hz);
        if (!voiced_) markPending_ = true;  // restart pitch marks at the next grain
        voiced_ = true;
        state_.voiced = true;
        state_.detectedHz = static_cast<float>(hz);
        state_.targetHz = static_cast<float>(target);
    }

    // --- key detection (only the 7-note set matters: relative minor = same notes) ---
    static constexpr int kMajor[7] = {0, 2, 4, 5, 7, 9, 11};

    int activeKey() const { return manualKey_ >= 0 ? manualKey_ : (scaleSnap_ ? key_ : -1); }

    bool inKey(int note) const {
        const int pc = ((note - activeKey()) % 12 + 12) % 12;
        for (int d : kMajor) if (d == pc) return true;
        return false;
    }

    int nearestInKey(double midi) const {
        const int base = static_cast<int>(std::floor(midi));
        int best = base;
        double bestDist = 1e9;
        for (int n = base - 2; n <= base + 3; ++n) {
            if (!inKey(n)) continue;
            const double d = std::fabs(midi - n);
            if (d < bestDist) { bestDist = d; best = n; }
        }
        return best;
    }

    void trackKey(int note) {
        // Pitch-class histogram with ~7 s memory, weighted by time sung.
        for (float& h : hist_) h *= 0.9993f;
        hist_[((note % 12) + 12) % 12] += 1.0f;
        if (++sinceKey_ < 40) return;
        sinceKey_ = 0;
        float total = 0;
        for (float h : hist_) total += h;
        if (total < 300) return;  // ~1.6 s of voiced singing before deciding
        // Score each of the 12 diatonic sets: weight inside the set, tonic triad as tie-break.
        int bestKey = -1;
        float bestScore = -1, currentScore = -1;
        for (int k = 0; k < 12; ++k) {
            float in = 0;
            for (int d : kMajor) in += hist_[(k + d) % 12];
            const float triad = hist_[k] + hist_[(k + 4) % 12] + hist_[(k + 7) % 12]
                              + hist_[(k + 9) % 12] + hist_[(k + 4 + 12 - 4) % 12];  // I and vi chords
            const float score = in / total + 0.02f * triad / total;
            if (score > bestScore) { bestScore = score; bestKey = k; }
            if (k == key_) currentScore = score;
        }
        // Change key only when clearly better: no flapping between neighbours.
        if (key_ < 0 || bestScore > currentScore + 0.04f) key_ = bestKey;
    }

    struct Grain {
        std::int64_t s, a, hl, hr;  // centre, source centre, window before / after centre
    };

    // Live path: start a grain whose left edge is due now. Its source centre a may lie
    // up to `latency_` past the synthesis centre s; it is then read exactly as the
    // samples arrive (a + i <= newest at output time s + i).
    void spawnGrain() {
        const std::int64_t s = nextSynth_;
        Grain g{s, s, unvoicedHop_, unvoicedHop_};
        std::int64_t step = unvoicedHop_;
        if (voiced_ && period_ > 0) {
            const double t = period_;
            const std::int64_t ti = static_cast<std::int64_t>(std::lround(t));
            g.hr = std::min<std::int64_t>(hMax_, std::max<std::int64_t>(16, std::lround(grainScale_ * t)));
            g.hl = std::min<std::int64_t>(g.hr, std::max<std::int64_t>(8, std::lround(leadIn_ * t)));
            const std::int64_t newest = n_ - 1;
            if (markPending_) {
                mark_ = epochs_ ? peakNear(newest - ti / 2, ti / 2) : newest - ti / 2;
                prevMark_ = mark_;
                markPending_ = false;
            }
            const std::int64_t radius = std::max<std::int64_t>(1, std::lround(matchRadius_ * t));
            const std::int64_t before = std::max<std::int64_t>(1, ti / 2);
            const std::int64_t after = std::max<std::int64_t>(1, std::lround(matchAfter_ * t));
            for (;;) {  // confirm marks: the pulse and what follows carry the energy
                const std::int64_t predicted = mark_ + ti;
                if (predicted + radius + after >= newest) break;
                prevMark_ = mark_;
                mark_ = epochs_ ? bestMatchWindow(mark_, predicted, radius, before, after) : predicted;
            }
            // Freshest usable pitch period: step up to extrapolate_ periods past the last
            // confirmed mark, never beyond what can be read in time.
            const std::int64_t limit = s + latency_;
            std::int64_t a = mark_;
            for (int k = 0; k < extrapolate_ && a + ti <= limit; ++k) a += ti;
            g.a = std::min(a, limit);
            step = std::max<std::int64_t>(1, static_cast<std::int64_t>(std::lround(t / ratio_)));
        }
        if (grainCount_ < kMaxGrains) grains_[grainCount_++] = g;
        nextSynth_ = s + step;
    }

    void placeGrain() {
        const std::int64_t s = nextSynth_;
        std::int64_t a = s;      // analysis centre
        std::int64_t h = unvoicedHop_;
        std::int64_t step = unvoicedHop_;
        if (voiced_ && period_ > 0 && lowLatency_) {
            const double t = period_;
            const std::int64_t ti = static_cast<std::int64_t>(std::lround(t));
            h = std::min<std::int64_t>(hMax_, std::max<std::int64_t>(16, std::lround(grainScale_ * t)));
            const std::int64_t newest = n_ - 1;  // last input sample available
            if (markPending_) {
                mark_ = epochs_ ? peakNear(newest - h - ti / 2, ti / 2) : newest - h;
                prevMark_ = mark_;
                markPending_ = false;
            }
            // Track marks as far as the input allows (refinement needs +/- half a period).
            const std::int64_t radius = std::max<std::int64_t>(1, ti / 4);
            for (;;) {
                const std::int64_t predicted = mark_ + ti;
                const std::int64_t needed = predicted + radius + (pastMatch_ ? 0 : ti / 2);
                if (needed >= newest) break;
                prevMark_ = mark_;
                mark_ = !epochs_ ? predicted
                        : pastMatch_ ? bestMatchPast(mark_, predicted, radius, ti)
                                     : bestMatch(mark_, predicted, radius, ti / 2);
            }
            // Newest mark whose whole grain has arrived. Confirmed marks lag the input by
            // the refinement window, so optionally step whole periods past the last
            // confirmed mark (bounded; the next refinement corrects any drift).
            a = mark_ + h <= newest ? mark_ : prevMark_;
            for (int k = 1; k <= extrapolate_; ++k) {
                const std::int64_t ahead = mark_ + k * ti;
                if (ahead + h > newest) break;
                a = ahead;
            }
            step = std::max<std::int64_t>(1, static_cast<std::int64_t>(std::lround(t / ratio_)));
        } else if (voiced_ && period_ > 0) {
            const double t = period_;
            const std::int64_t ti = static_cast<std::int64_t>(std::lround(t));
            if (epochs_) {
                const std::int64_t radius = std::max<std::int64_t>(1, ti / 4);
                if (markPending_) {
                    mark_ = peakNear(s - ti / 2, ti / 2);  // first pulse of this voiced run
                    markPending_ = false;
                }
                // Next mark = the point about one period later whose waveform best matches
                // the current mark's (normalized cross-correlation). Consecutive grains
                // then line up cycle for cycle even with clipped tops or soft pulses,
                // where "highest peak" picking wanders. Keep the latest mark <= s.
                for (;;) {
                    const std::int64_t predicted = mark_ + ti;
                    if (predicted - radius > s) break;
                    const std::int64_t next = bestMatch(mark_, predicted, radius, ti / 2);
                    if (next > s) break;
                    mark_ = next;
                }
            } else {
                if (markPending_) {
                    mark_ = s;
                    markPending_ = false;
                }
                // Fixed-period marks (old method, kept for comparison).
                while (static_cast<double>(mark_) + t <= static_cast<double>(s)) mark_ += ti;
            }
            a = mark_;
            h = std::min<std::int64_t>(hMax_, static_cast<std::int64_t>(std::lround(t)));
            step = std::max<std::int64_t>(1, static_cast<std::int64_t>(std::lround(t / ratio_)));
        }
        const double inv = kPi / static_cast<double>(h);
        for (std::int64_t i = -h; i < h; ++i) {
            const std::int64_t src = a + i;
            const std::int64_t dst = s + i;
            if (src < 0 || dst < 0 || src >= n_) continue;
            const float w = static_cast<float>(0.5 * (1.0 + std::cos(inv * static_cast<double>(i))));
            const std::size_t d = static_cast<std::size_t>(dst) & kMask;
            acc_[d] += w * x_[static_cast<std::size_t>(src) & kMask];
            wsum_[d] += w;
        }
        nextSynth_ = s + step;
    }

    void setEpochCutoff(double hz) {
        hz = std::clamp(hz, 80.0, 900.0);
        lpCoef_ = static_cast<float>(1.0 - std::exp(-2.0 * kPi * hz / rate_));
    }

    // Lead-in (samples before the centre) of the grain that would be started next.
    std::int64_t nextHalf() const {
        if (voiced_ && period_ > 0) {
            const std::int64_t hr = std::min<std::int64_t>(hMax_, std::max<std::int64_t>(16, std::lround(grainScale_ * period_)));
            if (!lowLatency_) return std::min<std::int64_t>(hMax_, std::lround(period_));
            return std::min<std::int64_t>(hr, std::max<std::int64_t>(8, std::lround(leadIn_ * period_)));
        }
        return unvoicedHop_;
    }

    // Position within predicted +/- radius whose surrounding waveform (+/- half) best
    // correlates with the waveform around `reference`. Falls back to predicted.
    std::int64_t bestMatch(std::int64_t reference, std::int64_t predicted, std::int64_t radius,
                           std::int64_t half) const {
        const std::int64_t oldest = std::max<std::int64_t>(0, n_ - static_cast<std::int64_t>(kSize) + 1);
        if (reference - half < oldest || predicted + radius + half >= n_) return predicted;
        double refEnergy = 0;
        for (std::int64_t j = -half; j < half; ++j) {
            const float r = x_[static_cast<std::size_t>(reference + j) & kMask];
            refEnergy += static_cast<double>(r) * r;
        }
        std::int64_t best = predicted;
        double bestScore = -2;
        for (std::int64_t c = predicted - radius; c <= predicted + radius; ++c) {
            if (c - half < oldest) continue;
            double dot = 0, energy = 0;
            for (std::int64_t j = -half; j < half; ++j) {
                const float r = x_[static_cast<std::size_t>(reference + j) & kMask];
                const float v = x_[static_cast<std::size_t>(c + j) & kMask];
                dot += static_cast<double>(r) * v;
                energy += static_cast<double>(v) * v;
            }
            const double score = dot / std::sqrt(refEnergy * energy + 1e-20);
            if (score > bestScore) {
                bestScore = score;
                best = c;
            }
        }
        return best;
    }

    // Normalized cross-correlation over [point - before, point + after).
    std::int64_t bestMatchWindow(std::int64_t reference, std::int64_t predicted, std::int64_t radius,
                                 std::int64_t before, std::int64_t after) const {
        const std::int64_t oldest = std::max<std::int64_t>(0, n_ - static_cast<std::int64_t>(kSize) + 1);
        if (reference - before < oldest || predicted + radius + after > n_) return predicted;
        double refEnergy = 0;
        for (std::int64_t j = -before; j < after; ++j) {
            const float r = x_[static_cast<std::size_t>(reference + j) & kMask];
            refEnergy += static_cast<double>(r) * r;
        }
        std::int64_t best = predicted;
        double bestScore = -2;
        for (std::int64_t c = predicted - radius; c <= predicted + radius; ++c) {
            if (c - before < oldest) continue;
            double dot = 0, energy = 0;
            for (std::int64_t j = -before; j < after; ++j) {
                const float r = x_[static_cast<std::size_t>(reference + j) & kMask];
                const float v = x_[static_cast<std::size_t>(c + j) & kMask];
                dot += static_cast<double>(r) * v;
                energy += static_cast<double>(v) * v;
            }
            const double score = dot / std::sqrt(refEnergy * energy + 1e-20);
            if (score > bestScore) {
                bestScore = score;
                best = c;
            }
        }
        return best;
    }

    // Like bestMatch, but compares only the `span` samples BEFORE each point, so a mark
    // can be confirmed as soon as its own sample has arrived (no half-period wait).
    std::int64_t bestMatchPast(std::int64_t reference, std::int64_t predicted, std::int64_t radius,
                               std::int64_t span) const {
        const std::int64_t oldest = std::max<std::int64_t>(0, n_ - static_cast<std::int64_t>(kSize) + 1);
        if (reference - span < oldest || predicted + radius >= n_) return predicted;
        double refEnergy = 0;
        for (std::int64_t j = -span; j < 0; ++j) {
            const float r = x_[static_cast<std::size_t>(reference + j) & kMask];
            refEnergy += static_cast<double>(r) * r;
        }
        std::int64_t best = predicted;
        double bestScore = -2;
        for (std::int64_t c = predicted - radius; c <= predicted + radius; ++c) {
            if (c - span < oldest) continue;
            double dot = 0, energy = 0;
            for (std::int64_t j = -span; j < 0; ++j) {
                const float r = x_[static_cast<std::size_t>(reference + j) & kMask];
                const float v = x_[static_cast<std::size_t>(c + j) & kMask];
                dot += static_cast<double>(r) * v;
                energy += static_cast<double>(v) * v;
            }
            const double score = dot / std::sqrt(refEnergy * energy + 1e-20);
            if (score > bestScore) {
                bestScore = score;
                best = c;
            }
        }
        return best;
    }

    // Highest point of the low-passed signal within center +/- radius (inputs only).
    std::int64_t peakNear(std::int64_t center, std::int64_t radius) const {
        std::int64_t best = center;
        float bestValue = -1e30f;
        const std::int64_t oldest = std::max<std::int64_t>(0, n_ - static_cast<std::int64_t>(kSize) + 1);
        for (std::int64_t i = center - radius; i <= center + radius; ++i) {
            if (i < oldest || i >= n_) continue;
            const float v = lpx_[static_cast<std::size_t>(i) & kMask];
            if (v > bestValue) {
                bestValue = v;
                best = i;
            }
        }
        return best;
    }

    double rate_;
    std::int64_t decim_;
    double decRate_;
    Yin yin_;
    std::int64_t hMax_, unvoicedHop_, latency_;
    bool lowLatency_;
    std::vector<float> x_, acc_, wsum_, dec_, lp_, lpx_;
    float lpState_ = 0, lpState2_ = 0, lpCoef_ = 0;
    bool epochs_ = true, markPending_ = false;
    std::size_t hop_ = 1, decCount_ = 0, sinceHop_ = 0;
    std::int64_t n_ = 0, nextSynth_ = 0, mark_ = 0, prevMark_ = 0;
    float period_ = 0, ratio_ = 1;
    bool voiced_ = false;
    static constexpr int kMaxHold = 6;        // ~32 ms of held pitch through dropouts
    static constexpr int kOctaveConfirm = 4;  // ~21 ms before believing an octave jump
    int holdFrames_ = 0, octaveRun_ = 0;
    bool stability_ = true;
    float grainScale_ = 1.0f;
    bool pastMatch_ = false;
    int extrapolate_ = 0;  // predicting future marks loses the jitter clean-up: off
    float matchRadius_ = 0.125f, matchAfter_ = 0.125f;  // measured: same quality, ~0.6 period less wait
    float leadIn_ = 0.35f;  // measured on real takes: ~30% less held-note delay for ~10% more roughness
    static constexpr int kMaxGrains = 32;
    Grain grains_[kMaxGrains] = {};
    int grainCount_ = 0;
    bool scaleSnap_ = false;
    static constexpr double kLooseSemis = 0.30;
    static constexpr int kLooseRuns = 12;  // analyses, ~5.3 ms apart
    bool loose_ = false;
    int looseNote_ = -1000, looseRun_ = 0;
    int key_ = -1, sinceKey_ = 0, manualKey_ = -1;
    float hist_[12] = {};
    int note_ = -1000;
    float history_[3] = {0, 0, 0};
    TuneState state_;
};

}  // namespace ta
