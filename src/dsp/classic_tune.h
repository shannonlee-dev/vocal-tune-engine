// Classic pitch correction (Auto-Tune style, reconstructed from US 5,973,252 and the
// Antares manuals): period detector -> nearest scale note -> retune smoothing -> CycleShifter.
//
// Detector (patent structure). The analysis copy of the input is high-passed (40 Hz) and
// low-passed (4th-order Butterworth at rate/32). For a lag L the newest N samples are
// compared with the N before them shifted by L: d(L) = sum (a[n-j] - a[n-L-j])^2, E(L) =
// energy of both segments, r = d/E (0 = perfectly periodic, 1 = unrelated). The patent uses
// N = L (two periods); here N is at least 5 ms, because over one or two short periods
// noise often looks periodic by chance. Every 5 samples:
//   - tracking: r over the current period +-4 lags at full rate, parabolic interpolation
//     at the minimum. The +-4 window is also the period change-rate limit.
//   - voiced when r <= eps and the window RMS (analysis copy) >= 0.006. Otherwise tracking
//     is lost and the coarse search runs on the 8:1 decimated copy over at least 10 ms:
//     the shortest local minimum close to the best one, counting only dips well below the
//     mean r of all shorter lags (as in YIN - a slowly changing signal has r rising from
//     lag 0 with shallow ripples, which are not periods). It is refined at full rate, then
//     the octave check: if half or a third of the period also matches (r <= eps) the
//     shorter period wins, and a period above 1000 Hz leaves the sound unvoiced.
//     Range 70..1000 Hz.
//
// Target. Nearest active note (the 7 notes of the manual key, or all 12) to the pitch in
// cents, held until another note is closer by hysteresisCents. With ignoreVibrato the
// choice uses the note centre: pitch in cents through two one-pole 3 Hz low-passes. A raw
// pitch more than 75 cents from the held note (past any vibrato swing) for 2 ms is a note
// change: the centre restarts at the raw pitch, so a legato step retargets in ~20 ms.
// Flex: when |c - target| > W = W_max * (1 - flex/100), with W_max half the distance to the
// neighbouring active note on that side, the note is left uncorrected and state().targetHz
// is 0 (no target applied; the selected note is still held for the hysteresis).
//
// Retune smoothing. The correction s = log2(output/input pitch) follows
// log2(targetHz/detectedHz) through s <- a*s + (1-a)*target, a = exp(-1/(tau*rate)) per
// sample, tau = retuneMs (0 = instant). Humanize: once the same target has been held
// for 200 ms, tau_eff = tau * (1 + 6*humanize/100).
// Voicing hold: real singing makes the detector fail for 5-20 ms many times a second (a
// rough cycle, a consonant, a breathy onset). For up to 20 ms after the last voiced
// analysis everything is held: s stays where it is, and the note, vibrato centre,
// Humanize hold, smoothed shifter period and state() (voiced, detected and target pitch)
// are kept, so a voice that comes back continues the note instead of restarting it. Only
// when the hold expires is the sound unvoiced: s ramps linearly to 0 over 4 ms, then the
// shifter gets period 0 and re-syncs to the plain delay.
// |s| under 0.1 cent is passed as exactly 0 so a reached target lets the shifter re-sync.
// The shifter gets the period through an 8 ms one-pole (updated every analysis), so
// detector jitter does not make its cycle-jump window fire extra repeat/drop pairs.
// The detected pitch describes the analysis window, about one period (plus ~0.3 ms of
// filtering) in the past, while the output delay stays near m: the correction lags the
// voice it corrects, so somewhat more vibrato passes than the ideal first-order law,
// increasingly for low voices.
//
// Latency: latency() = the shifter's m (8 samples); the instantaneous delay is m .. P + m.
//
// Real-time safe: all buffers are allocated in the constructor.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "dsp/cycle_shifter.h"
#include "dsp/hard_tune.h"  // TuneState

namespace ta {

struct ClassicParams {
    float retuneMs = 20, humanize = 0, flex = 0, hysteresisCents = 3, eps = 0.10f;
    bool ignoreVibrato = false;
};

class ClassicTune {
public:
    explicit ClassicTune(double rate)
        : rate_(rate),
          minLag_(static_cast<int>(std::floor(rate / kMaxHz))),
          maxLag_(static_cast<int>(std::ceil(rate / kMinHz))),
          cMaxLag_(maxLag_ / kDecim + 1),
          minWin_(static_cast<int>(std::lround(rate * kMinWinSec))),
          acqWin_(static_cast<int>(std::lround(rate * kAcquireWinSec / kDecim))),
          rampN_(std::max<std::int64_t>(1, std::lround(rate * 0.004))),
          humanN_(std::lround(rate * 0.200)),
          holdN_(std::lround(rate * kHoldSec)),
          farN_(std::lround(rate * kNoteChangeSec)),
          hpR_(std::exp(-2 * kPi * 40.0 / rate)),
          centreA_(1.0 - std::exp(-2 * kPi * 3.0 / (rate / kHop))),
          shiftA_(1.0 - std::exp(-kHop / (kShiftPeriodSec * rate))),
          shifter_(rate) {
        size_ = 1;
        while (size_ < 2 * (maxLag_ + kDecim) + minWin_ + 16) size_ <<= 1;
        a_.assign(2 * size_, 0.0f);
        dsize_ = 1;
        while (dsize_ < 2 * cMaxLag_ + acqWin_ + 8) dsize_ <<= 1;
        dec_.assign(2 * dsize_, 0.0f);
        rc_.assign(cMaxLag_ + 2, 1.0);
        cand_.assign(cMaxLag_ + 2, 0);
        const double fc = rate / 32.0, w0 = 2 * kPi * fc / rate;
        const double qs[2] = {0.54119610014619698, 1.3065629648763766};
        for (int k = 0; k < 2; ++k) {
            const double alpha = std::sin(w0) / (2 * qs[k]), c = std::cos(w0), a0 = 1 + alpha;
            lp_[k].b0 = (1 - c) / 2 / a0;
            lp_[k].b1 = (1 - c) / a0;
            lp_[k].b2 = (1 - c) / 2 / a0;
            lp_[k].a1 = -2 * c / a0;
            lp_[k].a2 = (1 - alpha) / a0;
        }
        setParams(ClassicParams{});
        reset();
    }

    void setParams(const ClassicParams& p) {
        params_.retuneMs = sane(p.retuneMs, 0, 400, 20);
        params_.humanize = sane(p.humanize, 0, 100, 0);
        params_.flex = sane(p.flex, 0, 100, 0);
        params_.hysteresisCents = sane(p.hysteresisCents, 0, 100, 3);
        params_.eps = sane(p.eps, 0, 0.4f, 0.10f);
        params_.ignoreVibrato = p.ignoreVibrato;
        const double tau = params_.retuneMs / 1000.0;
        coef_ = smoothing(tau);
        coefHuman_ = smoothing(tau * (1.0 + 6.0 * params_.humanize / 100.0));
    }

    // Manual key: tonic pitch class 0..11 (C = 0) and scale; tonic < 0 = chromatic.
    // Natural minor uses its relative major's notes.
    void setKey(int tonic, bool minor) { key_ = tonic < 0 ? -1 : ((tonic % 12) + (minor ? 3 : 0)) % 12; }

    // Out-of-key notes (C API v10): with a key set, a semitone outside it sung within
    // kLooseCents of its centre for kLooseMs is taken as meant and becomes the target, held
    // while the voice stays on it. Off by default (strict key).
    void setOutOfKey(bool on) {
        if (on == loose_) return;
        loose_ = on;
        looseNote_ = kNoNote;
        looseRun_ = 0;
    }

    // Major-scale tonic pitch class of the manual key, or -1 when chromatic.
    int keyTonic() const { return key_; }

    std::int64_t latency() const { return shifter_.latency(); }
    const TuneState& state() const { return state_; }

    // Diagnostic: the correction currently applied, in cents (output minus input pitch).
    double correctionCents() const { return 1200.0 * sOut_; }
    // Diagnostic: the shifter's current read delay in samples (see CycleShifter::delay()).
    double shifterDelay() const { return shifter_.delay(); }

    void reset() {
        std::fill(a_.begin(), a_.end(), 0.0f);
        std::fill(dec_.begin(), dec_.end(), 0.0f);
        hpX_ = hpY_ = 0;
        for (auto& b : lp_) b.z1 = b.z2 = 0;
        n_ = dn_ = 0;
        sinceHop_ = 0;
        newDec_ = false;
        tracking_ = false;
        lag_ = 0;
        voiced_ = false;
        missed_ = 0;
        period_ = shiftPeriod_ = 0;
        s_ = sOut_ = sTarget_ = 0;
        rampStep_ = 0;
        note_ = kNoNote;
        held_ = 0;
        centre1_ = centre2_ = 0;
        far_ = 0;
        state_ = {};
        shifter_.reset();
    }

    void process(const float* in, float* out, std::size_t frames) {
        for (std::size_t i = 0; i < frames; ++i) out[i] = tick(in[i]);
    }

private:
    static constexpr double kPi = 3.14159265358979323846;
    static constexpr double kMinHz = 70.0, kMaxHz = 1000.0;
    static constexpr int kDecim = 8;       // coarse search runs at rate / 8
    static constexpr int kHop = 5;         // analysis every 5 samples
    static constexpr int kTrack = 4;       // full-rate tracking window: period +-4 lags
    static constexpr double kRmsFloor = 0.006;
    static constexpr double kMinWinSec = 0.005;      // tracking compares at least 5 ms
    static constexpr double kAcquireWinSec = 0.010;  // acquiring needs 10 ms of periodicity
    static constexpr double kCoarseMax = 0.5;    // coarse candidates must be at least this periodic
    static constexpr double kCoarseSlack = 0.1;  // prefer the shortest lag within this of the best
    static constexpr double kDipDepth = 0.5;     // dip must be below this x mean d/E of shorter lags
    static constexpr double kSnap = 0.1 / 1200.0;  // |s| below 0.1 cent is applied as 0
    static constexpr double kShiftPeriodSec = 0.008;  // smoothing of the period given to the shifter
    static constexpr double kHoldSec = 0.020;         // voicing hold through short detector failures
    static constexpr double kResnapRatio = 0.06;      // re-acquired period this far off restarts the smoothing
    static constexpr double kNoteChangeCents = 75.0;  // raw pitch this far from the note ...
    static constexpr double kNoteChangeSec = 0.002;   // ... for this long restarts the note centre
    static constexpr int kNoNote = -1000;
    static constexpr int kMajor[7] = {0, 2, 4, 5, 7, 9, 11};

    struct Biquad {
        double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
        double run(double x) {
            const double y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return y;
        }
    };

    static float sane(float v, float lo, float hi, float def) { return std::isfinite(v) ? std::clamp(v, lo, hi) : def; }
    double smoothing(double tauSeconds) const { return tauSeconds > 0 ? std::exp(-1.0 / (tauSeconds * rate_)) : 0.0; }

    float tick(float x) {
        // Analysis copy: DC/rumble high-pass, then the anti-alias low-pass of the decimation.
        const double h = static_cast<double>(x) - hpX_ + hpR_ * hpY_;
        hpX_ = x;
        hpY_ = h;
        const auto v = static_cast<float>(lp_[1].run(lp_[0].run(h)));
        const std::int64_t i = n_ & (size_ - 1);
        a_[i] = a_[i + size_] = v;
        ++n_;
        if (n_ % kDecim == 0) {
            const std::int64_t k = dn_ & (dsize_ - 1);
            dec_[k] = dec_[k + dsize_] = v;
            ++dn_;
            newDec_ = true;
        }
        if (++sinceHop_ >= kHop) {
            sinceHop_ = 0;
            analyze();
        }

        // Retune smoothing (log pitch ratio), frozen during the voicing hold, or the ramp
        // back to ratio 1.
        if (voiced_ && missed_ == 0) {
            const double a = held_ >= humanN_ ? coefHuman_ : coef_;
            s_ = a * s_ + (1.0 - a) * sTarget_;
            if (held_ < humanN_) ++held_;
        } else if (!voiced_ && s_ != 0) {
            s_ = std::fabs(s_) <= rampStep_ ? 0.0 : s_ - std::copysign(rampStep_, s_);
        }
        sOut_ = std::fabs(s_) < kSnap ? 0.0 : s_;
        const double ratio = sOut_ == 0 ? 1.0 : std::exp2(sOut_);
        // The period handed to the shifter changes only at analysis times; once the ramp
        // has reached ratio 1 the shifter is told "unvoiced" so it re-syncs.
        return shifter_.tick(x, ratio, (voiced_ || s_ != 0) ? shiftPeriod_ : 0.0);
    }

    // d/E for lag L: the newest N = max(L, minimum window) samples against the N before
    // them shifted by L (two periods for low voices). Writes the energy of both segments.
    static double periodicity(const float* end, int L, int N, double& energy) {
        double d = 0, e = 0;
        for (int j = 0; j < N; ++j) {
            const double u = end[-j], w = end[-j - L];
            d += (u - w) * (u - w);
            e += u * u + w * w;
        }
        energy = e;
        return e > 1e-12 ? d / e : 1.0;
    }

    // Lowest d/E over full-rate lags [lo, hi]. Only a true dip counts: the minimum must be
    // lower than both neighbouring lags, so a slowly changing signal (whose d/E just rises
    // with the lag) is not mistaken for a short period. With allowEdge (tracking), a
    // minimum on the window edge whose outer neighbour is lower means "the period is
    // moving that way" and is returned uninterpolated while inside the range.
    // Returns the parabolic-interpolated period, or 0 when there is no usable minimum.
    double search(int lo, int hi, bool allowEdge, double& rBest, double& rmsBest) const {
        lo = std::max(lo, 2);
        hi = std::min(hi, maxLag_ + 1);
        const float* end = &a_[((n_ - 1) & (size_ - 1)) + size_];
        double prev = 2, best = 3, bestPrev = 2, bestNext = 2, bestE = 0;
        int bestL = lo, bestN = 1;
        for (int L = lo - 1; L <= hi + 1; ++L) {
            double e = 0;
            const int N = std::max(L, minWin_);
            const double r = periodicity(end, L, N, e);
            if (L == bestL + 1) bestNext = r;
            if (L >= lo && L <= hi && r < best) {
                best = r;
                bestL = L;
                bestN = N;
                bestPrev = prev;
                bestE = e;
            }
            prev = r;
        }
        rBest = best;
        rmsBest = std::sqrt(bestE / (2.0 * bestN));
        if (!(bestPrev > best && bestNext >= best))
            return allowEdge && bestL > minLag_ && bestL < maxLag_ ? bestL : 0.0;
        const double denom = bestPrev - 2 * best + bestNext;
        double P = bestL;
        if (denom > 1e-12) P += std::clamp(0.5 * (bestPrev - bestNext) / denom, -0.5, 0.5);
        return P;
    }

    bool inRange(double P) const { return P >= minLag_ - 0.5 && P <= maxLag_ + 0.5; }

    // Coarse search on the decimated copy (first true dip close to the best one), full-rate
    // refinement, octave check. Returns the period in samples, 0 = nothing in 70..1000 Hz.
    double acquire(double& r, double& rms) {
        const float* end = &dec_[((dn_ - 1) & (dsize_ - 1)) + dsize_];
        const int top = cMaxLag_ + 1;
        for (int L = 1; L <= top; ++L) {
            double e = 0;
            rc_[L] = periodicity(end, L, std::max(L, acqWin_), e);
        }
        // Candidates: local minima that are deep relative to the mean d/E of all shorter
        // lags (as in YIN). A slowly changing signal has d/E rising smoothly from lag 0,
        // with at most shallow ripples on the way up - those are not periods.
        double sum = rc_[1], rmin = kCoarseMax;
        for (int L = 2; L < top; ++L) {
            sum += rc_[L];
            cand_[L] = rc_[L] < rc_[L - 1] && rc_[L] <= rc_[L + 1] && rc_[L] <= kCoarseMax &&
                       rc_[L] <= kDipDepth * sum / L;
            if (cand_[L]) rmin = std::min(rmin, rc_[L]);
        }
        int Lc = 0;
        for (int L = 2; L < top && !Lc; ++L)
            if (cand_[L] && rc_[L] <= rmin + kCoarseSlack) Lc = L;
        if (!Lc) return 0;
        double P = search(kDecim * Lc - kDecim, kDecim * Lc + kDecim, false, r, rms);
        // Octave check: a period that also repeats at 1/2 or 1/3 is really the shorter one.
        for (int it = 0; it < 3 && P > 0; ++it) {
            bool moved = false;
            for (int k : {2, 3}) {
                const int c = static_cast<int>(std::lround(P / k));
                if (c < 4) continue;
                double rq = 1, rmsq = 0;
                const double Q = search(c - 2, c + 2, false, rq, rmsq);
                if (Q <= 0 || rq > params_.eps) continue;
                P = Q;
                r = rq;
                rms = rmsq;
                moved = true;
                break;
            }
            if (!moved) break;
        }
        return inRange(P) ? P : 0.0;
    }

    void analyze() {
        double P = 0, r = 1, rms = 0;
        if (tracking_) {
            P = search(lag_ - kTrack, lag_ + kTrack, true, r, rms);
            if (!inRange(P) || r > params_.eps || rms < kRmsFloor) P = 0;
        }
        if (P <= 0 && (tracking_ || newDec_)) {
            newDec_ = false;
            P = acquire(r, rms);
            if (r > params_.eps || rms < kRmsFloor) P = 0;
        }
        tracking_ = P > 0;
        state_.confidence = static_cast<float>(std::clamp(1.0 - r, 0.0, 1.0));
        if (!tracking_) {
            if (voiced_) {
                missed_ += kHop;
                if (missed_ < holdN_) return;  // voicing hold: keep everything as it is
                rampStep_ = std::fabs(s_) / static_cast<double>(rampN_);
            }
            missed_ = 0;
            voiced_ = false;
            state_.voiced = false;
            state_.detectedHz = state_.targetHz = 0;
            return;
        }
        lag_ = static_cast<int>(std::lround(P));
        period_ = P;
        // The shifter's jump window has no hysteresis: a period that jitters by a fraction
        // of a sample between analyses fires a drop right after a repeat. It gets a
        // smoothed period instead, restarted at each note onset.
        // Re-acquired after a hold on a clearly different period: restart it too.
        const bool resnap = !voiced_ || (missed_ > 0 && std::fabs(P - shiftPeriod_) > kResnapRatio * shiftPeriod_);
        shiftPeriod_ = resnap ? P : shiftPeriod_ + shiftA_ * (P - shiftPeriod_);
        missed_ = 0;
        selectTarget(rate_ / P);
    }

    // Target selection for a voiced analysis at hz.
    void selectTarget(double hz) {
        const double c = 6900.0 + 1200.0 * std::log2(hz / 440.0);
        if (!voiced_) {  // note onset
            centre1_ = centre2_ = c;
            far_ = 0;
            note_ = kNoNote;
        }
        voiced_ = true;
        // A raw pitch further from the held note than any vibrato swing, for 2 ms, is a note
        // change (a legato step): the centre restarts there instead of crawling across at
        // 3 Hz while the correction drags the voice back to the old note. The 2 ms ignore
        // the first, rough estimate after a re-acquisition and momentary octave slips.
        // It must also be far from the vibrato centre: wide (+-60c) vibrato sung off the
        // note swings past 75c from it every half cycle without leaving the centre, and
        // restarting there flipped the note each half cycle and dragged the centre sharp.
        far_ = note_ != kNoNote && std::fabs(c - 100.0 * note_) > kNoteChangeCents &&
                       std::fabs(c - centre2_) > kNoteChangeCents
                   ? far_ + kHop
                   : 0;
        if (far_ >= farN_) centre1_ = centre2_ = c;
        centre1_ += centreA_ * (c - centre1_);
        centre2_ += centreA_ * (centre1_ - centre2_);
        const double cv = params_.ignoreVibrato ? centre2_ : c;

        const int nearest = nearestActive(cv);
        const auto dist = [&](int note) { return std::fabs(cv - 100.0 * note); };
        const int chromatic = static_cast<int>(std::lround(cv / 100.0));
        if (loose_ && key_ >= 0 && !active(chromatic) && dist(chromatic) <= kLooseCents) {
            looseRun_ = chromatic == looseNote_ ? looseRun_ + kHop : kHop;
            looseNote_ = chromatic;
        } else {
            looseRun_ = 0;
            looseNote_ = kNoNote;
        }
        const bool holdingOut = loose_ && note_ != kNoNote && !active(note_) && dist(note_) < 50.0;
        if (loose_ && looseRun_ >= looseN_) {
            if (looseNote_ != note_) held_ = 0;
            note_ = looseNote_;
        } else if (!holdingOut &&
                   (note_ == kNoNote || !active(note_) || dist(nearest) + params_.hysteresisCents < dist(note_))) {
            if (nearest != note_) held_ = 0;
            note_ = nearest;
        }
        const double targetHz = 440.0 * std::pow(2.0, (note_ - 69) / 12.0);
        bool correct = true;
        if (params_.flex > 0) {
            const int dir = cv >= 100.0 * note_ ? 1 : -1;
            int nb = note_ + dir;
            while (!active(nb)) nb += dir;
            const double w = 0.5 * 100.0 * (nb - note_) * dir * (1.0 - params_.flex / 100.0);
            correct = dist(note_) <= w;
        }
        sTarget_ = correct ? std::clamp(std::log2(targetHz / hz), -1.0, 1.0) : 0.0;
        state_.voiced = true;
        state_.detectedHz = static_cast<float>(hz);
        state_.targetHz = correct ? static_cast<float>(targetHz) : 0.0f;
    }

    bool active(int note) const {
        if (key_ < 0) return true;
        const int pc = ((note - key_) % 12 + 12) % 12;
        for (int d : kMajor) if (d == pc) return true;
        return false;
    }

    int nearestActive(double cents) const {
        const int base = static_cast<int>(std::floor(cents / 100.0));
        int best = base;
        double bestDist = 1e9;
        for (int n = base - 2; n <= base + 3; ++n) {
            const double d = std::fabs(cents - 100.0 * n);
            if (active(n) && d < bestDist) {
                bestDist = d;
                best = n;
            }
        }
        return best;
    }

    const double rate_;
    const int minLag_, maxLag_;    // full-rate lag range (1000 .. 70 Hz)
    const int cMaxLag_;            // longest decimated lag
    const int minWin_;             // shortest full-rate comparison window (samples)
    const int acqWin_;             // shortest coarse comparison window (decimated samples)
    const std::int64_t rampN_, humanN_, holdN_, farN_;
    const double hpR_, centreA_, shiftA_;

    // Analysis signal rings, each sample written twice so any window is contiguous.
    std::vector<float> a_, dec_;
    std::int64_t size_ = 0, dsize_ = 0;
    std::vector<double> rc_;  // coarse d/E per decimated lag (scratch)
    std::vector<char> cand_;  // coarse dip candidates (scratch)
    double hpX_ = 0, hpY_ = 0;
    Biquad lp_[2];
    std::int64_t n_ = 0, dn_ = 0;
    int sinceHop_ = 0;
    bool newDec_ = false;

    // Detector state.
    bool tracking_ = false;
    int lag_ = 0;
    bool voiced_ = false;
    std::int64_t missed_ = 0;  // samples since the last voiced analysis while held (0 = not holding)
    double period_ = 0;       // detected period (samples)
    double shiftPeriod_ = 0;  // smoothed period handed to the shifter

    // Target and smoothing.
    ClassicParams params_;
    double coef_ = 0, coefHuman_ = 0;
    int key_ = -1;
    int note_ = kNoNote;
    static constexpr double kLooseCents = 30.0;
    bool loose_ = false;
    int looseNote_ = kNoNote;
    std::int64_t looseRun_ = 0;  // samples sung on looseNote_
    const std::int64_t looseN_ = static_cast<std::int64_t>(rate_ * 0.060);
    std::int64_t held_ = 0;
    double centre1_ = 0, centre2_ = 0;
    std::int64_t far_ = 0;  // samples the raw pitch has been kNoteChangeCents from the note
    double s_ = 0, sOut_ = 0, sTarget_ = 0, rampStep_ = 0;

    TuneState state_;
    CycleShifter shifter_;
};

}  // namespace ta
