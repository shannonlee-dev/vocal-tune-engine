// Real-time vocal effect blocks for the mode3 vocal chain (ta::VocalChain assembles them).
//
// Every block is causal (IIR / minimum phase) and processes one sample per tick(), so the
// output does not depend on the host block size; all parameter smoothing runs per sample.
// Only the Limiter looks ahead (1 ms). The Saturator's 2x oversampling adds a small
// frequency-dependent group delay (~3 samples at 48 kHz, see Saturator).
//
// Real-time safe: memory is allocated in constructors only; tick() does no allocation,
// locks or I/O. Filter and envelope states are flushed to zero once they become tiny so a
// stretch of digital silence never leaves the CPU grinding through denormals.
//
// Levels: the dynamics blocks after AutoLevel assume its target, a voiced RMS of -18 dBFS.
// No block applies make-up gain; the chain adds one fixed output gain.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ta::fx {

inline constexpr double kPi = 3.14159265358979323846;

// Flush a state that has decayed far below audibility (-600 dB) to exact zero.
inline double flush(double v) { return std::fabs(v) < 1e-30 ? 0.0 : v; }
inline double dbToGain(double db) { return std::pow(10.0, db / 20.0); }
inline double powToDb(double p) { return 10.0 * std::log10(p + 1e-30); }
// One-pole smoothing coefficient for time constant `seconds` (0 = no smoothing).
inline double tauCoef(double rate, double seconds) { return seconds > 0 ? std::exp(-1.0 / (seconds * rate)) : 0.0; }
// Move `state` towards `target` with coefficient a (one-pole).
inline double follow(double state, double target, double a) { return flush(target + a * (state - target)); }

// ---------------------------------------------------------------------------------------
// Biquad (transposed direct form II, double state). Designs from the RBJ Audio EQ Cookbook.
struct Biquad {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
    double z1 = 0, z2 = 0;

    double run(double x) {
        const double y = b0 * x + z1;
        z1 = flush(b1 * x - a1 * y + z2);
        z2 = flush(b2 * x - a2 * y);
        return y;
    }
    float tick(float x) { return static_cast<float>(run(x)); }
    void reset() { z1 = z2 = 0; }

    // Magnitude response at `hz` (diagnostics and tests).
    double magnitude(double rate, double hz) const {
        const double w = 2 * kPi * hz / rate;
        const double cr = std::cos(w), ci = -std::sin(w), c2r = std::cos(2 * w), c2i = -std::sin(2 * w);
        const double nr = b0 + b1 * cr + b2 * c2r, ni = b1 * ci + b2 * c2i;
        const double dr = 1 + a1 * cr + a2 * c2r, di = a1 * ci + a2 * c2i;
        return std::sqrt((nr * nr + ni * ni) / (dr * dr + di * di));
    }

    static Biquad lowpass(double rate, double hz, double q) {
        const auto [c, al] = prep(rate, hz, q);
        return make((1 - c) / 2, 1 - c, (1 - c) / 2, 1 + al, -2 * c, 1 - al);
    }
    static Biquad highpass(double rate, double hz, double q) {
        const auto [c, al] = prep(rate, hz, q);
        return make((1 + c) / 2, -(1 + c), (1 + c) / 2, 1 + al, -2 * c, 1 - al);
    }
    // Band-pass with 0 dB peak gain (so x - bandpass(x) is the exact complement).
    static Biquad bandpass(double rate, double hz, double q) {
        const auto [c, al] = prep(rate, hz, q);
        return make(al, 0, -al, 1 + al, -2 * c, 1 - al);
    }
    static Biquad notch(double rate, double hz, double q) {
        const auto [c, al] = prep(rate, hz, q);
        return make(1, -2 * c, 1, 1 + al, -2 * c, 1 - al);
    }
    static Biquad peak(double rate, double hz, double q, double gainDb) {
        const auto [c, al] = prep(rate, hz, q);
        const double A = std::pow(10.0, gainDb / 40.0);
        return make(1 + al * A, -2 * c, 1 - al * A, 1 + al / A, -2 * c, 1 - al / A);
    }
    static Biquad lowShelf(double rate, double hz, double gainDb, double q = 0.70710678) {
        const auto [c, al] = prep(rate, hz, q);
        const double A = std::pow(10.0, gainDb / 40.0), s = 2 * std::sqrt(A) * al;
        return make(A * ((A + 1) - (A - 1) * c + s), 2 * A * ((A - 1) - (A + 1) * c), A * ((A + 1) - (A - 1) * c - s),
                    (A + 1) + (A - 1) * c + s, -2 * ((A - 1) + (A + 1) * c), (A + 1) + (A - 1) * c - s);
    }
    static Biquad highShelf(double rate, double hz, double gainDb, double q = 0.70710678) {
        const auto [c, al] = prep(rate, hz, q);
        const double A = std::pow(10.0, gainDb / 40.0), s = 2 * std::sqrt(A) * al;
        return make(A * ((A + 1) + (A - 1) * c + s), -2 * A * ((A - 1) + (A + 1) * c), A * ((A + 1) + (A - 1) * c - s),
                    (A + 1) - (A - 1) * c + s, 2 * ((A - 1) - (A + 1) * c), (A + 1) - (A - 1) * c - s);
    }

private:
    struct Prep {
        double c, al;
    };
    static Prep prep(double rate, double hz, double q) {
        const double w = 2 * kPi * std::clamp(hz, 1.0, 0.49 * rate) / rate;
        return {std::cos(w), std::sin(w) / (2 * q)};
    }
    static Biquad make(double b0, double b1, double b2, double a0, double a1, double a2) {
        Biquad f;
        f.b0 = b0 / a0;
        f.b1 = b1 / a0;
        f.b2 = b2 / a0;
        f.a1 = a1 / a0;
        f.a2 = a2 / a0;
        return f;
    }
};

// Fixed series of biquads.
template <int N>
struct Cascade {
    Biquad s[N];
    float tick(float x) {
        double v = x;
        for (auto& f : s) v = f.run(v);
        return static_cast<float>(v);
    }
    void reset() {
        for (auto& f : s) f.reset();
    }
    double magnitude(double rate, double hz) const {
        double m = 1;
        for (const auto& f : s) m *= f.magnitude(rate, hz);
        return m;
    }
};

// Blocks 1+2: 2nd-order Butterworth high-pass at 90 Hz (its zero at DC is the DC blocker)
// and fixed hum cuts for 60 Hz mains: 60 Hz Q15 -20 dB, 120/180 Hz Q25 -10 dB.
class Cleanup : public Cascade<4> {
public:
    explicit Cleanup(double rate) {
        s[0] = Biquad::highpass(rate, 90.0, 0.70710678);
        s[1] = Biquad::peak(rate, 60.0, 15.0, -20.0);
        s[2] = Biquad::peak(rate, 120.0, 25.0, -10.0);
        s[3] = Biquad::peak(rate, 180.0, 25.0, -10.0);
    }
};

// Block 5: subtractive EQ, 250 Hz -3 dB Q1.0 and 450 Hz -1.5 dB Q1.4.
class SubtractiveEq : public Cascade<2> {
public:
    explicit SubtractiveEq(double rate) {
        s[0] = Biquad::peak(rate, 250.0, 1.0, -3.0);
        s[1] = Biquad::peak(rate, 450.0, 1.4, -1.5);
    }
};

// Block 12: additive EQ, presence 3.5 kHz +3 dB Q0.9 and an air shelf +4 dB at 10 kHz. A
// mirrored -4 dB shelf at 13.5 kHz (Q1.7) takes the boost back out so nothing above 15 kHz
// is boosted (a dynamic mic only has hiss there). 48 kHz: +3.7 dB at 10 kHz, +4.2 at 12 kHz,
// -1.3 at 15 kHz, -1.6 at 16 kHz, -0.4 at 20 kHz; 44.1 kHz within 0.3 dB of that.
class AdditiveEq : public Cascade<3> {
public:
    explicit AdditiveEq(double rate) {
        s[0] = Biquad::peak(rate, 3500.0, 0.9, 3.0);
        s[1] = Biquad::highShelf(rate, 10000.0, 4.0);
        s[2] = Biquad::highShelf(rate, 13500.0, -4.0, 1.7);
    }
};

// ---------------------------------------------------------------------------------------
// Block 3: downward expander with an automatically tracked noise floor.
// Detector: 5 ms RMS. Floor: slow minimum follower of the detector in dB (falls with a
// 250 ms time constant when the level is below it, rises 2 dB/s otherwise; -80..-40 dBFS).
// Closes below floor + 8 dB and (re)opens above floor + 12 dB (4 dB hysteresis) after a
// 60 ms hold. While closed, gain follows a 2:1 curve below the opening threshold, at most
// -12 dB; the gain opens with 1 ms and closes with 200 ms. reset() starts closed (a stream
// starts with room noise; a voice opens it within ~1 ms).
class Expander {
public:
    static constexpr double kAboveFloorDb = 8.0, kHysteresisDb = 4.0, kRatio = 2.0, kRangeDb = 12.0;
    static constexpr double kFloorInitDb = -50.0, kFloorMinDb = -80.0, kFloorMaxDb = -40.0, kFloorRiseDbPerSec = 2.0;

    explicit Expander(double rate)
        : aDet_(tauCoef(rate, 0.005)), aOpen_(tauCoef(rate, 0.001)), aClose_(tauCoef(rate, 0.200)),
          aFloorDown_(tauCoef(rate, 0.250)), floorRise_(kFloorRiseDbPerSec / rate),
          holdSamples_(static_cast<int>(std::lround(0.060 * rate))) {
        reset();
    }

    void reset() {
        pow_ = 0;
        floorDb_ = kFloorInitDb;
        grDb_ = kRangeDb;
        open_ = false;
        hold_ = 0;
    }

    float tick(float x) {
        pow_ = follow(pow_, static_cast<double>(x) * x, aDet_);
        const double env = powToDb(pow_);
        if (env < floorDb_) floorDb_ = env + aFloorDown_ * (floorDb_ - env);
        else floorDb_ = std::min(floorDb_ + floorRise_, env);
        floorDb_ = std::clamp(floorDb_, kFloorMinDb, kFloorMaxDb);

        const double thrClose = floorDb_ + kAboveFloorDb, thrOpen = thrClose + kHysteresisDb;
        if (env >= thrOpen) {
            open_ = true;
            hold_ = holdSamples_;
        } else if (env >= thrClose) {
            if (open_) hold_ = holdSamples_;
        } else if (open_) {
            if (hold_ > 0) --hold_;
            else open_ = false;
        }
        const double target = open_ ? 0.0 : std::min(kRangeDb, (thrOpen - env) * (kRatio - 1));
        grDb_ = follow(grDb_, target, target < grDb_ ? aOpen_ : aClose_);
        return static_cast<float>(x * dbToGain(-grDb_));
    }

    double gainDb() const { return -grDb_; }       // current gain, <= 0
    double floorDb() const { return floorDb_; }    // tracked noise floor (dBFS RMS)
    bool closed() const { return !open_; }         // below threshold (after hold)

private:
    double aDet_, aOpen_, aClose_, aFloorDown_, floorRise_;
    int holdSamples_;
    double pow_ = 0, floorDb_ = kFloorInitDb, grDb_ = 0;
    bool open_ = false;
    int hold_ = 0;
};

// ---------------------------------------------------------------------------------------
// Noise gate in front of every engine (C API v8): mutes the quiet between phrases by a
// fixed 30 dB, with an automatically tracked noise floor so no setting is needed per device.
// Two detectors: slow 20 ms RMS (floor, staying open) and fast 5 ms RMS (quick opening).
// Floor: follows the slow detector down at any time (250 ms time constant) but rises only
// while the gate is closed (2 dB/s, never above the slow detector), within -80..-45 dBFS -
// so a long phrase cannot drag the floor up into soft notes. While open, a level within
// 20 dB of the floor lets it rise at 0.5 dB/s (recovery after an input dip).
// Opens when slow >= floor + 10 dB or fast >= floor + 14 dB; while open, slow >= floor + 7 dB
// refills a 120 ms hold, after which it closes. Gain (dB, first order): opens with 1 ms,
// closes with 150 ms. setEnabled(false) ramps the gain to 0 dB (1 ms) while detection and
// the floor keep running, so switching it back on is immediately right. No look-ahead.
class NoiseGate {
public:
    static constexpr double kOpenSlowDb = 10.0, kOpenFastDb = 14.0, kStayDb = 7.0, kDepthDb = -30.0;
    static constexpr double kFloorInitDb = -50.0, kFloorMinDb = -80.0, kFloorMaxDb = -45.0, kFloorRiseDbPerSec = 2.0;
    // Recovery while open: a level within 20 dB of the floor (not a sung phrase, which sits
    // far above it) lets the floor rise slowly, so a dip that dragged the floor below the
    // real noise (GAIN down, a re-seated cable, a capture dropout) does not hold the gate
    // open for good.
    static constexpr double kRiseOpenBandDb = 20.0, kFloorRiseOpenDbPerSec = 0.5;

    explicit NoiseGate(double rate)
        : aFast_(tauCoef(rate, 0.005)), aSlow_(tauCoef(rate, 0.020)), aOpen_(tauCoef(rate, 0.001)),
          aClose_(tauCoef(rate, 0.150)), aFloorDown_(tauCoef(rate, 0.250)), floorRise_(kFloorRiseDbPerSec / rate),
          floorRiseOpen_(kFloorRiseOpenDbPerSec / rate),
          holdSamples_(static_cast<int>(std::lround(0.120 * rate))) {
        reset();
    }

    void reset() {
        powFast_ = powSlow_ = dbToPow(kFloorInitDb);
        floorDb_ = kFloorInitDb;
        gainDb_ = kDepthDb;
        open_ = false;
        hold_ = 0;
    }

    // Also starts both detectors at the floor, so a render begins closed on the take's own
    // noise instead of opening on the -50 dBFS reset level.
    void setFloorHint(double floorDb) {
        floorDb_ = std::clamp(floorDb, kFloorMinDb, kFloorMaxDb);
        powFast_ = powSlow_ = dbToPow(floorDb_);
    }
    void setEnabled(bool on) { enabled_ = on; }

    float tick(float x) {
        const double p = static_cast<double>(x) * x;
        powFast_ = follow(powFast_, p, aFast_);
        powSlow_ = follow(powSlow_, p, aSlow_);
        const double fast = powToDb(powFast_), slow = powToDb(powSlow_);

        if (slow < floorDb_) floorDb_ = slow + aFloorDown_ * (floorDb_ - slow);
        else if (!open_) floorDb_ = std::min(floorDb_ + floorRise_, slow);
        else if (slow < floorDb_ + kRiseOpenBandDb) floorDb_ = std::min(floorDb_ + floorRiseOpen_, slow);
        floorDb_ = std::clamp(floorDb_, kFloorMinDb, kFloorMaxDb);

        if (slow >= floorDb_ + kOpenSlowDb || fast >= floorDb_ + kOpenFastDb) {
            open_ = true;
            hold_ = holdSamples_;
        } else if (open_) {
            if (slow >= floorDb_ + kStayDb) hold_ = holdSamples_;
            else if (hold_ > 0) --hold_;
            else open_ = false;
        }

        const double target = (open_ || !enabled_) ? 0.0 : kDepthDb;
        gainDb_ = follow(gainDb_, target, target > gainDb_ ? aOpen_ : aClose_);
        return static_cast<float>(x * dbToGain(gainDb_));
    }

    double floorDb() const { return floorDb_; }
    double gainDb() const { return gainDb_; }
    bool open() const { return open_; }

private:
    static double dbToPow(double db) { return std::pow(10.0, db / 10.0); }
    double aFast_, aSlow_, aOpen_, aClose_, aFloorDown_, floorRise_, floorRiseOpen_;
    int holdSamples_;
    double powFast_ = 0, powSlow_ = 0, floorDb_ = kFloorInitDb, gainDb_ = kDepthDb;
    bool open_ = false, enabled_ = true;
    int hold_ = 0;
};

// ---------------------------------------------------------------------------------------
// Slow automatic level (vocal rider) between the expander and the tuner: brings the voiced
// RMS to -18 dBFS, boosting up to +24 dB and cutting up to -12 dB (the spec's +-12 dB
// cannot bring a -30 dBFS-peak take - voiced RMS ~-42 dBFS, a quiet dynamic mic - near a
// -6 dBFS-peak one; the chain test needs +23 dB). Voiced level: 200 ms RMS, updated only while voiced.
// The gain follows the needed gain asymmetrically: boosts slowly (3 s time constant, a 12 dB
// step within 2 dB in ~5.5 s) and cuts fast (0.4 s). Anything the expander lets through
// before the singing - beat or guide-vocal bleed in the headphones - can make the gain creep
// up; the fast cut takes that excess off within a syllable of the first loud phrase instead
// of letting the compressors crush it for seconds.
// Frozen while the input is below -60 dBFS (5 ms RMS) or the caller says so (expander closed).
class AutoLevel {
public:
    static constexpr double kTargetDb = -18.0, kMaxBoostDb = 24.0, kMaxCutDb = 12.0, kSilenceDb = -60.0;
    static constexpr double kBoostSec = 3.0, kCutSec = 0.4;

    explicit AutoLevel(double rate)
        : aFast_(tauCoef(rate, 0.005)), aLevel_(tauCoef(rate, 0.200)), aBoost_(tauCoef(rate, kBoostSec)),
          aCut_(tauCoef(rate, kCutSec)), silencePow_(std::pow(10.0, kSilenceDb / 10.0)) {
        reset();
    }

    void reset() {
        fast_ = 0;
        levelPow_ = std::pow(10.0, kTargetDb / 10.0);
        gainDb_ = 0;
    }

    // Like reset(), but keeps the voiced level and the gain it converged to (a live switch
    // back into the chain continues at the gain it left with).
    void resetKeepGain() { fast_ = 0; }

    // Start from a known voiced RMS (e.g. a whole take measured offline) instead of 0 dB gain.
    void setHintDb(float voicedRmsDb) {
        const double db = std::isfinite(voicedRmsDb) ? std::clamp<double>(voicedRmsDb, -100.0, 0.0) : kTargetDb;
        levelPow_ = std::pow(10.0, db / 10.0);
        gainDb_ = std::clamp(kTargetDb - db, -kMaxCutDb, kMaxBoostDb);
    }

    float tick(float x, bool freeze = false) {
        const double p = static_cast<double>(x) * x;
        fast_ = follow(fast_, p, aFast_);
        if (!freeze && fast_ > silencePow_) {
            levelPow_ = follow(levelPow_, p, aLevel_);
            const double target = std::clamp(kTargetDb - powToDb(levelPow_), -kMaxCutDb, kMaxBoostDb);
            gainDb_ = follow(gainDb_, target, target > gainDb_ ? aBoost_ : aCut_);
        }
        return static_cast<float>(x * dbToGain(gainDb_));
    }

    double gainDb() const { return gainDb_; }

private:
    double aFast_, aLevel_, aBoost_, aCut_, silencePow_;
    double fast_ = 0, levelPow_ = 0, gainDb_ = 0;
};

// ---------------------------------------------------------------------------------------
// Block 6: proximity-effect control. A first-order low shelf at 180 Hz,
// y = x + (g - 1) * lowpass(x), cut by the excess of the low (80-250 Hz) over the mid
// (1-3 kHz) band energy beyond +8 dB, half a dB per dB, at most -6 dB; 20 ms / 300 ms.
class DynamicLowShelf {
public:
    static constexpr double kRatioThresholdDb = 8.0, kSlope = 0.5, kMaxCutDb = 6.0;

    explicit DynamicLowShelf(double rate, double shelfHz = 180.0)
        : low_(Biquad::bandpass(rate, std::sqrt(80.0 * 250.0), std::sqrt(80.0 * 250.0) / 170.0)),
          mid_(Biquad::bandpass(rate, std::sqrt(1000.0 * 3000.0), std::sqrt(1000.0 * 3000.0) / 2000.0)),
          aDet_(tauCoef(rate, 0.010)), aAtk_(tauCoef(rate, 0.020)), aRel_(tauCoef(rate, 0.300)),
          c_(1.0 - std::exp(-2 * kPi * shelfHz / rate)) {}

    void reset() {
        low_.reset();
        mid_.reset();
        pl_ = pm_ = cutDb_ = lp_ = 0;
    }

    float tick(float x) {
        const double l = low_.run(x), m = mid_.run(x);
        pl_ = follow(pl_, l * l, aDet_);
        pm_ = follow(pm_, m * m, aDet_);
        // The 1e-9 (-90 dBFS) floor makes near-silence read as a 0 dB ratio (no cut).
        const double excess = powToDb(pl_ + 1e-9) - powToDb(pm_ + 1e-9) - kRatioThresholdDb;
        const double target = std::clamp(excess * kSlope, 0.0, kMaxCutDb);
        cutDb_ = follow(cutDb_, target, target > cutDb_ ? aAtk_ : aRel_);
        lp_ = flush(lp_ + c_ * (x - lp_));
        return static_cast<float>(x + (dbToGain(-cutDb_) - 1.0) * lp_);
    }

    double cutDb() const { return cutDb_; }

private:
    Biquad low_, mid_;
    double aDet_, aAtk_, aRel_, c_;
    double pl_ = 0, pm_ = 0, cutDb_ = 0, lp_ = 0;
};

// ---------------------------------------------------------------------------------------
// Blocks 7/13: causal split-band de-esser. The band is a 0 dB-peak band-pass centred at
// sqrt(low*high) with Q = centre / (high - low); rest = x - band, out = rest + g * band.
// Relative threshold: the band's share of the full-band power (1 ms RMS each; the full band
// gets a -60 dBFS floor) above -12 dB is cut 3 dB per 4 dB, at most maxDb; gain attack
// 0.5 ms, release 60 ms. No look-ahead.
class DeEsser {
public:
    static constexpr double kRelThresholdDb = -12.0, kSlope = 0.75;

    DeEsser(double rate, double lowHz, double highHz, double maxDb)
        : band_(Biquad::bandpass(rate, std::sqrt(lowHz * highHz), std::sqrt(lowHz * highHz) / std::max(1.0, highHz - lowHz))),
          maxDb_(std::max(0.0, maxDb)), aDet_(tauCoef(rate, 0.001)), aAtk_(tauCoef(rate, 0.0005)),
          aRel_(tauCoef(rate, 0.060)) {}

    void reset() {
        band_.reset();
        pb_ = pf_ = cutDb_ = 0;
    }

    float tick(float x) {
        const double b = band_.run(x);
        pb_ = follow(pb_, b * b, aDet_);
        pf_ = follow(pf_, static_cast<double>(x) * x, aDet_);
        const double share = powToDb(pb_) - powToDb(pf_ + 1e-6);
        const double target = std::clamp((share - kRelThresholdDb) * kSlope, 0.0, maxDb_);
        cutDb_ = follow(cutDb_, target, target > cutDb_ ? aAtk_ : aRel_);
        return static_cast<float>(x + (dbToGain(-cutDb_) - 1.0) * b);
    }

    double cutDb() const { return cutDb_; }

private:
    Biquad band_;
    double maxDb_, aDet_, aAtk_, aRel_;
    double pb_ = 0, pf_ = 0, cutDb_ = 0;
};

// Soft-knee gain computer: gain reduction in dB (>= 0) for a level in dB.
inline double kneeGr(double levelDb, double thresholdDb, double ratio, double kneeDb) {
    const double over = levelDb - thresholdDb, slope = 1.0 - 1.0 / ratio;
    if (2 * over <= -kneeDb) return 0.0;
    if (2 * over >= kneeDb) return over * slope;
    const double t = over + kneeDb / 2;
    return slope * t * t / (2 * kneeDb);
}

// ---------------------------------------------------------------------------------------
// Block 8: 1176-style FET compressor. Feed-forward, sample-peak detection on a 120 Hz
// high-passed side chain, 4:1 with a 6 dB soft knee, attack 0.5 ms / release 80 ms on the
// gain reduction (branching smoother in dB). Threshold -15 dBFS peak gives ~4 dB on the
// peaks of a -18 dBFS RMS voice.
class Comp1176 {
public:
    static constexpr double kRatio = 4.0, kKneeDb = 6.0;

    explicit Comp1176(double rate, double thresholdDb = -15.0)
        : sc_(Biquad::highpass(rate, 120.0, 0.70710678)), thresholdDb_(thresholdDb), aAtk_(tauCoef(rate, 0.0005)),
          aRel_(tauCoef(rate, 0.080)) {}

    void reset() {
        sc_.reset();
        grDb_ = 0;
    }

    float tick(float x) {
        const double s = sc_.run(x);
        const double target = kneeGr(20.0 * std::log10(std::fabs(s) + 1e-15), thresholdDb_, kRatio, kKneeDb);
        grDb_ = follow(grDb_, target, target > grDb_ ? aAtk_ : aRel_);
        return static_cast<float>(x * dbToGain(-grDb_));
    }

    double grDb() const { return grDb_; }

private:
    Biquad sc_;
    double thresholdDb_, aAtk_, aRel_;
    double grDb_ = 0;
};

// ---------------------------------------------------------------------------------------
// Block 9: LA-2A-style leveler. 10 ms RMS detector, ~3:1 with a 10 dB soft knee. The
// threshold is set so an input at `refDb` RMS gets `targetGrDb` of reduction (ON 3, MAX 5).
// The default -20 dBFS is a -18 dBFS voice after the 1176 alone; VocalChain passes the
// level its voice reaches the leveler at (after the subtractive EQ as well).
// Two-stage release like the optical cell: half of the reduction recovers with 20 ms
// (about 50 % released after 60 ms), the other half with 500 ms (gone after ~1.5 s);
// both halves attack with 10 ms.
class LevelerLA2A {
public:
    static constexpr double kRatio = 3.0, kKneeDb = 10.0, kRefDb = -20.0;

    LevelerLA2A(double rate, double targetGrDb, double refDb = kRefDb)
        : refDb_(refDb), aDet_(tauCoef(rate, 0.010)), aAtk_(tauCoef(rate, 0.010)), aFast_(tauCoef(rate, 0.020)),
          aSlow_(tauCoef(rate, 0.500)) {
        setTargetGrDb(targetGrDb);
    }

    // Changes only the threshold (real-time safe); the reduction moves with the usual
    // attack/release.
    void setTargetGrDb(double targetGrDb) { thresholdDb_ = refDb_ - std::max(0.0, targetGrDb) * kRatio / (kRatio - 1.0); }

    void reset() { pow_ = fast_ = slow_ = 0; }

    float tick(float x) {
        pow_ = follow(pow_, static_cast<double>(x) * x, aDet_);
        const double target = kneeGr(powToDb(pow_), thresholdDb_, kRatio, kKneeDb);
        fast_ = follow(fast_, target, target > fast_ ? aAtk_ : aFast_);
        slow_ = follow(slow_, target, target > slow_ ? aAtk_ : aSlow_);
        return static_cast<float>(x * dbToGain(-grDb()));
    }

    double grDb() const { return 0.5 * (fast_ + slow_); }

private:
    double refDb_, thresholdDb_ = 0, aDet_, aAtk_, aFast_, aSlow_;
    double pow_ = 0, fast_ = 0, slow_ = 0;
};

// ---------------------------------------------------------------------------------------
// Polyphase IIR half-band filter (two allpass paths, Valenzuela/Constantinides; the
// HIIR design: 8 coefficients, transition 0.04 -> ~99 dB stopband, passband to 20.2 kHz
// at 48 kHz). Group delay ~3.6 samples of the 2x rate per filter at low frequencies.
class HalfBand2x {
public:
    static constexpr int kCoefs = 8;
    static constexpr double kCoef[kCoefs] = {0.04063346, 0.15050513, 0.30075706, 0.4607745,
                                             0.60952431, 0.73850384, 0.84922381, 0.94974278};

    void reset() {
        for (auto& p : x_) p = 0;
        for (auto& p : y_) p = 0;
    }

    // Upsample one input sample to two output samples (unity gain).
    void up(double in, double& out0, double& out1) {
        out0 = path(0, in);
        out1 = path(1, in);
    }
    // Downsample two samples (in0 earlier) to one.
    double down(double in0, double in1) { return 0.5 * (path(0, in1) + path(1, in0)); }

private:
    // Path p: first-order allpasses (a + z^-1) / (1 + a z^-1) at the low rate with the
    // even (p = 0) or odd (p = 1) coefficients.
    double path(int p, double v) {
        for (int i = p; i < kCoefs; i += 2) {
            const double y = kCoef[i] * (v - y_[i]) + x_[i];
            x_[i] = v;
            y_[i] = flush(y);
            v = y;
        }
        return v;
    }
    double x_[kCoefs] = {}, y_[kCoefs] = {};
};

// Block 10: asymmetric tanh saturation at 2x (IIR half-band up/down), normalised to unity
// small-signal gain, then a 15 Hz DC blocker for the offset the asymmetry creates.
// Drive 1.3, bias 0.04: ~1.2 % THD at -12 dBFS, ~3-4 % at -6 dBFS peaks.
// Group delay (small signal, measured): 2.96 samples at 1 kHz, 3.12 at 5 kHz (48 kHz).
class Saturator {
public:
    explicit Saturator(double rate, double drive = 1.3, double bias = 0.04)
        : drive_(drive), bias_(bias), t0_(std::tanh(drive * bias)), norm_(1.0 / (drive * (1.0 - t0_ * t0_))),
          dcR_(std::exp(-2 * kPi * 15.0 / rate)) {}

    void reset() {
        up_.reset();
        down_.reset();
        dcX_ = dcY_ = 0;
    }

    float tick(float x) {
        double u0, u1;
        up_.up(x, u0, u1);
        const double v = down_.down(shape(u0), shape(u1));
        const double y = v - dcX_ + dcR_ * dcY_;
        dcX_ = v;
        dcY_ = flush(y);
        return static_cast<float>(y);
    }

private:
    // u == 0 maps to exactly 0: t0_ may be constant-folded at compile time and differ from
    // the run-time tanh by an ulp, which would turn digital silence into a 1e-17 offset.
    double shape(double u) const { return u == 0.0 ? 0.0 : (std::tanh(drive_ * (u + bias_)) - t0_) * norm_; }

    HalfBand2x up_, down_;
    double drive_, bias_, t0_, norm_, dcR_;
    double dcX_ = 0, dcY_ = 0;
};

// ---------------------------------------------------------------------------------------
// Block 11: exciter. Side chain: 2nd-order HPF 3.5 kHz -> 2nd-harmonic generator
// e^2 / (|e| envelope + 0.01) (level-proportional for real content, squared - i.e. far
// below the hiss - for quiet input) -> 4th-order HPF 6 kHz -> mixed in at -18 dB.
// Silence in gives exactly silence out.
class Exciter {
public:
    static constexpr double kBlendDb = -18.0, kGenFloor = 0.01;

    explicit Exciter(double rate)
        : hpIn_(Biquad::highpass(rate, 3500.0, 0.70710678)), aEnv_(tauCoef(rate, 0.005)), blend_(dbToGain(kBlendDb)) {
        hpOut_.s[0] = Biquad::highpass(rate, 6000.0, 0.54119610);  // 4th-order Butterworth
        hpOut_.s[1] = Biquad::highpass(rate, 6000.0, 1.30656296);
    }

    void reset() {
        hpIn_.reset();
        hpOut_.reset();
        env_ = 0;
    }

    float tick(float x) {
        const double e = hpIn_.run(x);
        env_ = follow(env_, std::fabs(e), aEnv_);
        const double gen = e * e / (env_ + kGenFloor);
        double h = gen;
        for (auto& f : hpOut_.s) h = f.run(h);
        return static_cast<float>(x + blend_ * h);
    }

private:
    Biquad hpIn_;
    Cascade<2> hpOut_;
    double aEnv_, blend_;
    double env_ = 0;
};

// ---------------------------------------------------------------------------------------
// Block 16: output limiter. 1 ms look-ahead (48 samples at 48 kHz), ceiling 0.891 (-1 dBFS),
// release 80 ms. Peak detection approximates 2x true peak: each new sample and the
// midpoint between the two previous ones (4-tap cubic interpolation). Required gain ->
// 49-sample sliding minimum -> release smoother (instant down, 80 ms up) -> 47-sample moving
// average, so the gain reaches the required value by the time the peak leaves the delay
// line. A final clamp to the ceiling is a safety net only (counted in safetyClips()).
class Limiter {
public:
    explicit Limiter(double rate, double ceiling = 0.891, double releaseSec = 0.080)
        : D_(std::max(2, static_cast<int>(std::lround(0.001 * rate)))), W_(D_ + 1), B_(D_ - 1),
          ceiling_(ceiling), aRel_(tauCoef(rate, releaseSec)), delay_(D_ + 1), dqVal_(W_ + 1),
          dqIdx_(W_ + 1), box_(B_) {
        reset();
    }

    int latency() const { return D_; }
    std::int64_t safetyClips() const { return clips_; }

    void reset() {
        std::fill(delay_.begin(), delay_.end(), 0.0f);
        std::fill(box_.begin(), box_.end(), 1.0);
        boxSum_ = B_;
        boxPos_ = 0;
        dqHead_ = dqSize_ = 0;
        h0_ = h1_ = h2_ = 0;
        r_ = 1.0;
        n_ = 0;
        dPos_ = 0;
        clips_ = 0;
    }

    float tick(float x) {
        // Peak estimate: this sample and the interpolated midpoint between x[n-2] and x[n-1].
        const double mid = (9.0 * (h1_ + h0_) - (h2_ + x)) / 16.0;
        h2_ = h1_;
        h1_ = h0_;
        h0_ = x;
        const double peak = std::max(std::fabs(static_cast<double>(x)), std::fabs(mid));
        const double req = peak > ceiling_ ? ceiling_ / peak : 1.0;

        // Sliding minimum of the required gain over the last W_ samples (monotonic deque).
        while (dqSize_ > 0 && dqVal_[slot(dqSize_ - 1)] >= req) --dqSize_;
        dqVal_[slot(dqSize_)] = req;
        dqIdx_[slot(dqSize_)] = n_;
        ++dqSize_;
        while (dqIdx_[dqHead_] <= n_ - W_) {
            dqHead_ = (dqHead_ + 1) % (W_ + 1);
            --dqSize_;
        }
        const double held = dqVal_[dqHead_];
        ++n_;

        // Release: instant down, 80 ms back up (always <= held).
        r_ = held < r_ ? held : held + aRel_ * (r_ - held);

        // Moving average over B_ samples; resummed every lap so rounding cannot drift.
        boxSum_ += r_ - box_[boxPos_];
        box_[boxPos_] = r_;
        if (++boxPos_ == B_) {
            boxPos_ = 0;
            boxSum_ = 0;
            for (double v : box_) boxSum_ += v;
        }
        const double gain = boxSum_ / B_;

        // Delay line: D_ samples.
        delay_[dPos_] = x;
        dPos_ = (dPos_ + 1) % (D_ + 1);
        double y = delay_[dPos_] * gain;
        if (std::fabs(y) > ceiling_) {
            if (std::fabs(y) > ceiling_ * (1.0 + 1e-6)) ++clips_;
            y = std::clamp(y, -ceiling_, ceiling_);
        }
        return static_cast<float>(y);
    }

private:
    int slot(int k) const { return (dqHead_ + k) % (W_ + 1); }

    int D_, W_, B_;
    double ceiling_, aRel_;
    std::vector<float> delay_;
    std::vector<double> dqVal_;
    std::vector<std::int64_t> dqIdx_;
    std::vector<double> box_;
    double boxSum_ = 0;
    int boxPos_ = 0, dqHead_ = 0, dqSize_ = 0, dPos_ = 0;
    double h0_ = 0, h1_ = 0, h2_ = 0, r_ = 1;
    std::int64_t n_ = 0, clips_ = 0;
};

}  // namespace ta::fx
