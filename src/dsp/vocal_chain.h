// mode3 pro vocal chain: cleanup -> tune -> mix -> space, the same processing live and on
// saved takes.
//
//   HPF 90 Hz + DC -> hum cuts -> expander -> AutoLevel (frozen while the expander is
//   closed) -> ClassicTune -> subtractive EQ -> dynamic low shelf -> de-esser A -> 1176 ->
//   LA-2A -> saturator (2x) -> exciter -> additive EQ -> de-esser B = dry
//   send: dry -> de-esser -> reverb (15 ms pre-delay, diffusers, 8-line FDN, 0.9 s, return
//         HPF 250 Hz / LPF 7 kHz) at -14 dB
//         (+ MAX: 250 ms delay, 20 % feedback, HPF 300 Hz / LPF 5 kHz in the loop, ducked
//          by the dry voice, at -18 dB)
//   dry + returns -> fixed make-up gain -> limiter (1 ms look-ahead, -1 dBFS)
//
// All preset values live in VocalChain::preset() and the constants below.
//
// Levels: 1 = ON (natural), 2 = MAX (instant tune, more leveling, delay), 0 = off: the output
// is the input delayed by latency(), bit for bit. The chain keeps running at level 0 (the
// AutoLevel and the expander's noise floor stay current), and a change between off and on
// crossfades over 5 ms. ON <-> MAX ramps the delay send and the make-up gain over 5 ms;
// tuner and leveler settings change at once (both smooth their own gain/correction).
//
// Every block runs per sample, so the output does not depend on the block size. Tails:
// processing zeros after the input lets the reverb and delay ring out naturally (a file
// render keeps feeding zeros until the output is quiet).
//
// Real-time safe: all buffers are allocated in the constructor; process(), setLevel(),
// setKey(), setLevelHint(), reset() and resetKeepLevel() do not allocate, lock or do I/O.
// The chain owns blocks with std::vector members, so it is not copyable (a copy would
// allocate).
//
// Latency: latency() = ClassicTune (8) + limiter look-ahead (48 at 48 kHz) + the
// saturator's oversampling group delay (3) = 59 samples at 48 kHz (1.23 ms).
//
// Without its tuner (withTune = false) the chain is the "mix" that follows another tuner
// (VER1 / VER2) or the plain voice (SELF): the same cleanup, mixing, space and limiter,
// latency 51 samples at 48 kHz; setKey/setOutOfKey then do nothing audible.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "dsp/classic_tune.h"
#include "dsp/vocal_fx.h"

namespace ta {

namespace fx {

// Plate/room reverb for the send: pre-delay -> 4 series Schroeder allpass diffusers ->
// 8-line feedback delay network (Hadamard feedback, per-line gain for the decay time, a
// one-pole low-pass in each loop so highs die sooner) -> return HPF / LPF.
// Normalised so a steady broadband input comes back at about the same energy before the
// return filters; the chain sets the wet level.
class FdnReverb {
public:
    static constexpr int kLines = 8;
    static constexpr double kLineMs[kLines] = {31.3, 37.9, 41.7, 47.3, 53.9, 59.3, 67.1, 73.7};
    static constexpr double kDiffuserMs[4] = {4.7, 3.6, 12.7, 9.3};
    static constexpr double kDiffuserGain = 0.6;
    static constexpr double kDampHz = 9000.0;  // loop low-pass: highs decay faster

    FdnReverb(double rate, double decaySec, double predelaySec, double returnHpHz, double returnLpHz)
        : pre_(static_cast<std::size_t>(std::max(1L, std::lround(predelaySec * rate)))),
          damp_(std::exp(-2 * kPi * kDampHz / rate)),
          hp_(Biquad::highpass(rate, returnHpHz, 0.70710678)),
          lp_(Biquad::lowpass(rate, returnLpHz, 0.70710678)) {
        double g2 = 0;
        for (int i = 0; i < kLines; ++i) {
            line_[i].assign(static_cast<std::size_t>(std::max(1L, std::lround(kLineMs[i] * 0.001 * rate))), 0.0f);
            gain_[i] = std::pow(10.0, -3.0 * static_cast<double>(line_[i].size()) / (decaySec * rate));
            g2 += gain_[i] * gain_[i] / kLines;
        }
        for (int i = 0; i < 4; ++i)
            diff_[i].assign(static_cast<std::size_t>(std::max(1L, std::lround(kDiffuserMs[i] * 0.001 * rate))), 0.0f);
        // Energy of the network's response to a unit input ~ 1 / (8 (1 - g^2)) with the
        // +-1/sqrt(8) input and output taps; this scale brings it to ~1.
        outScale_ = std::sqrt(8.0 * (1.0 - g2));
        reset();
    }

    void reset() {
        std::fill(pre_.begin(), pre_.end(), 0.0f);
        prePos_ = 0;
        for (int i = 0; i < 4; ++i) {
            std::fill(diff_[i].begin(), diff_[i].end(), 0.0f);
            diffPos_[i] = 0;
        }
        for (int i = 0; i < kLines; ++i) {
            std::fill(line_[i].begin(), line_[i].end(), 0.0f);
            linePos_[i] = 0;
            lpf_[i] = 0;
        }
        hp_.reset();
        lp_.reset();
    }

    double tick(double x) {
        // Pre-delay.
        double v = pre_[prePos_];
        pre_[prePos_] = static_cast<float>(x);
        if (++prePos_ == pre_.size()) prePos_ = 0;
        // Diffusers: w = v + g w[n-M], out = w[n-M] - g w.
        for (int i = 0; i < 4; ++i) {
            const double z = diff_[i][diffPos_[i]];
            const double w = flush(v + kDiffuserGain * z);
            diff_[i][diffPos_[i]] = static_cast<float>(w);
            if (++diffPos_[i] == diff_[i].size()) diffPos_[i] = 0;
            v = z - kDiffuserGain * w;
        }
        // Network: read every line, damp and attenuate, mix (Hadamard), write back + input.
        double o[kLines], s[kLines], out = 0;
        for (int i = 0; i < kLines; ++i) {
            o[i] = line_[i][linePos_[i]];
            out += (i & 2 ? -o[i] : o[i]);
            lpf_[i] = flush(o[i] + damp_ * (lpf_[i] - o[i]));
            s[i] = gain_[i] * lpf_[i];
        }
        for (int h = 1; h < kLines; h <<= 1)
            for (int i = 0; i < kLines; i += 2 * h)
                for (int j = i; j < i + h; ++j) {
                    const double a = s[j], b = s[j + h];
                    s[j] = a + b;
                    s[j + h] = a - b;
                }
        const double in = v * kTap;
        for (int i = 0; i < kLines; ++i) {
            line_[i][linePos_[i]] = static_cast<float>(flush(s[i] * kTap + (i & 1 ? -in : in)));
            if (++linePos_[i] == line_[i].size()) linePos_[i] = 0;
        }
        return lp_.run(hp_.run(out * kTap * outScale_));
    }

private:
    static constexpr double kTap = 0.35355339059327373;  // 1 / sqrt(8)

    std::vector<float> pre_;
    std::size_t prePos_ = 0;
    std::array<std::vector<float>, 4> diff_;
    std::array<std::size_t, 4> diffPos_{};
    std::array<std::vector<float>, kLines> line_;
    std::array<std::size_t, kLines> linePos_{};
    std::array<double, kLines> gain_{}, lpf_{};
    double damp_, outScale_ = 1;
    Biquad hp_, lp_;
};

// Feedback delay for the send: a fixed delay line; each repeat passes the loop HPF/LPF
// (so repeats get thinner and darker) and is fed back with `feedback`. Returns the echo.
class SendDelay {
public:
    SendDelay(double rate, double seconds, double feedback, double hpHz, double lpHz)
        : buf_(static_cast<std::size_t>(std::max(1L, std::lround(seconds * rate))), 0.0f),
          fb_(feedback),
          hp_(Biquad::highpass(rate, hpHz, 0.70710678)),
          lp_(Biquad::lowpass(rate, lpHz, 0.70710678)) {}

    std::size_t delaySamples() const { return buf_.size(); }

    void reset() {
        std::fill(buf_.begin(), buf_.end(), 0.0f);
        pos_ = 0;
        hp_.reset();
        lp_.reset();
    }

    double tick(double x) {
        const double echo = lp_.run(hp_.run(buf_[pos_]));
        buf_[pos_] = static_cast<float>(flush(x + fb_ * echo));
        if (++pos_ == buf_.size()) pos_ = 0;
        return echo;
    }

private:
    std::vector<float> buf_;
    std::size_t pos_ = 0;
    double fb_;
    Biquad hp_, lp_;
};

}  // namespace fx

class VocalChain {
public:
    // Per-level settings (level 1 = ON, 2 = MAX).
    struct Preset {
        ClassicParams tune;
        double levelerGrDb;  // LA-2A target gain reduction
        bool delay;          // 250 ms delay send
        double makeupDb;     // fixed output gain before the limiter
    };

    static Preset preset(int level) {
        Preset p{};
        if (level >= 2) {  // MAX: instant tune (old VER3 MAX), more leveling, delay
            p.tune.retuneMs = 0;
            p.tune.humanize = 0;
            p.tune.flex = 0;
            p.tune.hysteresisCents = 3;
            p.tune.eps = 0.10f;
            p.tune.ignoreVibrato = false;
            p.levelerGrDb = 5.0;
            p.delay = true;
            p.makeupDb = kMakeupOnDb + 2.0;  // the leveler takes ~2 dB more
        } else {  // ON: VER2 ON tune values
            p.tune.retuneMs = 35;
            p.tune.humanize = 30;
            p.tune.flex = 30;
            p.tune.hysteresisCents = 12;
            p.tune.eps = 0.10f;
            p.tune.ignoreVibrato = true;
            p.levelerGrDb = 3.0;
            p.delay = false;
            p.makeupDb = kMakeupOnDb;
        }
        return p;
    }

    // Space (both levels; delay at MAX only).
    static constexpr double kReverbDecaySec = 0.9, kReverbPredelaySec = 0.015, kReverbWetDb = -14.0;
    static constexpr double kReverbReturnHpHz = 250.0, kReverbReturnLpHz = 7000.0;
    static constexpr double kDelaySec = 0.250, kDelayFeedback = 0.20, kDelayHpHz = 300.0, kDelayLpHz = 5000.0;
    static constexpr double kDelayWetDb = -18.0;
    // Ducking of the delay return by the dry voice (before make-up, where a voice sits near
    // -25 dBFS RMS): the dry level (power, 10 ms attack, 60 ms release) above -38 dBFS ducks
    // 1 dB per dB, at most 8 dB - full while singing, released ~0.1 s into a gap.
    static constexpr double kDuckThresholdDb = -38.0, kDuckSlope = 1.0, kDuckMaxDb = 8.0;
    static constexpr double kDuckAttackSec = 0.010, kDuckReleaseSec = 0.060;
    // Make-up for ON: the voice leaves the mix stage around -22/-23 dBFS RMS (AutoLevel
    // -18 dBFS minus the compressors); this brings the vocal alone near -16 LUFS.
    static constexpr double kMakeupOnDb = 11.5;
    // RMS at which a -18 dBFS voice reaches the leveler (after the subtractive EQ and the
    // 1176, measured on the synthetic voice); the leveler's target GR is set at this level.
    static constexpr double kLevelerRefDb = -23.0;
    // Saturator drive in the chain (peak THD ~1-3 % at the in-chain peak level).
    static constexpr double kSaturatorDrive = 1.6;
    static constexpr int kSaturatorDelay = 3;  // its group delay, rounded (samples)
    static constexpr double kFadeSec = 0.005;

    explicit VocalChain(double rate, bool withTune = true)
        : cleanup_(rate), expander_(rate), autoLevel_(rate), tune_(rate), cut_(rate), shelf_(rate),
          deessA_(rate, 4500.0, 9000.0, 3.0), comp_(rate), leveler_(rate, 3.0, kLevelerRefDb), sat_(rate, kSaturatorDrive),
          exciter_(rate), boost_(rate), deessB_(rate, 5000.0, 9000.0, 6.0), deessSend_(rate, 4500.0, 9000.0, 6.0),
          reverb_(rate, kReverbDecaySec, kReverbPredelaySec, kReverbReturnHpHz, kReverbReturnLpHz),
          delay_(rate, kDelaySec, kDelayFeedback, kDelayHpHz, kDelayLpHz), limiter_(rate), withTune_(withTune),
          latency_((withTune ? tune_.latency() : 0) + limiter_.latency() + kSaturatorDelay),
          dry_(static_cast<std::size_t>(latency_) + 1, 0.0f),
          fadeN_(std::max(1.0, kFadeSec * rate)),
          aDuckAtk_(fx::tauCoef(rate, kDuckAttackSec)), aDuckRel_(fx::tauCoef(rate, kDuckReleaseSec)),
          reverbWet_(fx::dbToGain(kReverbWetDb)), delayWet_(fx::dbToGain(kDelayWetDb)) {
        applyLevel(1);
        reset();
    }

    VocalChain(const VocalChain&) = delete;
    VocalChain& operator=(const VocalChain&) = delete;

    // 0 = off (delayed input), 1 = ON, 2 = MAX. Parameters only; real-time safe.
    void setLevel(int level) {
        level = std::clamp(level, 0, 2);
        if (level == level_) return;
        applyLevel(level);
        if (fresh_) snap();  // nothing processed since reset(): start at the new settings
    }
    int level() const { return level_; }

    void setKey(int tonic, bool minor) { tune_.setKey(tonic, minor); }
    void setOutOfKey(bool on) { tune_.setOutOfKey(on); }

    // Start the AutoLevel from a known voiced RMS (file renders: the whole take, high-passed
    // at 90 Hz like the AutoLevel input, frames within 20 dB of its loud end).
    // Call after reset().
    void setLevelHint(float voicedRmsDb) { autoLevel_.setHintDb(voicedRmsDb); }

    void reset() {
        autoLevel_.reset();
        resetBlocks();
    }

    // reset() except the AutoLevel, which keeps its voiced level and gain: a live switch
    // back into the chain starts at the level it left with instead of 0 dB (the AutoLevel
    // takes seconds to converge). Everything else - delay lines, envelopes, the tuner,
    // the reverb and delay tails - starts clean as after reset().
    void resetKeepLevel() {
        autoLevel_.resetKeepGain();
        resetBlocks();
    }

    void process(const float* in, float* out, std::size_t n) {
        if (n > 0) fresh_ = false;
        for (std::size_t i = 0; i < n; ++i) out[i] = tick(in[i]);
    }

    std::int64_t latency() const { return latency_; }
    const TuneState& state() const { return tune_.state(); }
    int keyTonic() const { return tune_.keyTonic(); }

    // Diagnostics (tests, tuning by ear).
    const fx::Expander& expander() const { return expander_; }
    const fx::AutoLevel& autoLevel() const { return autoLevel_; }
    const fx::DynamicLowShelf& lowShelf() const { return shelf_; }
    const fx::Comp1176& comp() const { return comp_; }
    const fx::LevelerLA2A& leveler() const { return leveler_; }
    const fx::Limiter& limiter() const { return limiter_; }
    float saturatorInput() const { return satIn_; }  // last sample entering the saturator
    float limiterInput() const { return limIn_; }    // last sample entering the limiter
    double duckDb() const { return duckDb_; }        // current ducking of the delay return

private:
    void resetBlocks() {
        cleanup_.reset();
        expander_.reset();
        tune_.reset();
        cut_.reset();
        shelf_.reset();
        deessA_.reset();
        comp_.reset();
        leveler_.reset();
        sat_.reset();
        exciter_.reset();
        boost_.reset();
        deessB_.reset();
        deessSend_.reset();
        reverb_.reset();
        delay_.reset();
        limiter_.reset();
        std::fill(dry_.begin(), dry_.end(), 0.0f);
        dryPos_ = 0;
        duckPow_ = duckDb_ = 0;
        satIn_ = limIn_ = 0;
        snap();
        fresh_ = true;
    }

    void applyLevel(int level) {
        level_ = level;
        if (level > 0) {
            const Preset p = preset(level);
            tune_.setParams(p.tune);
            leveler_.setTargetGrDb(p.levelerGrDb);
            delaySendTarget_ = p.delay ? 1.0 : 0.0;
            makeupTarget_ = fx::dbToGain(p.makeupDb);
            makeupStep_ = std::fabs(makeupTarget_ - makeup_) / fadeN_;
        }
        wetTarget_ = level > 0 ? 1.0 : 0.0;
    }

    void snap() {
        wet_ = wetTarget_;
        delaySend_ = delaySendTarget_;
        makeup_ = makeupTarget_;
    }

    // Linear ramp of `v` towards `target` by `step` per sample; lands exactly.
    static void ramp(double& v, double target, double step) {
        if (std::fabs(target - v) <= step) v = target;
        else v += target > v ? step : -step;
    }

    float tick(float x) {
        // Dry path for level 0 (and the off/on crossfade): the input delayed by latency_.
        dry_[dryPos_] = x;
        if (++dryPos_ == dry_.size()) dryPos_ = 0;
        const float delayed = dry_[dryPos_];

        ramp(wet_, wetTarget_, 1.0 / fadeN_);
        ramp(delaySend_, delaySendTarget_, 1.0 / fadeN_);
        ramp(makeup_, makeupTarget_, makeupStep_);

        float v = cleanup_.tick(x);
        v = expander_.tick(v);
        v = autoLevel_.tick(v, expander_.closed());
        float t = v;
        if (withTune_) tune_.process(&v, &t, 1);
        v = cut_.tick(t);
        v = shelf_.tick(v);
        v = deessA_.tick(v);
        v = comp_.tick(v);
        v = leveler_.tick(v);
        satIn_ = v;
        v = sat_.tick(v);
        v = exciter_.tick(v);
        v = boost_.tick(v);
        const double dry = deessB_.tick(v);

        // Sends.
        const double send = deessSend_.tick(static_cast<float>(dry));
        const double rev = reverb_.tick(send);
        const double echo = delay_.tick(send * delaySend_);
        duckPow_ = fx::follow(duckPow_, dry * dry, dry * dry > duckPow_ ? aDuckAtk_ : aDuckRel_);
        duckDb_ = std::clamp((fx::powToDb(duckPow_) - kDuckThresholdDb) * kDuckSlope, 0.0, kDuckMaxDb);
        const double mix = dry + reverbWet_ * rev + delayWet_ * fx::dbToGain(-duckDb_) * echo;

        limIn_ = static_cast<float>(mix * makeup_);
        const float wet = limiter_.tick(limIn_);
        if (wet_ >= 1.0) return wet;
        if (wet_ <= 0.0) return delayed;
        return static_cast<float>(delayed + wet_ * (static_cast<double>(wet) - delayed));
    }

    fx::Cleanup cleanup_;
    fx::Expander expander_;
    fx::AutoLevel autoLevel_;
    ClassicTune tune_;
    fx::SubtractiveEq cut_;
    fx::DynamicLowShelf shelf_;
    fx::DeEsser deessA_;
    fx::Comp1176 comp_;
    fx::LevelerLA2A leveler_;
    fx::Saturator sat_;
    fx::Exciter exciter_;
    fx::AdditiveEq boost_;
    fx::DeEsser deessB_, deessSend_;
    fx::FdnReverb reverb_;
    fx::SendDelay delay_;
    fx::Limiter limiter_;

    bool withTune_;
    std::int64_t latency_;
    std::vector<float> dry_;
    std::size_t dryPos_ = 0;
    double fadeN_;
    double aDuckAtk_, aDuckRel_, reverbWet_, delayWet_;
    double duckPow_ = 0;
    int level_ = -1;
    double wetTarget_ = 1, wet_ = 1, delaySendTarget_ = 0, delaySend_ = 0, makeupTarget_ = 1, makeup_ = 1, makeupStep_ = 0;
    bool fresh_ = true;
    float satIn_ = 0, limIn_ = 0;
    double duckDb_ = 0;
};

}  // namespace ta
