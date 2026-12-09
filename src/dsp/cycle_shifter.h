// Classic pitch shifter: variable-rate resampling with whole-cycle repeat/drop
// (the scheme of the expired patent US 5,973,252).
//
// Input is written at W; a fractional read pointer R advances by `ratio` per sample
// and is read with a 16-tap Blackman-windowed sinc. Reading faster than writing
// raises the pitch; to stay inside the buffer the pointer jumps by one input pitch
// period P: when W - R < m it repeats a cycle (R -= P), when W - R > P + m it drops one
// (R += P). Each jump crossfades over P/8 so the seam does not click.
//
// Transparency: when |ratio| stays within 0.5 cent (or the input is unvoiced,
// periodSamples = 0) for 20 ms, the reader crossfades over 5 ms back to the exact
// integer delay W - m. From then on the output is x[n - m] bit for bit (plain read,
// no interpolation, no gain) until the ratio moves again.
//
// Delay: latency() = m = 8 samples; the instantaneous delay ranges over about
// m .. P + m (plus a few samples of jump look-ahead when shifting up).
//
// Real-time safe: all buffers are allocated in the constructor.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ta {

class CycleShifter {
public:
    explicit CycleShifter(double rate)
        : maxPeriod_(std::ceil(rate / kMinHz)),
          resyncN_(static_cast<std::int64_t>(std::lround(rate * 0.020))),
          resyncFade_(static_cast<std::int64_t>(std::lround(rate * 0.005))),
          maxDelay_(2 * maxPeriod_ + kM + 16) {
        std::size_t size = 1;
        while (size < static_cast<std::size_t>(maxDelay_) + 2 * kTaps) size <<= 1;
        buf_.assign(size, 0.0f);
        mask_ = static_cast<std::int64_t>(size - 1);
        // Kernel rows for fractional positions f = p / kPhases, p = 0..kPhases. Tap k
        // (k = -7..8) weights sample floor(R) + k at distance x = k - f from R.
        kernel_.assign((kPhases + 1) * kTaps, 0.0f);
        for (int p = 0; p <= kPhases; ++p) {
            const double f = static_cast<double>(p) / kPhases;
            double row[kTaps], sum = 0;
            for (int t = 0; t < kTaps; ++t) {
                const double x = (t - (kTaps / 2 - 1)) - f;
                const double sinc = std::fabs(x) < 1e-12 ? 1.0 : std::sin(kPi * x) / (kPi * x);
                const double a = kPi * x / (kTaps / 2);
                const double win = std::fabs(x) >= kTaps / 2 ? 0.0 : 0.42 + 0.5 * std::cos(a) + 0.08 * std::cos(2 * a);
                row[t] = sinc * win;
                sum += row[t];
            }
            for (int t = 0; t < kTaps; ++t) kernel_[p * kTaps + t] = static_cast<float>(row[t] / sum);
        }
        reset();
    }

    std::int64_t latency() const { return kM; }

    // Output delay in samples of the current read voice (m while transparent).
    double delay() const { return transparent_ ? static_cast<double>(kM) : d_; }

    // True once the output is the plain integer delay x[n - m] (no crossfade running).
    bool transparent() const { return transparent_ && fadeLeft_ == 0; }

    void reset() {
        std::fill(buf_.begin(), buf_.end(), 0.0f);
        w_ = 0;
        d_ = kM;
        dOld_ = kM;
        transparent_ = true;
        fadeLeft_ = 0;
        fadeLen_ = 1;
        settled_ = 0;
    }

    // ratio: output/input pitch (1 = unchanged). periodSamples: current input pitch
    // period, 0 = unvoiced (treated as ratio 1, no cycle jumps).
    float tick(float x, double ratio, double periodSamples) {
        const std::int64_t n = w_++;
        buf_[n & mask_] = x;

        const bool voiced = periodSamples > 0;
        if (!voiced || !std::isfinite(ratio) || ratio <= 0) ratio = 1.0;
        ratio = std::clamp(ratio, 0.5, 2.0);
        const bool steady = !voiced || std::fabs(1200.0 * std::log2(ratio)) < 0.5;
        settled_ = steady ? std::min(settled_ + 1, resyncN_) : 0;

        // A fade in progress always runs to its end: leaving transparency, re-sync and
        // cycle jumps wait for it, so a voice that is still audible never vanishes.
        const bool fading = fadeLeft_ > 0;
        if (transparent_ && !steady && !fading) {
            transparent_ = false;
            d_ = kM;
        } else if (!transparent_ && settled_ >= resyncN_ && !fading) {
            startFade(resyncFade_);  // old voice keeps reading at d_, new one is x[n - m]
            transparent_ = true;
        }

        if (!transparent_ && voiced && !fading) {
            const double P = std::clamp(periodSamples, 16.0, maxPeriod_);
            const auto len = std::max<std::int64_t>(1, std::lround(P / 8));
            // Jump early enough that the fading-out voice never reads closer than m.
            const double lo = kM + std::max(0.0, ratio - 1.0) * static_cast<double>(len + 1);
            double d = d_;
            while (d < lo) d += P;      // repeat a cycle
            while (d > lo + P) d -= P;  // drop a cycle
            if (d != d_) {
                startFade(len);
                d_ = d;
            }
        }

        const float cur = transparent_ ? buf_[(n - kM) & mask_] : read(n, d_);
        float out = cur;
        if (fadeLeft_ > 0) {
            const double t = static_cast<double>(fadeLeft_) / static_cast<double>(fadeLen_ + 1);
            const auto g = static_cast<float>(0.5 - 0.5 * std::cos(kPi * t));  // old-voice gain 1 -> 0
            out = g * read(n, dOld_) + (1.0f - g) * cur;
            --fadeLeft_;
            dOld_ = std::max<double>(kM, dOld_ + 1.0 - ratio);
        }
        if (!transparent_) d_ += 1.0 - ratio;
        return out;
    }

private:
    static constexpr double kPi = 3.14159265358979323846;
    static constexpr double kMinHz = 70.0;
    static constexpr std::int64_t kM = 8;
    static constexpr int kTaps = 16;
    static constexpr int kPhases = 512;

    // Only called when no fade is running.
    void startFade(std::int64_t len) {
        dOld_ = transparent_ ? static_cast<double>(kM) : d_;
        fadeLen_ = len;
        fadeLeft_ = len;
    }

    // Windowed-sinc read at delay d behind sample n (needs d >= m so the taps stay <= n).
    float read(std::int64_t n, double d) const {
        d = std::clamp(d, static_cast<double>(kM), maxDelay_);
        const double whole = std::floor(d);
        const double fd = d - whole;
        // R = n - d = i + f with integer i and 0 <= f < 1.
        std::int64_t i = n - static_cast<std::int64_t>(whole);
        double f = 0;
        if (fd > 0) { --i; f = 1.0 - fd; }
        const double pos = f * kPhases;
        const int p = std::min(static_cast<int>(pos), kPhases - 1);
        const auto a = static_cast<float>(pos - p);
        const float* k0 = &kernel_[p * kTaps];
        const float* k1 = k0 + kTaps;
        float acc = 0;
        for (int t = 0; t < kTaps; ++t) {
            const float h = k0[t] + a * (k1[t] - k0[t]);
            acc += h * buf_[(i + t - (kTaps / 2 - 1)) & mask_];
        }
        return acc;
    }

    const double maxPeriod_;
    const std::int64_t resyncN_, resyncFade_;
    const double maxDelay_;
    std::vector<float> buf_, kernel_;
    std::int64_t mask_ = 0;
    std::int64_t w_ = 0;
    double d_ = kM, dOld_ = kM;  // read delays W - R of the current and fading-out voice
    bool transparent_ = true;
    std::int64_t fadeLeft_ = 0, fadeLen_ = 1;
    std::int64_t settled_ = 0;  // consecutive samples within 0.5 cent or unvoiced
};

}  // namespace ta
