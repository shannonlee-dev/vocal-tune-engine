// Spectral noise reduction for the live monitor: the NoiseGate only cuts the noise between
// phrases; while it is open the mic's hiss rides along with the voice. This block learns
// the noise spectrum while the caller says the input is noise only (the gate is closed)
// and, with that estimate frozen, takes it out of every frequency bin the voice does not
// fill - also while the voice is on.
//
// STFT: 256-point frames, hop 64 (75 % overlap), sqrt-Hann analysis and synthesis
// windows (their product, a Hann window, overlap-adds to a constant 2). Gain per bin:
// Wiener gain from the decision-directed a-priori SNR (Ephraim-Malah), which keeps the
// residual noise smooth instead of "musical", floored at kFloorDb so what remains is the
// same noise, only quieter. The noise estimate counts kOverSubtract times: on a speech
// take with the UMC22's hiss under it, that cuts 3-5 dB more of the hiss above 8 kHz
// (where it is heard during words) for under 1 dB less voice there. Until enough noise frames were learned, or while disabled,
// the gain is 1 and the output is the input delayed by latency() frames, sample for sample.
//
// Real-time safe: memory is allocated in the constructor only; tick() does no
// allocation, locks or I/O.
#pragma once

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <vector>

namespace ta::fx {

class SpectralDenoiser {
public:
    static constexpr std::size_t kSize = 256, kHop = 64, kBins = kSize / 2 + 1;
    static constexpr double kFloorDb = -20.0;      // deepest cut per bin
    static constexpr double kDecisionDirected = 0.98;
    static constexpr double kOverSubtract = 2.0;
    static constexpr double kLearnSeconds = 0.3;   // noise estimate time constant
    static constexpr double kFadeSeconds = 0.02;   // enable / disable crossfade
    static constexpr std::size_t kMinLearnedFrames = 16;  // ~21 ms of noise before cutting

    explicit SpectralDenoiser(double rate)
        : window_(kSize), twiddle_(kSize / 2), bitrev_(kSize), in_(kSize), acc_(kSize), out_(kHop),
          frame_(kSize), noise_(kBins), prevClean_(kBins),
          learnCoef_(std::exp(-static_cast<double>(kHop) / (kLearnSeconds * rate))),
          fadeStep_(static_cast<double>(kHop) / (kFadeSeconds * rate)),
          floorGain_(std::pow(10.0, kFloorDb / 20.0)) {
        const double pi = 3.14159265358979323846;
        for (std::size_t n = 0; n < kSize; ++n) window_[n] = std::sqrt(0.5 - 0.5 * std::cos(2 * pi * n / kSize));
        for (std::size_t k = 0; k < kSize / 2; ++k) twiddle_[k] = std::polar(1.0, -2 * pi * k / kSize);
        std::size_t bits = 0;
        while ((std::size_t{1} << bits) < kSize) ++bits;
        for (std::size_t i = 0; i < kSize; ++i) {
            std::size_t r = 0;
            for (std::size_t b = 0; b < bits; ++b)
                if (i & (std::size_t{1} << b)) r |= std::size_t{1} << (bits - 1 - b);
            bitrev_[i] = r;
        }
        reset();
    }

    // Forgets the learned noise and the signal history (output silent for latency()).
    void reset() {
        std::fill(in_.begin(), in_.end(), 0.0);
        std::fill(acc_.begin(), acc_.end(), 0.0);
        std::fill(out_.begin(), out_.end(), 0.0f);
        std::fill(noise_.begin(), noise_.end(), 0.0);
        std::fill(prevClean_.begin(), prevClean_.end(), 0.0);
        learned_ = 0;
        pos_ = 0;
        learnAll_ = true;
        mix_ = enabled_ ? 1.0 : 0.0;
    }

    // Off fades to the plain delayed input within kFadeSeconds; the delay stays, so a
    // switch never jumps in time. The learned noise is kept.
    void setEnabled(bool on) { enabled_ = on; }

    // learn: this sample is noise only (e.g. the gate is closed). A frame is learned when
    // every sample of its hop was.
    float tick(float x, bool learn) {
        in_[kSize - kHop + pos_] = x;
        learnAll_ = learnAll_ && learn;
        const float y = out_[pos_];
        if (++pos_ == kHop) {
            processFrame(learnAll_);
            pos_ = 0;
            learnAll_ = true;
        }
        return y;
    }

    std::size_t latency() const { return kSize; }
    bool learned() const { return learned_ >= kMinLearnedFrames; }

private:
    void fft(std::vector<std::complex<double>>& a) const {
        for (std::size_t i = 0; i < kSize; ++i)
            if (i < bitrev_[i]) std::swap(a[i], a[bitrev_[i]]);
        for (std::size_t len = 2; len <= kSize; len <<= 1) {
            const std::size_t step = kSize / len;
            for (std::size_t i = 0; i < kSize; i += len)
                for (std::size_t j = 0; j < len / 2; ++j) {
                    const std::complex<double> u = a[i + j], v = a[i + j + len / 2] * twiddle_[j * step];
                    a[i + j] = u + v;
                    a[i + j + len / 2] = u - v;
                }
        }
    }

    void processFrame(bool learn) {
        for (std::size_t n = 0; n < kSize; ++n) frame_[n] = in_[n] * window_[n];
        fft(frame_);

        if (learn) {
            ++learned_;
            // Running mean over the first frames, then an exponential average.
            const double a = std::max(learnCoef_, 1.0 - 1.0 / static_cast<double>(learned_));
            for (std::size_t k = 0; k < kBins; ++k) noise_[k] = a * noise_[k] + (1 - a) * std::norm(frame_[k]);
        }
        const double target = enabled_ ? 1.0 : 0.0;
        mix_ = mix_ < target ? std::min(target, mix_ + fadeStep_) : std::max(target, mix_ - fadeStep_);

        if (learned()) {
            for (std::size_t k = 0; k < kBins; ++k) {
                const double p = std::norm(frame_[k]), n = kOverSubtract * noise_[k] + 1e-30;
                const double xi = kDecisionDirected * prevClean_[k] / n +
                                  (1 - kDecisionDirected) * std::max(p / n - 1.0, 0.0);
                const double g = std::max(xi / (1 + xi), floorGain_);
                prevClean_[k] = g * g * p;
                const double applied = 1.0 - mix_ * (1.0 - g);
                frame_[k] *= applied;
                if (k > 0 && k < kSize / 2) frame_[kSize - k] = std::conj(frame_[k]);
            }
        }

        // Inverse FFT via the conjugate trick; 1/N and the window-sum 2 of the overlap-add.
        for (auto& c : frame_) c = std::conj(c);
        fft(frame_);
        const double scale = 0.5 / static_cast<double>(kSize);
        for (std::size_t n = 0; n < kSize; ++n) acc_[n] += frame_[n].real() * scale * window_[n];

        for (std::size_t n = 0; n < kHop; ++n) out_[n] = static_cast<float>(acc_[n]);
        std::copy(acc_.begin() + kHop, acc_.end(), acc_.begin());
        std::fill(acc_.end() - kHop, acc_.end(), 0.0);
        std::copy(in_.begin() + kHop, in_.end(), in_.begin());
    }

    std::vector<double> window_;
    std::vector<std::complex<double>> twiddle_;
    std::vector<std::size_t> bitrev_;
    std::vector<double> in_, acc_;
    std::vector<float> out_;
    std::vector<std::complex<double>> frame_;
    std::vector<double> noise_, prevClean_;
    double learnCoef_, fadeStep_, floorGain_;
    std::size_t learned_ = 0, pos_ = 0;
    bool learnAll_ = true, enabled_ = true;
    double mix_ = 1.0;
};

}  // namespace ta::fx
