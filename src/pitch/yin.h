// Causal YIN pitch estimator (de Cheveigné & Kawahara 2002) on a short window.
// Pure, allocation-free after construction, unit-testable on Linux.
#pragma once

#include <cmath>
#include <cstddef>
#include <vector>

namespace ta {

struct PitchEstimate {
    float periodSamples = 0;  // in the estimator's sample rate; 0 when unvoiced
    float confidence = 0;     // 1 - d'(tau): 1 = perfectly periodic
    float rms = 0;
    bool voiced = false;
};

class Yin {
public:
    // window: integration length W; minTau/maxTau: period search range (samples).
    Yin(std::size_t window, std::size_t minTau, std::size_t maxTau, float threshold = 0.15f)
        : w_(window), minTau_(minTau), maxTau_(maxTau), threshold_(threshold), d_(maxTau + 2) {}

    std::size_t span() const { return w_ + maxTau_ + 1; }  // samples needed per estimate

    // x points at span() consecutive samples, oldest first.
    PitchEstimate estimate(const float* x, float voicedConfidence, float gateRms) {
        PitchEstimate r;
        double energy = 0;
        for (std::size_t i = 0; i < w_; ++i) energy += static_cast<double>(x[maxTau_ + i]) * x[maxTau_ + i];
        r.rms = static_cast<float>(std::sqrt(energy / static_cast<double>(w_)));
        // Difference function, compared against the newest W samples.
        const float* ref = x + maxTau_ + 1;
        for (std::size_t tau = 1; tau <= maxTau_; ++tau) {
            const float* lag = ref - tau;
            float sum = 0;
            for (std::size_t i = 0; i < w_; ++i) {
                const float diff = ref[i] - lag[i];
                sum += diff * diff;
            }
            d_[tau] = sum;
        }
        // Cumulative mean normalized difference.
        d_[0] = 1;
        double running = 0;
        for (std::size_t tau = 1; tau <= maxTau_; ++tau) {
            running += d_[tau];
            d_[tau] = running > 0 ? static_cast<float>(d_[tau] * tau / running) : 1.0f;
        }
        // First dip under the threshold (suppresses octave-down errors), else global min.
        std::size_t best = 0;
        for (std::size_t tau = minTau_; tau <= maxTau_; ++tau) {
            if (d_[tau] < threshold_) {
                while (tau + 1 <= maxTau_ && d_[tau + 1] < d_[tau]) ++tau;
                best = tau;
                break;
            }
        }
        if (!best) {
            best = minTau_;
            for (std::size_t tau = minTau_; tau <= maxTau_; ++tau)
                if (d_[tau] < d_[best]) best = tau;
        }
        float tau = static_cast<float>(best);
        if (best > minTau_ && best < maxTau_) {  // parabolic interpolation
            const float a = d_[best - 1], b = d_[best], c = d_[best + 1];
            const float denom = a - 2 * b + c;
            if (std::fabs(denom) > 1e-9f) tau += 0.5f * (a - c) / denom;
        }
        r.confidence = 1.0f - std::fmin(1.0f, d_[best]);
        r.voiced = r.confidence >= voicedConfidence && r.rms >= gateRms;
        r.periodSamples = r.voiced ? tau : 0.0f;
        return r;
    }

private:
    std::size_t w_, minTau_, maxTau_;
    float threshold_;
    std::vector<float> d_;
};

}  // namespace ta
