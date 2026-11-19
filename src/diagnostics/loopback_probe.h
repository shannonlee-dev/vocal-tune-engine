// Acoustic / physical loopback latency probe.
//
// The render side emits a short click train; the capture side looks for its
// onset. Both sides stamp the event with the same QueryPerformanceCounter clock
// (render: when the click's first frame was handed to the output buffer;
// capture: when the packet containing the onset was read by the app). The
// difference is a REAL end-to-end measurement of output path + air + input path,
// which is exactly the path live monitoring adds. It is never derived from API
// buffer sizes.
//
// Pure DSP: no OS calls, unit-testable on Linux.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace ta {

class ClickGenerator {
public:
    // Emits one click every `intervalFrames` frames (first after `intervalFrames/2`).
    explicit ClickGenerator(std::size_t intervalFrames, float amplitude = 0.5f)
        : interval_(intervalFrames), amplitude_(amplitude), countdown_(intervalFrames / 2) {}

    // Fill mono out[0..n). Returns the offset of a click start inside this block, or -1.
    long fill(float* out, std::size_t n) {
        long clickAt = -1;
        for (std::size_t i = 0; i < n; ++i) {
            if (countdown_ == 0) {
                phase_ = 0;
                // Irregular spacing (0.7x..1.5x): a delay longer than one interval can then
                // not masquerade as a short one by pairing with the previous click.
                seed_ = seed_ * 1664525u + 1013904223u;
                countdown_ = interval_ * 7 / 10 + (seed_ >> 8) % (interval_ * 8 / 10 + 1);
                if (clickAt < 0) clickAt = static_cast<long>(i);
            }
            --countdown_;
            if (phase_ < kClickFrames) {
                // 48 frames (1 ms @48k): a 3 kHz burst with an instant attack (first
                // frame at full scale) and exponential decay, so the onset is unambiguous.
                const double t = static_cast<double>(phase_);
                const double w = std::exp(-t / 10.0);
                out[i] = static_cast<float>(amplitude_ * w * std::cos(2.0 * 3.14159265358979 * t / 16.0));
                ++phase_;
            } else {
                out[i] = 0.0f;
            }
        }
        return clickAt;
    }

    static constexpr std::size_t kClickFrames = 48;

private:
    std::size_t interval_;
    float amplitude_;
    std::size_t countdown_;
    std::size_t phase_ = kClickFrames;
    std::uint32_t seed_ = 12345u;
};

class OnsetDetector {
public:
    // threshold: onset when |x| exceeds max(absolute floor, ratio * noise floor).
    // holdoffFrames: ignore further onsets for this long after one fires.
    OnsetDetector(std::size_t holdoffFrames, float ratio = 8.0f, float floor = 0.02f)
        : holdoff_(holdoffFrames), ratio_(ratio), floor_(floor) {}

    // Returns the offset of the first onset in in[0..n), or -1.
    long feed(const float* in, std::size_t n) {
        long found = -1;
        for (std::size_t i = 0; i < n; ++i) {
            const float a = std::fabs(in[i]);
            if (hold_ > 0) {
                --hold_;
                continue;
            }
            const float threshold = std::fmax(floor_, ratio_ * noise_);
            if (a > threshold && found < 0) {
                found = static_cast<long>(i);
                hold_ = holdoff_;
                continue;
            }
            noise_ += (a - noise_) * 0.001f;  // slow noise-floor tracker
        }
        return found;
    }

    float noiseFloor() const { return noise_; }

private:
    std::size_t holdoff_;
    float ratio_;
    float floor_;
    float noise_ = 0.001f;
    std::size_t hold_ = 0;
};

}  // namespace ta
