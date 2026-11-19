// Keeps the capture->render FIFO near a small target level when the USB
// microphone and the output device run on independent clocks.
//
// Strategy (minimum added latency): read exactly what the render side needs,
// and nudge by +/- 1 frame per render period when the averaged fill level drifts
// outside a tolerance band. A single-frame skip/repeat is inaudible on voice at
// 48 kHz and adds no buffering, unlike a resampler with its own filter delay.
#pragma once

#include <cstddef>
#include <cstdint>

#include "spsc_ring.h"

namespace ta {

struct DriftStats {
    std::uint64_t dropped = 0;    // frames skipped because capture ran fast
    std::uint64_t repeated = 0;   // frames repeated because capture ran slow
    std::uint64_t starved = 0;    // render periods that found the FIFO short (glitch)
};

class DriftCompensator {
public:
    // target: desired FIFO frames; tolerance: band before correcting.
    DriftCompensator(std::size_t target, std::size_t tolerance)
        : target_(target), tolerance_(tolerance), average_(static_cast<double>(target)) {}

    std::size_t target() const { return target_; }
    double averageLevel() const { return average_; }
    const DriftStats& stats() const { return stats_; }
    bool primed() const { return primed_; }

    // Fill out[0..n) from the ring. Returns false when output had to be padded.
    bool render(SpscRing& ring, float* out, std::size_t n) {
        std::size_t level = ring.size();
        if (!primed_) {
            if (level < target_ + n) {
                for (std::size_t i = 0; i < n; ++i) out[i] = 0.0f;
                return true;  // still filling; not a glitch
            }
            // Start exactly at the target so no stale audio is kept.
            ring.discard(level - (target_ + n));
            level = target_ + n;
            primed_ = true;
            average_ = static_cast<double>(target_);
        }
        // Slow average (~500 render periods): reacts to real clock drift, ignores
        // packet-arrival jitter between the capture and render events.
        average_ += (static_cast<double>(level) - static_cast<double>(n) - average_) * 0.002;

        std::size_t want = n;
        int correction = 0;
        if (average_ > static_cast<double>(target_ + tolerance_) && level > n + 1) {
            want = n + 1;  // consume one extra frame -> drop
            correction = 1;
        } else if (average_ + static_cast<double>(tolerance_) < static_cast<double>(target_) && n > 1) {
            want = n - 1;  // consume one fewer -> repeat
            correction = -1;
        }

        std::size_t got;
        if (correction == 1) {
            got = ring.pop(out, n);
            if (got == n) {
                // Replace the last frame with the average of it and the dropped one.
                float extra = 0.0f;
                if (ring.pop(&extra, 1) == 1) {
                    out[n - 1] = 0.5f * (out[n - 1] + extra);
                    ++stats_.dropped;
                }
            }
        } else if (correction == -1) {
            got = ring.pop(out, want);
            if (got == want) {
                out[n - 1] = out[n - 2];
                ++stats_.repeated;
                got = n;
            }
        } else {
            got = ring.pop(out, n);
        }

        if (got < n) {
            for (std::size_t i = got; i < n; ++i) out[i] = 0.0f;
            ++stats_.starved;
            primed_ = false;  // rebuild the cushion instead of glitching repeatedly
            return false;
        }
        return true;
    }

private:
    std::size_t target_;
    std::size_t tolerance_;
    double average_;
    bool primed_ = false;
    DriftStats stats_;
};

}  // namespace ta
