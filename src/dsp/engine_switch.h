// Live tuner selection (VER1 HardTune / Classic) with a click-free switch.
//
// Only the selected engine runs. select() resets the incoming engine; while a level is
// on, the outgoing engine keeps running at full weight for the incoming engine's
// latency() and is then crossfaded into it over 5 ms. With tuning off the output is not
// heard, so a switch needs no fade.
//
// Real-time safe: the fade buffer is allocated in the constructor; reset() only clears.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "dsp/classic_tune.h"
#include "dsp/hard_tune.h"

namespace ta {

class EngineSwitch {
public:
    EngineSwitch(HardTune& hard, ClassicTune& classic, double rate, std::size_t maxFrames)
        : hard_(hard),
          classic_(classic),
          fadeLen_(std::max<std::int64_t>(1, std::lround(rate * 0.005))),
          pos_(fadeLen_),
          fade_(std::max<std::size_t>(1, maxFrames), 0.0f) {}

    int engine() const { return engine_; }

    // 0 = HardTune, 1 = ClassicTune; other values and the current engine are ignored.
    void select(int engine) {
        if ((engine != 0 && engine != 1) || engine == engine_) return;
        if (engine == 1) classic_.reset();
        else hard_.reset();
        from_ = engine_;
        engine_ = engine;
        // A reset tuner outputs silence for its latency (HardTune live: 144 frames), so
        // the outgoing engine stays at full weight until the incoming one has signal.
        pos_ = -latency();
    }

    // audible: the output replaces the voice (a tune level is on). in and out may alias.
    void process(const float* in, float* out, std::size_t frames, bool audible) {
        while (frames > 0) {
            const std::size_t n = std::min(frames, fade_.size());
            if (pos_ < fadeLen_ && audible) {
                run(from_, in, fade_.data(), n);
                run(engine_, in, out, n);
                for (std::size_t i = 0; i < n && pos_ < fadeLen_; ++i, ++pos_) {
                    if (pos_ < 0) {
                        out[i] = fade_[i];
                    } else {
                        const float w = static_cast<float>(pos_ + 1) / static_cast<float>(fadeLen_);
                        out[i] = fade_[i] + w * (out[i] - fade_[i]);
                    }
                }
            } else {
                pos_ = fadeLen_;
                run(engine_, in, out, n);
            }
            in += n;
            out += n;
            frames -= n;
        }
    }

    std::int64_t latency() const { return engine_ == 1 ? classic_.latency() : hard_.latency(); }
    int keyTonic() const { return engine_ == 1 ? classic_.keyTonic() : hard_.keyTonic(); }
    const TuneState& state() const { return engine_ == 1 ? classic_.state() : hard_.state(); }

private:
    void run(int engine, const float* x, float* y, std::size_t n) {
        if (engine == 1) classic_.process(x, y, n);
        else hard_.process(x, y, n);
    }

    HardTune& hard_;
    ClassicTune& classic_;
    int engine_ = 0, from_ = 0;
    std::int64_t fadeLen_, pos_;
    std::vector<float> fade_;
};

}  // namespace ta
