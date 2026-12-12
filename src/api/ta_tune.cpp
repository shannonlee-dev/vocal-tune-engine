#include "api/ta_tune.h"

#include <algorithm>
#include <cmath>
#include <new>

#include "dsp/classic_tune.h"
#include "dsp/hard_tune.h"
#include "dsp/vocal_chain.h"

struct ta_tuner {
    ta_tuner(double rate, bool lowLatency) : tune(rate, lowLatency), classic(rate), chain(rate), mix(rate, false), gate(rate) {}
    ta::HardTune tune;       // engine 0 (VER1)
    ta::ClassicTune classic;  // engine 1
    ta::VocalChain chain;     // engine 2 (mode3), level 1 = ON by default
    ta::VocalChain mix;       // mode3's chain without its tuner, after engines 0/1 (version 11)
    int mixLevel = 0;         // 0 = no mix
    ta::fx::NoiseGate gate;   // in front of every engine (version 8), off by default
    bool gateOn = false;
    int engine = 0;
    float in[1024];
    float out[1024];
    float gated[1024];

    void process(const float* x, float* y, std::size_t n) {
        if (gateOn) {
            // Chunk through the gate buffer; engines are block-size invariant.
            while (n > 0) {
                const std::size_t m = std::min<std::size_t>(n, 1024);
                for (std::size_t i = 0; i < m; ++i) gated[i] = gate.tick(x[i]);
                runEngine(gated, y, m);
                x += m;
                y += m;
                n -= m;
            }
            return;
        }
        runEngine(x, y, n);
    }
    void runEngine(const float* x, float* y, std::size_t n) {
        if (engine == 2) chain.process(x, y, n);
        else if (engine == 1) classic.process(x, y, n);
        else tune.process(x, y, n);
        if (mixing()) mix.process(y, y, n);
    }
    // A tuning mode3 chain already is the mix.
    bool mixing() const { return mixLevel > 0 && !(engine == 2 && chain.level() > 0); }
    const ta::TuneState& state() const {
        return engine == 2 ? chain.state() : engine == 1 ? classic.state() : tune.state();
    }
    std::int64_t latency() const {
        return (engine == 2 ? chain.latency() : engine == 1 ? classic.latency() : tune.latency()) +
               (mixing() ? mix.latency() : 0);
    }
    int keyTonic() const { return engine == 2 ? chain.keyTonic() : engine == 1 ? classic.keyTonic() : tune.keyTonic(); }
};

namespace {
ta::ClassicParams toClassic(const ta_classic_params& p) {
    ta::ClassicParams c;
    c.retuneMs = p.retune_ms;
    c.humanize = p.humanize;
    c.flex = p.flex;
    c.hysteresisCents = p.hysteresis_cents;
    c.eps = p.eps;
    c.ignoreVibrato = p.ignore_vibrato != 0;
    return c;
}
}  // namespace

extern "C" {

int ta_version(void) { return 13; }

ta_tuner* ta_create(double sample_rate) {
    if (!(sample_rate >= 8000 && sample_rate <= 192000)) return nullptr;
    return new (std::nothrow) ta_tuner(sample_rate, true);
}

ta_tuner* ta_create_ex(double sample_rate, int32_t low_latency) {
    if (!(sample_rate >= 8000 && sample_rate <= 192000)) return nullptr;
    return new (std::nothrow) ta_tuner(sample_rate, low_latency != 0);
}

void ta_destroy(ta_tuner* t) { delete t; }
void ta_reset(ta_tuner* t) {
    if (!t) return;
    t->tune.reset();
    t->classic.reset();
    t->chain.reset();
    t->mix.reset();
    t->gate.reset();
}
int64_t ta_latency(const ta_tuner* t) { return t ? t->latency() : 0; }
void ta_set_strength(ta_tuner* t, float strength) { if (t) t->tune.setStrength(strength); }
void ta_set_out_of_key(ta_tuner* t, int32_t on) {
    if (!t) return;
    t->tune.setOutOfKey(on != 0);
    t->classic.setOutOfKey(on != 0);
    t->chain.setOutOfKey(on != 0);
}

void ta_set_key(ta_tuner* t, int32_t tonic, int32_t minor) {
    if (!t) return;
    t->tune.setKey(tonic, minor != 0);
    t->classic.setKey(tonic, minor != 0);
    t->chain.setKey(tonic, minor != 0);
}
int32_t ta_key(const ta_tuner* t) { return t ? t->keyTonic() : -1; }

void ta_set_engine(ta_tuner* t, int32_t engine) {
    if (!t || engine < 0 || engine > 2 || engine == t->engine) return;
    t->engine = engine;
    t->gate.reset();
    if (engine == 2) t->chain.reset();
    else if (engine == 1) t->classic.reset();
    else t->tune.reset();
}

void ta_set_level(ta_tuner* t, int32_t level) {
    if (t && level >= 0 && level <= 2) t->chain.setLevel(level);
}

void ta_set_level_hint(ta_tuner* t, float voiced_rms_dbfs) {
    if (!t) return;
    t->chain.setLevelHint(voiced_rms_dbfs);
    t->mix.setLevelHint(voiced_rms_dbfs);
}

void ta_set_mix(ta_tuner* t, int32_t level) {
    if (!t || level < 0 || level > 2) return;
    t->mixLevel = level;
    if (level) t->mix.setLevel(level);
}

void ta_set_gate(ta_tuner* t, int32_t on) {
    if (t) t->gateOn = on != 0;
}

void ta_set_gate_floor_hint(ta_tuner* t, float floor_dbfs) {
    if (t) t->gate.setFloorHint(floor_dbfs);
}

void ta_set_classic(ta_tuner* t, const ta_classic_params* p) {
    if (t && p) t->classic.setParams(toClassic(*p));
}

void ta_process_f32(ta_tuner* t, const float* in, float* out, int32_t frames) {
    if (t && frames > 0) t->process(in, out, static_cast<std::size_t>(frames));
}

void ta_process_i16(ta_tuner* t, const int16_t* in, int16_t* out, int32_t frames) {
    if (!t) return;
    while (frames > 0) {
        const int32_t n = std::min<int32_t>(frames, 1024);
        for (int32_t i = 0; i < n; ++i) t->in[i] = in[i] * (1.0f / 32768.0f);
        t->process(t->in, t->out, static_cast<std::size_t>(n));
        for (int32_t i = 0; i < n; ++i) {
            const float y = std::clamp(t->out[i] * 32768.0f, -32768.0f, 32767.0f);
            out[i] = static_cast<int16_t>(std::lrint(y));
        }
        in += n;
        out += n;
        frames -= n;
    }
}

void ta_state(const ta_tuner* t, float* detected_hz, float* target_hz, float* confidence) {
    if (!t) return;
    const auto& s = t->state();
    if (detected_hz) *detected_hz = s.detectedHz;
    if (target_hz) *target_hz = s.targetHz;
    if (confidence) *confidence = s.confidence;
}

}  // extern "C"

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <objbase.h>

#include <cstring>
#include <memory>
#include <mutex>
#include <string>

#include "platform/windows/process_loopback.h"
#include "platform/windows/wasapi_engine.h"

namespace {
std::mutex g_lock;  // control calls only; never taken by the audio thread
std::unique_ptr<ta::win::Engine> g_engine;
float g_tap[4096];
std::mutex g_loopLock;  // the backing-track capture has its own lock: reads never wait on the monitor
std::unique_ptr<ta::win::ProcessLoopback> g_loopback;

std::wstring findDevice(const char* name, bool capture) {
    if (!name || !*name) return {};
    for (const auto& d : ta::win::listDevices())
        if (d.capture == capture && d.name == name) return d.id;
    return L"?";
}

void copyError(const std::string& text, char* error, int32_t size) {
    if (!error || size <= 0) return;
    const std::size_t n = std::min<std::size_t>(text.size(), static_cast<std::size_t>(size - 1));
    std::memcpy(error, text.data(), n);
    error[n] = 0;
}
}  // namespace

extern "C" {

int32_t ta_monitor_start(const char* input_name, const char* output_name, int32_t exclusive_input, char* error,
                         int32_t error_size) {
    return ta_monitor_start_dual(input_name, output_name, nullptr, exclusive_input, error, error_size);
}

int32_t ta_monitor_start_dual(const char* input_name, const char* output_name, const char* mirror_name,
                              int32_t exclusive_input, char* error, int32_t error_size) {
    std::lock_guard<std::mutex> lock(g_lock);
    if (g_engine) g_engine.reset();
    CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    ta::win::EngineConfig cfg;
    cfg.inputId = findDevice(input_name, true);
    cfg.outputId = findDevice(output_name, false);
    if (cfg.inputId == L"?" || cfg.outputId == L"?") {
        copyError(cfg.inputId == L"?" ? "input device not found by name" : "output device not found by name", error, error_size);
        return 0;
    }
    if (mirror_name) {
        cfg.mirrorId = findDevice(mirror_name, false);
        if (cfg.mirrorId.empty() || cfg.mirrorId == L"?" || cfg.mirrorId == cfg.outputId) {
            copyError("second output missing or identical to first output", error, error_size);
            return 0;
        }
    }
    cfg.mode = exclusive_input ? ta::win::Mode::Exclusive : ta::win::Mode::Shared;
    cfg.separateOutputMode = true;
    cfg.outputMode = ta::win::Mode::Shared;
    cfg.gain = mirror_name ? 0.0f : 1.0f;  // configure tuning before unmuting both outputs
    cfg.tuner = true;
    auto engine = std::make_unique<ta::win::Engine>();
    std::string message;
    if (!engine->start(cfg, message)) {
        copyError(message, error, error_size);
        return 0;
    }
    g_engine = std::move(engine);
    return 1;
}

void ta_monitor_stop(void) {
    std::lock_guard<std::mutex> lock(g_lock);
    g_engine.reset();
}

int32_t ta_monitor_running(void) {
    std::lock_guard<std::mutex> lock(g_lock);
    return g_engine && g_engine->running() ? 1 : 0;
}

void ta_monitor_set_gain(float gain) {
    std::lock_guard<std::mutex> lock(g_lock);
    if (g_engine) g_engine->setGain(gain);
}

void ta_monitor_set_tune(int32_t level, int32_t tonic, int32_t minor) {
    std::lock_guard<std::mutex> lock(g_lock);
    if (g_engine) g_engine->setTune(level, tonic, minor != 0);
}

void ta_monitor_set_out_of_key(int32_t on) {
    std::lock_guard<std::mutex> lock(g_lock);
    if (g_engine) g_engine->setOutOfKey(on != 0);
}

void ta_monitor_set_mix(int32_t level) {
    std::lock_guard<std::mutex> lock(g_lock);
    if (g_engine && level >= 0 && level <= 2) g_engine->setMix(level);
}

void ta_monitor_set_engine(int32_t engine) {
    std::lock_guard<std::mutex> lock(g_lock);
    if (g_engine && engine >= 0 && engine <= 2) g_engine->setEngine(engine);
}

void ta_monitor_set_gate(int32_t on) {
    std::lock_guard<std::mutex> lock(g_lock);
    if (g_engine) g_engine->setGate(on != 0);
}

void ta_monitor_set_classic(const ta_classic_params* p) {
    std::lock_guard<std::mutex> lock(g_lock);
    if (g_engine && p) g_engine->setClassic(toClassic(*p));
}

int32_t ta_monitor_key(void) {
    std::lock_guard<std::mutex> lock(g_lock);
    return g_engine ? g_engine->tunerKey() : -1;
}

void ta_monitor_pitch(float* detected_hz, float* target_hz, float* confidence) {
    std::lock_guard<std::mutex> lock(g_lock);
    float d = 0, t = 0, c = 0;
    if (g_engine) g_engine->pitch(d, t, c);
    if (detected_hz) *detected_hz = d;
    if (target_hz) *target_hz = t;
    if (confidence) *confidence = c;
}

float ta_monitor_input_rms(void) {
    std::lock_guard<std::mutex> lock(g_lock);
    return g_engine ? g_engine->stats().inputRms.load(std::memory_order_relaxed) : 0.f;
}

float ta_monitor_output_rms(void) {
    std::lock_guard<std::mutex> lock(g_lock);
    return g_engine ? g_engine->stats().outputRms.load(std::memory_order_relaxed) : 0.f;
}

float ta_monitor_peak(void) {
    std::lock_guard<std::mutex> lock(g_lock);
    return g_engine ? g_engine->stats().inputPeak.exchange(0.0f) : 0.0f;
}

void ta_monitor_get_info(ta_monitor_info* info) {
    if (!info) return;
    std::lock_guard<std::mutex> lock(g_lock);
    *info = {};
    if (!g_engine) return;
    const auto& in = g_engine->input();
    const auto& out = g_engine->output();
    const auto& st = g_engine->stats();
    info->input_exclusive = in.mode == ta::win::Mode::Exclusive;
    info->output_exclusive = out.mode == ta::win::Mode::Exclusive;
    info->input_period_frames = static_cast<int32_t>(in.periodFrames);
    info->output_period_frames = static_cast<int32_t>(out.periodFrames);
    info->fifo_frames = static_cast<int32_t>(g_engine->fifoTarget());
    info->tuner_latency_frames = static_cast<int32_t>(g_engine->tunerLatencyFrames());
    info->sample_rate = static_cast<int32_t>(in.rate);
    const double rate = in.rate ? in.rate : 48000.0;
    info->estimate_ms =
        1000.0 * (in.periodFrames + g_engine->fifoTarget() + out.periodFrames + g_engine->denoiserLatencyFrames()) / rate;
    info->underruns = st.renderUnderruns.load();
    info->input_glitches = st.captureGlitches.load();
    info->fifo_starved = st.fifoStarved.load();
    info->wait_timeouts = st.waitTimeouts.load();
    info->tap_dropped = g_engine->tapDropped();
}

void ta_monitor_tap(int32_t on) {
    std::lock_guard<std::mutex> lock(g_lock);
    if (g_engine) g_engine->setCaptureTap(on != 0);
}

double ta_monitor_tap_start_time(void) {
    std::lock_guard<std::mutex> lock(g_lock);
    return g_engine ? g_engine->tapStartTime() : 0.0;
}

uint64_t ta_monitor_tap_filled(void) {
    std::lock_guard<std::mutex> lock(g_lock);
    return g_engine ? g_engine->tapFilledFrames() : 0;
}

int32_t ta_monitor_read(int16_t* out, int32_t max_frames) {
    std::lock_guard<std::mutex> lock(g_lock);
    if (!g_engine || !out || max_frames <= 0) return 0;
    int32_t total = 0;
    while (total < max_frames) {
        const std::size_t want = std::min<std::size_t>(sizeof g_tap / sizeof g_tap[0], static_cast<std::size_t>(max_frames - total));
        const std::size_t got = g_engine->readCapture(g_tap, want);
        for (std::size_t i = 0; i < got; ++i) {
            const float y = std::clamp(g_tap[i] * 32768.0f, -32768.0f, 32767.0f);
            out[total + static_cast<int32_t>(i)] = static_cast<int16_t>(std::lrint(y));
        }
        total += static_cast<int32_t>(got);
        if (got < want) break;
    }
    return total;
}

static int32_t startLoopback(uint32_t pid, char* error, int32_t error_size) {
    std::lock_guard<std::mutex> lock(g_loopLock);
    if (!g_loopback) g_loopback = std::make_unique<ta::win::ProcessLoopback>();
    std::string message;
    if (!g_loopback->start(message, pid)) {
        copyError(message, error, error_size);
        return 0;
    }
    return 1;
}

int32_t ta_loopback_start(char* error, int32_t error_size) {
    return startLoopback(0, error, error_size);
}

int32_t ta_loopback_start_process(uint32_t pid, char* error, int32_t error_size) {
    if (!pid) {
        copyError("missing process id", error, error_size);
        return 0;
    }
    return startLoopback(pid, error, error_size);
}

void ta_loopback_stop(void) {
    std::lock_guard<std::mutex> lock(g_loopLock);
    if (g_loopback) g_loopback->stop();
}

int32_t ta_loopback_running(void) {
    std::lock_guard<std::mutex> lock(g_loopLock);
    return g_loopback && g_loopback->running() ? 1 : 0;
}

double ta_loopback_start_time(void) {
    std::lock_guard<std::mutex> lock(g_loopLock);
    return g_loopback ? g_loopback->startTime() : 0.0;
}

int32_t ta_loopback_read(int16_t* out, int32_t max_frames) {
    std::lock_guard<std::mutex> lock(g_loopLock);
    if (!g_loopback || !out || max_frames <= 0) return 0;
    return static_cast<int32_t>(g_loopback->read(out, static_cast<std::size_t>(max_frames)));
}

uint64_t ta_loopback_dropped(void) {
    std::lock_guard<std::mutex> lock(g_loopLock);
    return g_loopback ? g_loopback->dropped() : 0;
}

}  // extern "C"
#endif
