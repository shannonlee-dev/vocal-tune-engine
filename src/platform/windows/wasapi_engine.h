// Native WASAPI full-duplex engine: microphone -> (processing) -> headphones.
// One event-driven MMCSS thread owns both streams. No allocation, locks, I/O or
// logging on that thread; everything it needs is created in start().
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace ta {
struct ClassicParams;
}

namespace ta::win {

enum class Mode { Exclusive, SharedLowLatency, Shared };
const char* modeName(Mode m);

struct DeviceInfo {
    std::wstring id;
    std::string name;  // UTF-8
    bool capture = false;
    bool isDefault = false;
};

std::vector<DeviceInfo> listDevices();
// Human-readable capability report queried from the device itself:
// mix format, device periods, IAudioClient3 engine periods, exclusive formats.
std::string probeDevice(const DeviceInfo& device);

struct StreamInfo {
    Mode mode = Mode::Shared;
    std::uint32_t rate = 0, channels = 0, bits = 0;
    bool isFloat = false;
    std::uint32_t periodFrames = 0;   // frames per event
    std::uint32_t bufferFrames = 0;   // endpoint buffer size
    double apiStreamLatencyMs = 0;    // IAudioClient::GetStreamLatency (driver-reported)
    std::string note;                 // fallbacks and why
};

struct EngineConfig {
    std::wstring inputId, outputId;   // empty = Windows default device
    std::wstring mirrorId;            // optional shared copy of processed output
    Mode mode = Mode::Exclusive;      // both directions unless outputMode is set
    bool separateOutputMode = false;
    Mode outputMode = Mode::Shared;   // e.g. shared so other apps (the beat) keep playing
    std::uint32_t periodFrames = 0;   // 0 = smallest the device supports
    std::uint32_t safetyFrames = 0;   // extra FIFO cushion beyond one capture period
    float gain = 0.0f;                // starts muted; caller must opt in
    bool measure = false;             // emit clicks and time their round trip
    bool tuner = false;               // run the live tuners (HardTune / ClassicTune / VocalChain, see setEngine)
};

struct LiveStats {
    std::atomic<std::uint64_t> captureFrames{0}, renderFrames{0};
    std::atomic<std::uint64_t> captureGlitches{0};   // DATA_DISCONTINUITY (overrun)
    std::atomic<std::uint64_t> renderUnderruns{0};   // output queue found empty
    std::atomic<std::uint64_t> fifoStarved{0}, fifoOverflow{0};
    std::atomic<std::uint64_t> driftDropped{0}, driftRepeated{0};
    std::atomic<std::uint64_t> waitTimeouts{0};
    std::atomic<std::uint32_t> fifoLevel{0};
    std::atomic<float> inputRms{0};
    std::atomic<float> outputRms{0};
    mutable std::atomic<float> inputPeak{0};  // peak-hold, reset by the reader
};

class Engine {
public:
    Engine();
    ~Engine();
    bool start(const EngineConfig& config, std::string& error);
    void stop();
    bool running() const { return running_.load(); }

    const StreamInfo& input() const;
    const StreamInfo& output() const;
    std::uint32_t fifoTarget() const;
    const LiveStats& stats() const;
    void setGain(float g);
    void setGate(bool on);  // noise gate on the mic before the engine (off at start)
    // Tuning on the live path: level 0 = bypass, 1 = ON, 2 = MAX (HardTune strength, the
    // mode3 chain's preset); tonic -1 = auto key.
    // Lock-free: the audio thread applies the change at its next period.
    void setTune(int level, int tonic, bool minor);
    // Out-of-key notes held on purpose pass in every engine (see HardTune::setOutOfKey).
    void setOutOfKey(bool on);
    // mode3's chain without its tuner after what is heard (0 = none, 1 = ON, 2 = MAX);
    // nothing is added while mode3 itself tunes.
    void setMix(int level);
    // Tuner engine: 0 = HardTune (VER1, default), 1 = ClassicTune, 2 = VocalChain (mode3).
    // Only the selected engine runs; a switch resets the new one (the chain keeps its
    // AutoLevel gain), holds the old one for the new one's latency, then crossfades 5 ms
    // (see EngineSwitch). Lock-free like setTune.
    void setEngine(int engine);
    void setClassic(const ClassicParams& params);  // one caller thread at a time
    std::int64_t tunerLatencyFrames() const;       // of the selected engine
    std::int64_t denoiserLatencyFrames() const;    // fixed, in front of the engine (gate on or off)
    int tunerKey() const;                     // notes in use (major tonic), -1 = chromatic
    // Latest pitch analysis of the live voice (0 Hz = unvoiced), even with tuning off.
    void pitch(float& detectedHz, float& targetHz, float& confidence) const;
    // Raw mono input for a recorder (exclusive capture locks the mic for everyone else).
    void setCaptureTap(bool on);
    std::size_t readCapture(float* out, std::size_t maxFrames);
    std::uint64_t tapDropped() const;
    // QPC seconds (time.perf_counter on Windows) of the first frame tapped since the tap was
    // switched on, as the device stamped it; 0 until it arrives.
    double tapStartTime() const;
    // Silent frames put into the tap in place of frames the device lost.
    std::uint64_t tapFilledFrames() const;
    double qpcFrequency() const;

    struct Timing { std::uint64_t count; double p50, p95, p99, max, mean; };
    Timing callbackTiming() const;            // per-wake processing time, microseconds
    std::vector<double> loopbackMs() const;   // measured round trips (measure mode)
    // Raw click emission / detection timestamps (ms, QPC clock) for offline pairing.
    std::vector<double> clickTimesMs(bool detections) const;
    // First second of mono input (after conversion) for level / format sanity checks.
    std::vector<float> inputScope() const;
    std::uint64_t startQpc() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::atomic<bool> running_{false};
};

}  // namespace ta::win
