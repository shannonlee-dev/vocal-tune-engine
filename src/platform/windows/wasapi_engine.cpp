#include "wasapi_engine.h"

#define NOMINMAX
#include <windows.h>
#include <audioclient.h>
#include <avrt.h>
#include <objbase.h>
#include <propidl.h>
#include <initguid.h>  // defines PKEY_Device_FriendlyName in this TU
#include <propkeydef.h>
#include <functiondiscoverykeys_devpkey.h>
#include <ks.h>
#include <ksmedia.h>
#include <mmdeviceapi.h>
#include <wrl/client.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <sstream>

#include "diagnostics/loopback_probe.h"
#include "diagnostics/timing_stats.h"
#include "dsp/classic_tune.h"
#include "dsp/denoiser.h"
#include "dsp/drift_compensator.h"
#include "dsp/engine_switch.h"
#include "dsp/hard_tune.h"
#include "dsp/vocal_chain.h"
#include "dsp/spsc_ring.h"
#include "dsp/output_rms.h"

using Microsoft::WRL::ComPtr;

namespace ta::win {

namespace {

constexpr std::uint32_t kRate = 48000;
constexpr std::size_t kMaxFrames = 16384;   // largest packet/period we ever handle
constexpr UINT32 kSliceFrames = 64;          // render DSP slice (1.3 ms at 48 kHz) between mic drains
constexpr std::size_t kMaxProbes = 4096;

std::string utf8(const wchar_t* w) {
    if (!w) return {};
    int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    std::string s(static_cast<std::size_t>(n > 0 ? n - 1 : 0), '\0');
    if (n > 1) WideCharToMultiByte(CP_UTF8, 0, w, -1, s.data(), n, nullptr, nullptr);
    return s;
}

std::string hr(HRESULT h) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "0x%08lX", static_cast<unsigned long>(h));
    switch (h) {
        case AUDCLNT_E_DEVICE_IN_USE: return std::string(buf) + " (device in use by another exclusive app)";
        case AUDCLNT_E_UNSUPPORTED_FORMAT: return std::string(buf) + " (unsupported format)";
        case AUDCLNT_E_EXCLUSIVE_MODE_NOT_ALLOWED: return std::string(buf) + " (exclusive mode disabled in Windows sound settings)";
        case AUDCLNT_E_BUFFER_SIZE_ERROR: return std::string(buf) + " (buffer size not supported)";
        case AUDCLNT_E_ENGINE_PERIODICITY_LOCKED: return std::string(buf) + " (engine period locked by another app)";
        default: return buf;
    }
}

enum class Sample { F32, I16, I24, I32 };

struct Format {
    WAVEFORMATEXTENSIBLE wfx{};
    Sample sample = Sample::F32;
    std::uint32_t channels() const { return wfx.Format.nChannels; }
    std::uint32_t rate() const { return wfx.Format.nSamplesPerSec; }
};

Format makeFormat(std::uint32_t channels, Sample s) {
    Format f;
    f.sample = s;
    auto& w = f.wfx;
    const WORD container = s == Sample::I16 ? 16 : s == Sample::I24 ? 24 : 32;
    w.Format.wFormatTag = WAVE_FORMAT_EXTENSIBLE;
    w.Format.nChannels = static_cast<WORD>(channels);
    w.Format.nSamplesPerSec = kRate;
    w.Format.wBitsPerSample = container;
    w.Format.nBlockAlign = static_cast<WORD>(channels * container / 8);
    w.Format.nAvgBytesPerSec = kRate * w.Format.nBlockAlign;
    w.Format.cbSize = sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX);
    w.Samples.wValidBitsPerSample = s == Sample::I32 ? 24 : container;  // 24-in-32 is the common USB layout
    w.dwChannelMask = channels == 1 ? SPEAKER_FRONT_CENTER : (SPEAKER_FRONT_LEFT | SPEAKER_FRONT_RIGHT);
    w.SubFormat = s == Sample::F32 ? KSDATAFORMAT_SUBTYPE_IEEE_FLOAT : KSDATAFORMAT_SUBTYPE_PCM;
    return f;
}

bool describe(const WAVEFORMATEX* w, Format& out) {
    std::memset(&out.wfx, 0, sizeof out.wfx);
    std::memcpy(&out.wfx, w, w->wFormatTag == WAVE_FORMAT_EXTENSIBLE ? sizeof(WAVEFORMATEXTENSIBLE) : sizeof(WAVEFORMATEX));
    bool isFloat = w->wFormatTag == WAVE_FORMAT_IEEE_FLOAT;
    if (w->wFormatTag == WAVE_FORMAT_EXTENSIBLE) {
        isFloat = reinterpret_cast<const WAVEFORMATEXTENSIBLE*>(w)->SubFormat == KSDATAFORMAT_SUBTYPE_IEEE_FLOAT;
    }
    if (isFloat && w->wBitsPerSample == 32) { out.sample = Sample::F32; return true; }
    if (!isFloat && w->wBitsPerSample == 16) { out.sample = Sample::I16; return true; }
    if (!isFloat && w->wBitsPerSample == 24) { out.sample = Sample::I24; return true; }
    if (!isFloat && w->wBitsPerSample == 32) { out.sample = Sample::I32; return true; }
    return false;
}

const char* sampleName(Sample s) {
    switch (s) {
        case Sample::F32: return "float32";
        case Sample::I16: return "int16";
        case Sample::I24: return "int24";
        default: return "int32";
    }
}

// Interleaved device frames -> mono float (channel average).
void toMono(const BYTE* src, std::uint32_t frames, const Format& f, float* dst) {
    const std::uint32_t ch = f.channels();
    const float scale = 1.0f / static_cast<float>(ch);
    for (std::uint32_t i = 0; i < frames; ++i) {
        float sum = 0;
        for (std::uint32_t c = 0; c < ch; ++c) {
            const std::size_t k = static_cast<std::size_t>(i) * ch + c;
            switch (f.sample) {
                case Sample::F32: sum += reinterpret_cast<const float*>(src)[k]; break;
                case Sample::I16: sum += reinterpret_cast<const std::int16_t*>(src)[k] * (1.0f / 32768.0f); break;
                case Sample::I32: sum += static_cast<float>(reinterpret_cast<const std::int32_t*>(src)[k]) * (1.0f / 2147483648.0f); break;
                case Sample::I24: {
                    const BYTE* p = src + k * 3;
                    std::int32_t v = (p[0] << 8) | (p[1] << 16) | (p[2] << 24);
                    sum += static_cast<float>(v) * (1.0f / 2147483648.0f);
                    break;
                }
            }
        }
        dst[i] = sum * scale;
    }
}

// Mono float -> every channel of the device format, clamped.
void fromMono(const float* src, std::uint32_t frames, const Format& f, BYTE* dst) {
    const std::uint32_t ch = f.channels();
    for (std::uint32_t i = 0; i < frames; ++i) {
        const float x = std::clamp(src[i], -1.0f, 1.0f);
        for (std::uint32_t c = 0; c < ch; ++c) {
            const std::size_t k = static_cast<std::size_t>(i) * ch + c;
            switch (f.sample) {
                case Sample::F32: reinterpret_cast<float*>(dst)[k] = x; break;
                case Sample::I16: reinterpret_cast<std::int16_t*>(dst)[k] = static_cast<std::int16_t>(std::lrint(x * 32767.0f)); break;
                case Sample::I32: reinterpret_cast<std::int32_t*>(dst)[k] = static_cast<std::int32_t>(std::lrint(static_cast<double>(x) * 2147483392.0)); break;
                case Sample::I24: {
                    const std::int32_t v = static_cast<std::int32_t>(std::lrint(x * 8388607.0f));
                    BYTE* p = dst + k * 3;
                    p[0] = static_cast<BYTE>(v & 0xFF);
                    p[1] = static_cast<BYTE>((v >> 8) & 0xFF);
                    p[2] = static_cast<BYTE>((v >> 16) & 0xFF);
                    break;
                }
            }
        }
    }
}

REFERENCE_TIME framesToHns(std::uint32_t frames, std::uint32_t rate) {
    return static_cast<REFERENCE_TIME>(std::ceil(10000000.0 * frames / rate));
}

std::uint32_t hnsToFrames(REFERENCE_TIME t, std::uint32_t rate) {
    return static_cast<std::uint32_t>(std::llround(static_cast<double>(t) * rate / 10000000.0));
}

ComPtr<IMMDeviceEnumerator> enumerator() {
    ComPtr<IMMDeviceEnumerator> e;
    CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL, IID_PPV_ARGS(&e));
    return e;
}

ComPtr<IMMDevice> openDevice(const std::wstring& id, bool capture) {
    auto e = enumerator();
    ComPtr<IMMDevice> d;
    if (!e) return d;
    if (id.empty()) e->GetDefaultAudioEndpoint(capture ? eCapture : eRender, eConsole, &d);
    else e->GetDevice(id.c_str(), &d);
    return d;
}

struct Stream {
    ComPtr<IAudioClient> client;
    ComPtr<IAudioCaptureClient> capture;
    ComPtr<IAudioRenderClient> render;
    ComPtr<IAudioClock> clock;
    HANDLE event = nullptr;
    Format format;
    StreamInfo info;
};

std::vector<Format> exclusiveCandidates(bool capture) {
    std::vector<Format> out;
    const std::uint32_t chans[2] = {capture ? 1u : 2u, capture ? 2u : 1u};
    for (std::uint32_t ch : chans)
        for (Sample s : {Sample::F32, Sample::I32, Sample::I24, Sample::I16}) out.push_back(makeFormat(ch, s));
    return out;
}

bool openExclusive(IMMDevice* dev, bool capture, std::uint32_t wantFrames, Stream& s, std::string& why) {
    ComPtr<IAudioClient> c;
    HRESULT h = dev->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, &c);
    if (FAILED(h)) { why = "activate " + hr(h); return false; }
    REFERENCE_TIME def = 0, minimum = 0;
    c->GetDevicePeriod(&def, &minimum);
    const Format* chosen = nullptr;
    auto candidates = exclusiveCandidates(capture);
    for (auto& f : candidates) {
        if (c->IsFormatSupported(AUDCLNT_SHAREMODE_EXCLUSIVE, &f.wfx.Format, nullptr) == S_OK) { chosen = &f; break; }
    }
    if (!chosen) { why = "no 48 kHz exclusive format accepted"; return false; }
    REFERENCE_TIME period = std::max(minimum, wantFrames ? framesToHns(wantFrames, kRate) : minimum);
    h = c->Initialize(AUDCLNT_SHAREMODE_EXCLUSIVE, AUDCLNT_STREAMFLAGS_EVENTCALLBACK, period, period, &chosen->wfx.Format, nullptr);
    if (h == AUDCLNT_E_BUFFER_SIZE_NOT_ALIGNED) {
        UINT32 aligned = 0;
        c->GetBufferSize(&aligned);
        period = framesToHns(aligned, kRate);
        c.Reset();
        dev->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, &c);
        h = c->Initialize(AUDCLNT_SHAREMODE_EXCLUSIVE, AUDCLNT_STREAMFLAGS_EVENTCALLBACK, period, period, &chosen->wfx.Format, nullptr);
    }
    if (FAILED(h)) { why = "exclusive initialize " + hr(h); return false; }
    s.client = c;
    s.format = *chosen;
    UINT32 buffer = 0;
    c->GetBufferSize(&buffer);
    s.info.mode = Mode::Exclusive;
    s.info.bufferFrames = buffer;
    s.info.periodFrames = buffer;  // event-driven exclusive: one period per buffer
    std::ostringstream note;
    note << "device period default " << def / 10000.0 << " ms, min " << minimum / 10000.0 << " ms";
    s.info.note = note.str();
    return true;
}

bool openSharedLowLatency(IMMDevice* dev, std::uint32_t wantFrames, Stream& s, std::string& why) {
    ComPtr<IAudioClient3> c;
    HRESULT h = dev->Activate(__uuidof(IAudioClient3), CLSCTX_ALL, nullptr, &c);
    if (FAILED(h)) { why = "IAudioClient3 unavailable " + hr(h); return false; }
    WAVEFORMATEX* mix = nullptr;
    if (FAILED(c->GetMixFormat(&mix)) || !mix) { why = "no mix format"; return false; }
    Format f;
    const bool known = describe(mix, f);
    UINT32 def = 0, fund = 0, mn = 0, mx = 0;
    h = c->GetSharedModeEnginePeriod(mix, &def, &fund, &mn, &mx);
    if (!known || mix->nSamplesPerSec != kRate || FAILED(h)) {
        why = !known ? "mix format not handled" : mix->nSamplesPerSec != kRate ? "mix rate is not 48 kHz" : "engine period query " + hr(h);
        CoTaskMemFree(mix);
        return false;
    }
    std::uint32_t frames = wantFrames ? std::clamp(wantFrames, mn, mx) : mn;
    if (fund) frames = mn + ((frames - mn + fund - 1) / fund) * fund;
    h = c->InitializeSharedAudioStream(AUDCLNT_STREAMFLAGS_EVENTCALLBACK, frames, mix, nullptr);
    CoTaskMemFree(mix);
    if (FAILED(h)) { why = "InitializeSharedAudioStream " + hr(h); return false; }
    WAVEFORMATEX* current = nullptr;
    UINT32 currentPeriod = 0;
    c->GetCurrentSharedModeEnginePeriod(&current, &currentPeriod);
    if (current) CoTaskMemFree(current);
    s.client = c;
    s.format = f;
    UINT32 buffer = 0;
    c->GetBufferSize(&buffer);
    s.info.mode = Mode::SharedLowLatency;
    s.info.bufferFrames = buffer;
    s.info.periodFrames = currentPeriod ? currentPeriod : frames;
    std::ostringstream note;
    note << "engine periods default " << def << " / min " << mn << " / max " << mx << " / step " << fund
         << " frames; running at " << s.info.periodFrames;
    if (mn == def) note << " (driver offers no smaller-than-default period)";
    s.info.note = note.str();
    return true;
}

bool openShared(IMMDevice* dev, bool capture, Stream& s, std::string& why) {
    ComPtr<IAudioClient> c;
    HRESULT h = dev->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, &c);
    if (FAILED(h)) { why = "activate " + hr(h); return false; }
    // Ask the engine to convert to 48 kHz float so both directions share a rate.
    Format f = makeFormat(capture ? 1 : 2, Sample::F32);
    const DWORD flags = AUDCLNT_STREAMFLAGS_EVENTCALLBACK | AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM | AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY;
    h = c->Initialize(AUDCLNT_SHAREMODE_SHARED, flags, 0, 0, &f.wfx.Format, nullptr);
    if (FAILED(h)) { why = "shared initialize " + hr(h); return false; }
    REFERENCE_TIME def = 0, minimum = 0;
    c->GetDevicePeriod(&def, &minimum);
    s.client = c;
    s.format = f;
    UINT32 buffer = 0;
    c->GetBufferSize(&buffer);
    s.info.mode = Mode::Shared;
    s.info.bufferFrames = buffer;
    s.info.periodFrames = hnsToFrames(def, kRate);
    s.info.note = "standard shared mode (engine converts to 48 kHz float)";
    return true;
}

bool openStream(const std::wstring& id, bool capture, Mode mode, std::uint32_t frames, Stream& s, std::string& error) {
    auto dev = openDevice(id, capture);
    if (!dev) { error = capture ? "input device not found" : "output device not found"; return false; }
    std::string log;
    std::string why;
    const Mode order[3] = {Mode::Exclusive, Mode::SharedLowLatency, Mode::Shared};
    bool started = false;
    bool ok = false;
    for (Mode m : order) {
        if (m == mode) started = true;
        if (!started) continue;
        why.clear();
        if (m == Mode::Exclusive) ok = openExclusive(dev.Get(), capture, frames, s, why);
        else if (m == Mode::SharedLowLatency) ok = openSharedLowLatency(dev.Get(), frames, s, why);
        else ok = openShared(dev.Get(), capture, s, why);
        if (ok) break;
        log += std::string(modeName(m)) + " failed: " + why + "; ";
    }
    if (!ok) { error = (capture ? "input: " : "output: ") + log; return false; }
    if (!log.empty()) s.info.note = "fallback (" + log + ") " + s.info.note;
    s.event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    s.client->SetEventHandle(s.event);
    REFERENCE_TIME latency = 0;
    s.client->GetStreamLatency(&latency);
    s.info.apiStreamLatencyMs = latency / 10000.0;
    s.info.rate = s.format.rate();
    s.info.channels = s.format.channels();
    s.info.bits = s.format.wfx.Format.wBitsPerSample;
    s.info.isFloat = s.format.sample == Sample::F32;
    HRESULT h = capture ? s.client->GetService(IID_PPV_ARGS(&s.capture)) : s.client->GetService(IID_PPV_ARGS(&s.render));
    if (FAILED(h)) { error = "GetService " + hr(h); return false; }
    if (!capture) s.client->GetService(IID_PPV_ARGS(&s.clock));
    return true;
}

}  // namespace

const char* modeName(Mode m) {
    switch (m) {
        case Mode::Exclusive: return "exclusive";
        case Mode::SharedLowLatency: return "shared-low-latency";
        default: return "shared";
    }
}

std::vector<DeviceInfo> listDevices() {
    std::vector<DeviceInfo> out;
    auto e = enumerator();
    if (!e) return out;
    for (bool capture : {true, false}) {
        ComPtr<IMMDevice> def;
        LPWSTR defId = nullptr;
        if (SUCCEEDED(e->GetDefaultAudioEndpoint(capture ? eCapture : eRender, eConsole, &def))) def->GetId(&defId);
        ComPtr<IMMDeviceCollection> col;
        if (FAILED(e->EnumAudioEndpoints(capture ? eCapture : eRender, DEVICE_STATE_ACTIVE, &col))) continue;
        UINT n = 0;
        col->GetCount(&n);
        for (UINT i = 0; i < n; ++i) {
            ComPtr<IMMDevice> d;
            col->Item(i, &d);
            LPWSTR id = nullptr;
            d->GetId(&id);
            ComPtr<IPropertyStore> props;
            d->OpenPropertyStore(STGM_READ, &props);
            PROPVARIANT v;
            PropVariantInit(&v);
            if (props) props->GetValue(PKEY_Device_FriendlyName, &v);
            DeviceInfo info;
            info.id = id ? id : L"";
            info.name = v.vt == VT_LPWSTR ? utf8(v.pwszVal) : "(unnamed)";
            info.capture = capture;
            info.isDefault = defId && id && wcscmp(defId, id) == 0;
            PropVariantClear(&v);
            CoTaskMemFree(id);
            out.push_back(std::move(info));
        }
        CoTaskMemFree(defId);
    }
    return out;
}

std::string probeDevice(const DeviceInfo& device) {
    std::ostringstream o;
    auto dev = openDevice(device.id, device.capture);
    if (!dev) return "  (cannot open)\n";
    ComPtr<IAudioClient> c;
    if (FAILED(dev->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, &c))) return "  (cannot activate)\n";
    WAVEFORMATEX* mix = nullptr;
    c->GetMixFormat(&mix);
    Format f;
    if (mix && describe(mix, f)) {
        o << "  shared mix format: " << mix->nSamplesPerSec << " Hz, " << mix->nChannels << " ch, " << sampleName(f.sample) << "\n";
    }
    REFERENCE_TIME def = 0, minimum = 0;
    c->GetDevicePeriod(&def, &minimum);
    o << "  device period: default " << def / 10000.0 << " ms (" << hnsToFrames(def, kRate) << " fr), minimum "
      << minimum / 10000.0 << " ms (" << hnsToFrames(minimum, kRate) << " fr)\n";
    ComPtr<IAudioClient3> c3;
    if (mix && SUCCEEDED(dev->Activate(__uuidof(IAudioClient3), CLSCTX_ALL, nullptr, &c3))) {
        UINT32 d = 0, fu = 0, mn = 0, mx = 0;
        if (SUCCEEDED(c3->GetSharedModeEnginePeriod(mix, &d, &fu, &mn, &mx))) {
            o << "  IAudioClient3 shared engine period: default " << d << ", min " << mn << ", max " << mx << ", step " << fu
              << " frames" << (mn < d ? "  <- low-latency shared available" : "  (no low-latency shared support)") << "\n";
        }
    }
    if (mix) CoTaskMemFree(mix);
    o << "  exclusive 48 kHz formats:";
    bool any = false;
    for (auto& cand : exclusiveCandidates(device.capture)) {
        if (c->IsFormatSupported(AUDCLNT_SHAREMODE_EXCLUSIVE, &cand.wfx.Format, nullptr) == S_OK) {
            o << " " << cand.channels() << "ch/" << sampleName(cand.sample);
            any = true;
        }
    }
    o << (any ? "" : " none") << "\n";
    o << "  requested buffer sizes (exclusive):";
    for (std::uint32_t fr : {32u, 64u, 128u, 256u}) {
        const REFERENCE_TIME want = framesToHns(fr, kRate);
        o << " " << fr << (want >= minimum ? "=ok" : "=below-min");
    }
    o << "\n";
    return o.str();
}

struct Engine::Impl {
    Stream in, out, mirror;
    OutputRms inputRms{3 * kRate};
    OutputRms outputRms{3 * kRate};
    std::unique_ptr<SpscRing> mirrorRing;
    std::unique_ptr<DriftCompensator> mirrorDrift;
    std::vector<float> mirrorSamples;
    std::unique_ptr<SpscRing> ring;
    std::unique_ptr<DriftCompensator> drift;
    std::unique_ptr<TimingStats> timing;
    std::vector<float> monoIn, monoOut, monoScratch;
    std::atomic<float> pitchDetected{0}, pitchTarget{0}, pitchConfidence{0};
    HANDLE stopEvent = nullptr;
    std::thread thread;
    LiveStats stats;
    std::atomic<float> gain{0.0f};
    bool measure = false;
    std::uint32_t fifoTarget = 0;
    LARGE_INTEGER freq{};
    std::uint64_t startQpc = 0;
    // Loopback measurement, written by the audio thread only.
    ClickGenerator clicks{kRate / 2, 0.25f};
    OnsetDetector onsets{kRate / 4};
    std::int64_t lastClickQpc = -1;
    std::vector<double> probeMs;
    std::atomic<std::size_t> probeCount{0};
    std::vector<std::int64_t> emitQpc, detQpc;
    std::atomic<std::size_t> emitCount{0}, detCount{0};
    std::vector<float> scope;
    std::atomic<std::size_t> scopeCount{0};
    std::uint64_t written = 0;        // frames handed to the output, incl. pre-roll
    // Live tuning: parameters are published atomically, applied on the audio thread.
    std::unique_ptr<HardTune> tuner;       // engine 0 (VER1)
    std::unique_ptr<ClassicTune> classic;  // engine 1
    std::unique_ptr<VocalChain> chain;     // engine 2 (mode3); level = the tune level
    std::unique_ptr<VocalChain> mixChain;  // mode3 without its tuner, after what is heard
    std::atomic<int> tuneMix{0}, mixNow{0};
    std::atomic<int> tuneLevel{0}, tuneTonic{-1}, tuneMinor{0}, tuneKeyOut{-1}, tuneEngine{0}, tuneLoose{0};
    std::atomic<std::uint32_t> tuneVersion{0};
    std::uint32_t tuneApplied = 0;
    int levelNow = 0;
    // Classic parameters, double-buffered: the writer fills slot (seq + 1) & 1, then
    // publishes seq + 1; the audio thread copies slot seq & 1 and keeps the copy only if
    // seq did not move meanwhile (otherwise it retries next period).
    ClassicParams classicBuf[2];
    std::atomic<std::uint32_t> classicSeq{0};
    std::uint32_t classicApplied = 0;
    // Runs the selected engine; a switch holds the outgoing one for the incoming one's
    // latency, then crossfades 5 ms (see dsp/engine_switch.h).
    std::unique_ptr<EngineSwitch> engines;
    // Noise gate on the mic before the engine (C API v8); runs always, switched by setEnabled.
    // The denoiser learns the noise while the gate is closed and takes it out while it is
    // open (same switch); the gate's gain is applied to its delayed output, so the gate
    // opens latency() frames ahead of the voice it lets through.
    std::unique_ptr<fx::NoiseGate> gate;
    std::unique_ptr<fx::SpectralDenoiser> denoiser;
    std::atomic<bool> gateOn{false};
    // Capture tap for an external recorder. Its frames follow the device clock: frames the
    // device lost (a capture discontinuity) come as silence, so a recording keeps time with
    // the wall clock. tapStart is the QPC time (seconds) of the first tapped frame, as the
    // device stamped it; 0 until the first packet after the tap is switched on.
    std::unique_ptr<SpscRing> tap;
    std::atomic<bool> tapOn{false};
    std::atomic<std::uint64_t> tapDropped{0};
    std::atomic<std::uint32_t> tapEpoch{0};
    std::uint32_t tapEpochSeen = 0;
    std::atomic<double> tapStart{0.0};
    std::uint64_t tapNextPos = 0;  // device position expected next (capture thread)
    std::atomic<std::uint64_t> tapFilled{0};
    std::uint64_t clockFreq = 0;
    bool starvedNow = false;

    static std::int64_t now() {
        LARGE_INTEGER t;
        QueryPerformanceCounter(&t);
        return t.QuadPart;
    }

    void drainCapture() {
        UINT32 packet = 0;
        while (SUCCEEDED(in.capture->GetNextPacketSize(&packet)) && packet > 0) {
            BYTE* data = nullptr;
            UINT32 frames = 0;
            DWORD flags = 0;
            UINT64 devicePos = 0, stampQpc = 0;
            if (FAILED(in.capture->GetBuffer(&data, &frames, &flags, &devicePos, &stampQpc))) return;
            const std::int64_t readAt = now();
            if (frames > kMaxFrames) frames = static_cast<UINT32>(kMaxFrames);  // never write past preallocation
            if ((flags & AUDCLNT_BUFFERFLAGS_DATA_DISCONTINUITY) && stats.captureFrames.load(std::memory_order_relaxed) > 0)
                stats.captureGlitches.fetch_add(1, std::memory_order_relaxed);
            if (flags & AUDCLNT_BUFFERFLAGS_SILENT) std::fill(monoIn.begin(), monoIn.begin() + frames, 0.0f);
            else toMono(data, frames, in.format, monoIn.data());
            in.capture->ReleaseBuffer(frames);
            const std::size_t sc = scopeCount.load(std::memory_order_relaxed);
            if (sc < scope.size()) {
                const std::size_t n = std::min<std::size_t>(frames, scope.size() - sc);
                std::copy(monoIn.begin(), monoIn.begin() + static_cast<std::ptrdiff_t>(n), scope.begin() + static_cast<std::ptrdiff_t>(sc));
                scopeCount.store(sc + n, std::memory_order_release);
            }
            float peak = 0;
            for (UINT32 i = 0; i < frames; ++i) {
                peak = std::max(peak, std::fabs(monoIn[i]));
                inputRms.push(monoIn[i]);
            }
            stats.inputRms.store(inputRms.rms(), std::memory_order_relaxed);
            if (peak > stats.inputPeak.load(std::memory_order_relaxed)) stats.inputPeak.store(peak, std::memory_order_relaxed);
            if (measure) {
                const long onset = onsets.feed(monoIn.data(), frames);
                if (onset >= 0) {
                    const std::size_t k = detCount.load(std::memory_order_relaxed);
                    if (k < detQpc.size()) {
                        detQpc[k] = readAt;
                        detCount.store(k + 1, std::memory_order_release);
                    }
                }
                if (onset >= 0 && lastClickQpc >= 0) {
                    // Sample is available to the app now; it was written to the output at lastClickQpc.
                    const double ms = 1000.0 * static_cast<double>(readAt - lastClickQpc) / static_cast<double>(freq.QuadPart);
                    if (ms > 0 && ms < 400) {
                        const std::size_t k = probeCount.load(std::memory_order_relaxed);
                        if (k < probeMs.size()) {
                            probeMs[k] = ms;
                            probeCount.store(k + 1, std::memory_order_release);
                        }
                    }
                    lastClickQpc = -1;
                }
            }
            if (ring->push(monoIn.data(), frames) < frames) stats.fifoOverflow.fetch_add(1, std::memory_order_relaxed);
            if (tap && tapOn.load(std::memory_order_acquire)) feedTap(frames, flags, devicePos, stampQpc, readAt);
            stats.captureFrames.fetch_add(frames, std::memory_order_relaxed);
        }
        stats.fifoLevel.store(static_cast<std::uint32_t>(ring->size()), std::memory_order_relaxed);
    }

    void feedTap(UINT32 frames, DWORD flags, UINT64 devicePos, UINT64 stampQpc, std::int64_t readAt) {
        const std::uint32_t epoch = tapEpoch.load(std::memory_order_acquire);
        const bool positioned = !(flags & AUDCLNT_BUFFERFLAGS_TIMESTAMP_ERROR);
        if (epoch != tapEpochSeen) {  // first packet of a new recording
            tapEpochSeen = epoch;
            const double at = static_cast<double>(readAt) / static_cast<double>(freq.QuadPart);
            // The device's capture time of the packet's first frame (100 ns QPC units);
            // without a usable one, its arrival time less its length.
            double stamp = static_cast<double>(stampQpc) * 1e-7;
            if (!stampQpc || !positioned || stamp > at + 0.05 || stamp < at - 1.0)
                stamp = at - static_cast<double>(frames) / static_cast<double>(in.info.rate);
            tapStart.store(stamp, std::memory_order_release);
        } else if (positioned && devicePos > tapNextPos) {
            // Frames the device lost: silence in their place, at most a second of it.
            std::size_t gap = static_cast<std::size_t>(std::min<UINT64>(devicePos - tapNextPos, in.info.rate));
            tapFilled.fetch_add(gap, std::memory_order_relaxed);
            static const float zeros[1024] = {};
            while (gap) {
                const std::size_t n = std::min<std::size_t>(gap, 1024);
                if (tap->push(zeros, n) < n) tapDropped.fetch_add(1, std::memory_order_relaxed);
                gap -= n;
            }
        }
        tapNextPos = (positioned ? devicePos : tapNextPos) + frames;  // unpositioned: assume no gap
        if (tap->push(monoIn.data(), frames) < frames) tapDropped.fetch_add(1, std::memory_order_relaxed);
    }

    void serviceRender() {
        // True underrun: the device clock has played past everything we wrote.
        UINT64 pos = 0;
        if (clockFreq && SUCCEEDED(out.clock->GetPosition(&pos, nullptr))) {
            const std::uint64_t played = pos * out.info.rate / clockFreq;
            const bool starved = played > written;
            if (starved && !starvedNow) stats.renderUnderruns.fetch_add(1, std::memory_order_relaxed);
            starvedNow = starved;
        }
        UINT32 frames = out.info.bufferFrames;
        if (out.info.mode != Mode::Exclusive) {
            UINT32 padding = 0;
            out.client->GetCurrentPadding(&padding);
            // Keep at most one period queued: filling the whole buffer would add latency.
            const UINT32 room = out.info.bufferFrames - padding;
            const UINT32 queuedTarget = out.info.periodFrames;
            if (padding >= queuedTarget) return;
            frames = std::min(room, queuedTarget - padding);
        }
        if (frames == 0 || frames > kMaxFrames) return;
        BYTE* data = nullptr;
        if (FAILED(out.render->GetBuffer(frames, &data))) return;
        if (measure) {
            ring->discard(ring->size());
            const long click = clicks.fill(monoOut.data(), frames);
            if (click >= 0) {
                lastClickQpc = now();
                const std::size_t k = emitCount.load(std::memory_order_relaxed);
                if (k < emitQpc.size()) {
                    emitQpc[k] = lastClickQpc;
                    emitCount.store(k + 1, std::memory_order_release);
                }
            }
        } else {
            drift->render(*ring, monoOut.data(), frames);
            if (tuner) {
                const std::uint32_t version = tuneVersion.load(std::memory_order_acquire);
                if (version != tuneApplied) applyTune(version);
            }
            const bool on = gateOn.load(std::memory_order_relaxed);
            if (gate) {
                gate->setEnabled(on);
                denoiser->setEnabled(on);
            }
            // The DSP runs in slices with the mic drained in between: the exclusive capture
            // buffer holds a single 3 ms period, and one 10 ms render period of a Classic
            // engine can take longer than that, which lost input (crackles, and recordings
            // falling out of time with the MR).
            for (UINT32 off = 0; off < frames; off += kSliceFrames) {
                const UINT32 n = std::min<UINT32>(kSliceFrames, frames - off);
                if (off) drainCapture();
                float* v = monoOut.data() + off;
                if (gate) {
                    for (UINT32 i = 0; i < n; ++i) {
                        const float x = v[i];
                        gate->tick(x);
                        const float clean = denoiser->tick(x, !gate->open());
                        v[i] = static_cast<float>(clean * fx::dbToGain(gate->gainDb()));
                    }
                }
                if (tuner) {
                    // The selected tuner always runs so the pitch display works with tuning
                    // off; its output only replaces the voice when a level is on.
                    engines->process(v, levelNow != 0 ? v : monoScratch.data(), n, levelNow != 0);
                    if (mixNow.load(std::memory_order_relaxed)) mixChain->process(v, v, n);
                }
            }
            if (tuner) {
                tuneKeyOut.store(engines->keyTonic(), std::memory_order_relaxed);
                const auto& ts = engines->state();
                pitchDetected.store(ts.detectedHz, std::memory_order_relaxed);
                pitchTarget.store(ts.targetHz, std::memory_order_relaxed);
                pitchConfidence.store(ts.confidence, std::memory_order_relaxed);
            }
            const auto& d = drift->stats();
            stats.fifoStarved.store(d.starved, std::memory_order_relaxed);
            stats.driftDropped.store(d.dropped, std::memory_order_relaxed);
            stats.driftRepeated.store(d.repeated, std::memory_order_relaxed);
        }
        const float g = gain.load(std::memory_order_relaxed);
        for (UINT32 i = 0; i < frames; ++i) {
            monoOut[i] *= g;
            outputRms.push(monoOut[i]);
        }
        stats.outputRms.store(outputRms.rms(), std::memory_order_relaxed);
        if (mirrorRing) mirrorRing->push(monoOut.data(), frames);
        fromMono(monoOut.data(), frames, out.format, data);
        out.render->ReleaseBuffer(frames, 0);
        written += frames;
        stats.renderFrames.fetch_add(frames, std::memory_order_relaxed);
    }

    // Audio thread: take the published level, key, engine and Classic parameters.
    void applyTune(std::uint32_t version) {
        const std::uint32_t seq = classicSeq.load(std::memory_order_acquire);
        if (seq != classicApplied) {
            const ClassicParams p = classicBuf[seq & 1];
            std::atomic_thread_fence(std::memory_order_acquire);
            if (classicSeq.load(std::memory_order_relaxed) != seq) return;  // being rewritten: next period
            classic->setParams(p);
            classicApplied = seq;
        }
        tuneApplied = version;
        const int level = tuneLevel.load(std::memory_order_relaxed);
        levelNow = level;
        const int tonic = tuneTonic.load(std::memory_order_relaxed);
        const bool minor = tuneMinor.load(std::memory_order_relaxed) != 0;
        tuner->setStrength(level == 2 ? 1.0f : 0.0f);
        tuner->setKey(tonic, minor);
        classic->setKey(tonic, minor);
        chain->setLevel(level);  // 0 = off, 1 = ON, 2 = MAX (parameters only)
        chain->setKey(tonic, minor);
        const bool loose = tuneLoose.load(std::memory_order_relaxed) != 0;
        tuner->setOutOfKey(loose);
        classic->setOutOfKey(loose);
        chain->setOutOfKey(loose);
        const int engine = tuneEngine.load(std::memory_order_relaxed);
        engines->select(engine);
        const int mix = tuneMix.load(std::memory_order_relaxed);
        const int mixing = mix > 0 && !(engine == 2 && level > 0) ? mix : 0;
        if (mixing && !mixNow.load(std::memory_order_relaxed)) mixChain->resetKeepLevel();
        if (mixing) mixChain->setLevel(mixing);
        mixNow.store(mixing, std::memory_order_relaxed);
    }

    bool serviceMirror() {
        UINT32 padding = 0;
        if (FAILED(mirror.client->GetCurrentPadding(&padding))) return false;
        const UINT32 target = std::min(mirror.info.periodFrames, mirror.info.bufferFrames);
        if (padding >= target) return true;
        const UINT32 frames = target - padding;
        BYTE* data = nullptr;
        if (FAILED(mirror.render->GetBuffer(frames, &data))) return false;
        mirrorDrift->render(*mirrorRing, mirrorSamples.data(), frames);
        fromMono(mirrorSamples.data(), frames, mirror.format, data);
        return SUCCEEDED(mirror.render->ReleaseBuffer(frames, 0));
    }

    void run() {
        CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        DWORD task = 0;
        HANDLE mmcss = AvSetMmThreadCharacteristicsW(L"Pro Audio", &task);
        if (mmcss) AvSetMmThreadPriority(mmcss, AVRT_PRIORITY_CRITICAL);
        // Pre-roll exactly one silent period so the output starts without a glitch.
        BYTE* data = nullptr;
        const UINT32 preroll = out.info.mode == Mode::Exclusive ? out.info.bufferFrames : std::min(out.info.periodFrames, out.info.bufferFrames);
        if (SUCCEEDED(out.render->GetBuffer(preroll, &data))) {
            out.render->ReleaseBuffer(preroll, AUDCLNT_BUFFERFLAGS_SILENT);
            written = preroll;
        }
        if (out.clock) out.clock->GetFrequency(&clockFreq);
        startQpc = static_cast<std::uint64_t>(now());
        in.client->Start();
        out.client->Start();
        HANDLE events[] = {stopEvent, in.event, out.event, mirror.event};
        for (;;) {
            const DWORD w = WaitForMultipleObjects(mirrorRing ? 4 : 3, events, FALSE, 500);
            if (w == WAIT_OBJECT_0) break;
            if (w == WAIT_TIMEOUT) { stats.waitTimeouts.fetch_add(1, std::memory_order_relaxed); continue; }
            const std::int64_t t0 = now();
            drainCapture();                 // always take fresh input first
            if (w == WAIT_OBJECT_0 + 2 || out.info.mode != Mode::Exclusive) serviceRender();
            if (mirrorRing && !serviceMirror()) {
                stats.waitTimeouts.fetch_add(1, std::memory_order_relaxed);
                break;
            }
            const std::int64_t t1 = now();
            timing->record(1e6 * static_cast<double>(t1 - t0) / static_cast<double>(freq.QuadPart));
        }
        in.client->Stop();
        out.client->Stop();
        if (mirrorRing) mirror.client->Stop();
        if (mmcss) AvRevertMmThreadCharacteristics(mmcss);
        CoUninitialize();
    }
};

Engine::Engine() : impl_(std::make_unique<Impl>()) {}
Engine::~Engine() { stop(); }

bool Engine::start(const EngineConfig& cfg, std::string& error) {
    if (running_) { error = "already running"; return false; }
    auto& m = *impl_;
    QueryPerformanceFrequency(&m.freq);
    if (!openStream(cfg.inputId, true, cfg.mode, cfg.periodFrames, m.in, error)) return false;
    if (!openStream(cfg.outputId, false, cfg.separateOutputMode ? cfg.outputMode : cfg.mode, cfg.periodFrames, m.out,
                    error)) {
        return false;
    }
    if (m.in.info.rate != m.out.info.rate) {
        error = "input and output run at different rates; set both devices to 48 kHz";
        return false;
    }
    if (!cfg.mirrorId.empty()) {
        if (!openStream(cfg.mirrorId, false, Mode::Shared, cfg.periodFrames, m.mirror, error)) return false;
        if (m.mirror.info.rate != m.out.info.rate || m.mirror.info.periodFrames > kMaxFrames) {
            error = "unsupported second output format";
            return false;
        }
        m.mirrorRing = std::make_unique<SpscRing>(kMaxFrames * 4);
        m.mirrorDrift = std::make_unique<DriftCompensator>(m.out.info.periodFrames, m.out.info.periodFrames / 2);
        m.mirrorSamples.resize(kMaxFrames);
        if (!m.serviceMirror() || FAILED(m.mirror.client->Start())) {
            error = "second output failed to start";
            return false;
        }
    }
    // Cushion = one capture period (packets arrive in whole periods) + optional safety.
    m.fifoTarget = m.in.info.periodFrames + cfg.safetyFrames;
    m.ring = std::make_unique<SpscRing>(kMaxFrames * 4);
    m.drift = std::make_unique<DriftCompensator>(m.fifoTarget, std::max<std::uint32_t>(16, m.in.info.periodFrames / 2));
    m.timing = std::make_unique<TimingStats>(1u << 20);
    m.monoIn.assign(kMaxFrames, 0.0f);
    m.monoOut.assign(kMaxFrames, 0.0f);
    m.monoScratch.assign(kMaxFrames, 0.0f);
    m.probeMs.assign(kMaxProbes, 0.0);
    m.scope.assign(kRate, 0.0f);
    m.emitQpc.assign(kMaxProbes, 0);
    m.detQpc.assign(kMaxProbes, 0);
    m.measure = cfg.measure;
    m.gate = std::make_unique<fx::NoiseGate>(static_cast<double>(m.in.info.rate));
    m.gate->setEnabled(false);
    m.denoiser = std::make_unique<fx::SpectralDenoiser>(static_cast<double>(m.in.info.rate));
    m.denoiser->setEnabled(false);
    m.denoiser->reset();  // start at the plain delayed input
    m.tuner = cfg.tuner ? std::make_unique<HardTune>(static_cast<double>(m.in.info.rate), true) : nullptr;
    m.classic = cfg.tuner ? std::make_unique<ClassicTune>(static_cast<double>(m.in.info.rate)) : nullptr;
    m.chain = cfg.tuner ? std::make_unique<VocalChain>(static_cast<double>(m.in.info.rate)) : nullptr;
    m.mixChain = cfg.tuner ? std::make_unique<VocalChain>(static_cast<double>(m.in.info.rate), false) : nullptr;
    m.engines = cfg.tuner ? std::make_unique<EngineSwitch>(*m.tuner, *m.classic, *m.chain, static_cast<double>(m.in.info.rate),
                                                           kMaxFrames)
                          : nullptr;
    m.tap = std::make_unique<SpscRing>(kRate * 4);  // 4 s of slack for the recorder thread
    m.gain.store(cfg.gain);
    m.stopEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    running_ = true;
    m.thread = std::thread([this] { impl_->run(); });
    return true;
}

void Engine::stop() {
    if (!running_) return;
    SetEvent(impl_->stopEvent);
    impl_->thread.join();
    running_ = false;
    for (HANDLE h : {impl_->stopEvent, impl_->in.event, impl_->out.event})
        if (h) CloseHandle(h);
}

const StreamInfo& Engine::input() const { return impl_->in.info; }
const StreamInfo& Engine::output() const { return impl_->out.info; }
std::uint32_t Engine::fifoTarget() const { return impl_->fifoTarget; }
const LiveStats& Engine::stats() const { return impl_->stats; }
void Engine::setGain(float g) { impl_->gain.store(g); }
void Engine::setGate(bool on) { impl_->gateOn.store(on); }
double Engine::qpcFrequency() const { return static_cast<double>(impl_->freq.QuadPart); }
std::uint64_t Engine::startQpc() const { return impl_->startQpc; }

Engine::Timing Engine::callbackTiming() const {
    auto s = impl_->timing->summarize();
    return {s.count, s.p50, s.p95, s.p99, s.max, s.mean};
}

std::vector<double> Engine::loopbackMs() const {
    const std::size_t n = impl_->probeCount.load(std::memory_order_acquire);
    return std::vector<double>(impl_->probeMs.begin(), impl_->probeMs.begin() + static_cast<std::ptrdiff_t>(n));
}

std::vector<float> Engine::inputScope() const {
    const std::size_t n = impl_->scopeCount.load(std::memory_order_acquire);
    return std::vector<float>(impl_->scope.begin(), impl_->scope.begin() + static_cast<std::ptrdiff_t>(n));
}

void Engine::setTune(int level, int tonic, bool minor) {
    auto& m = *impl_;
    m.tuneLevel.store(level, std::memory_order_relaxed);
    m.tuneTonic.store(tonic, std::memory_order_relaxed);
    m.tuneMinor.store(minor ? 1 : 0, std::memory_order_relaxed);
    m.tuneVersion.fetch_add(1, std::memory_order_release);
}

void Engine::setMix(int level) {
    auto& m = *impl_;
    m.tuneMix.store(level, std::memory_order_relaxed);
    m.tuneVersion.fetch_add(1, std::memory_order_release);
}

void Engine::setOutOfKey(bool on) {
    auto& m = *impl_;
    m.tuneLoose.store(on ? 1 : 0, std::memory_order_relaxed);
    m.tuneVersion.fetch_add(1, std::memory_order_release);
}

void Engine::setEngine(int engine) {
    auto& m = *impl_;
    m.tuneEngine.store(engine == 1 || engine == 2 ? engine : 0, std::memory_order_relaxed);
    m.tuneVersion.fetch_add(1, std::memory_order_release);
}

void Engine::setClassic(const ClassicParams& params) {
    auto& m = *impl_;
    const std::uint32_t seq = m.classicSeq.load(std::memory_order_relaxed);
    m.classicBuf[(seq + 1) & 1] = params;
    m.classicSeq.store(seq + 1, std::memory_order_release);
    m.tuneVersion.fetch_add(1, std::memory_order_release);
}

std::int64_t Engine::denoiserLatencyFrames() const {
    return impl_->denoiser ? static_cast<std::int64_t>(impl_->denoiser->latency()) : 0;
}

std::int64_t Engine::tunerLatencyFrames() const {
    const auto& m = *impl_;
    if (!m.tuner) return 0;
    const int engine = m.tuneEngine.load(std::memory_order_relaxed);
    return (engine == 2 ? m.chain->latency() : engine == 1 ? m.classic->latency() : m.tuner->latency()) +
           (m.mixNow.load(std::memory_order_relaxed) ? m.mixChain->latency() : 0);
}
void Engine::pitch(float& detectedHz, float& targetHz, float& confidence) const {
    detectedHz = impl_->pitchDetected.load(std::memory_order_relaxed);
    targetHz = impl_->pitchTarget.load(std::memory_order_relaxed);
    confidence = impl_->pitchConfidence.load(std::memory_order_relaxed);
}

int Engine::tunerKey() const {
    return impl_->tuneLevel.load(std::memory_order_relaxed) ? impl_->tuneKeyOut.load(std::memory_order_relaxed) : -1;
}

void Engine::setCaptureTap(bool on) {
    auto& m = *impl_;
    if (on && m.tap) {
        m.tap->discard(m.tap->size());  // consumer side: start fresh
        m.tapStart.store(0.0, std::memory_order_release);
        m.tapEpoch.fetch_add(1, std::memory_order_release);
    }
    m.tapOn.store(on, std::memory_order_release);
}

double Engine::tapStartTime() const { return impl_->tapStart.load(std::memory_order_acquire); }
std::uint64_t Engine::tapFilledFrames() const { return impl_->tapFilled.load(std::memory_order_relaxed); }

std::size_t Engine::readCapture(float* out, std::size_t maxFrames) {
    return impl_->tap ? impl_->tap->pop(out, maxFrames) : 0;
}

std::uint64_t Engine::tapDropped() const { return impl_->tapDropped.load(std::memory_order_relaxed); }

std::vector<double> Engine::clickTimesMs(bool detections) const {
    const auto& v = detections ? impl_->detQpc : impl_->emitQpc;
    const std::size_t n = (detections ? impl_->detCount : impl_->emitCount).load(std::memory_order_acquire);
    std::vector<double> out;
    for (std::size_t i = 0; i < n; ++i)
        out.push_back(1000.0 * static_cast<double>(v[i]) / static_cast<double>(impl_->freq.QuadPart));
    return out;
}

}  // namespace ta::win
