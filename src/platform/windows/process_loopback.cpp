#include "process_loopback.h"

#define NOMINMAX
#include <windows.h>
#include <audioclient.h>
#include <audioclientactivationparams.h>
#include <mmdeviceapi.h>
#include <wrl/client.h>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

using Microsoft::WRL::ComPtr;

namespace ta::win {

namespace {

constexpr std::size_t kChannels = 2;
constexpr std::size_t kCapacityFrames = 10 * ProcessLoopback::kRate;  // 10 s unread
// While nothing plays no packets arrive; silence is filled in up to this far behind now,
// far enough that a packet still on its way is never overtaken.
constexpr std::int64_t kSilenceLagFrames = ProcessLoopback::kRate / 10;  // 100 ms
// A packet stamped further ahead than this resumes after a pause: silence fills the gap.
// Smaller differences are timestamp jitter; the stream just continues (the mic and the
// headphones share the interface clock, so the audio itself never needs correcting).
constexpr std::int64_t kGapFrames = ProcessLoopback::kRate / 50;  // 20 ms

std::string hex(const char* what, HRESULT h) {
    char buf[96];
    std::snprintf(buf, sizeof buf, "%s failed (0x%08lX)", what, static_cast<unsigned long>(h));
    return buf;
}

double qpcSeconds() {
    LARGE_INTEGER now, freq;
    QueryPerformanceCounter(&now);
    QueryPerformanceFrequency(&freq);
    return static_cast<double>(now.QuadPart) / static_cast<double>(freq.QuadPart);
}

class ActivationHandler final : public IActivateAudioInterfaceCompletionHandler, public IAgileObject {
public:
    ActivationHandler() : done_(CreateEventW(nullptr, TRUE, FALSE, nullptr)) {}
    HANDLE done() const { return done_; }

    STDMETHODIMP QueryInterface(REFIID riid, void** out) override {
        if (!out) return E_POINTER;
        if (riid == __uuidof(IUnknown) || riid == __uuidof(IActivateAudioInterfaceCompletionHandler)) {
            *out = static_cast<IActivateAudioInterfaceCompletionHandler*>(this);
        } else if (riid == __uuidof(IAgileObject)) {
            *out = static_cast<IAgileObject*>(this);
        } else {
            *out = nullptr;
            return E_NOINTERFACE;
        }
        AddRef();
        return S_OK;
    }
    STDMETHODIMP_(ULONG) AddRef() override { return static_cast<ULONG>(InterlockedIncrement(&refs_)); }
    STDMETHODIMP_(ULONG) Release() override {
        const LONG left = InterlockedDecrement(&refs_);
        if (!left) delete this;
        return static_cast<ULONG>(left);
    }
    STDMETHODIMP ActivateCompleted(IActivateAudioInterfaceAsyncOperation*) override {
        SetEvent(done_);
        return S_OK;
    }

private:
    ~ActivationHandler() { CloseHandle(done_); }
    LONG refs_ = 1;
    HANDLE done_;
};

}  // namespace

struct ProcessLoopback::Impl {
    std::thread thread;
    std::uint32_t target = 0;
    HANDLE stopEvent = nullptr;
    std::atomic<bool> alive{false};
    double startSeconds = 0;

    // Start handshake.
    std::mutex startLock;
    std::condition_variable started;
    bool startDone = false;
    std::string startError;

    // Ring of interleaved frames between the capture thread and read().
    std::mutex ringLock;
    std::vector<std::int16_t> ring = std::vector<std::int16_t>(kCapacityFrames * kChannels);
    std::size_t head = 0, size = 0;  // in frames
    std::int64_t written = 0;         // frames of the timeline produced so far
    std::atomic<std::uint64_t> droppedFrames{0};

    void push(const std::int16_t* frames, std::size_t n) {  // nullptr = silence
        std::lock_guard<std::mutex> lock(ringLock);
        written += static_cast<std::int64_t>(n);
        for (std::size_t i = 0; i < n; ++i) {
            if (size == kCapacityFrames) {  // reader stalled: oldest audio goes
                head = (head + 1) % kCapacityFrames;
                --size;
                droppedFrames.fetch_add(1, std::memory_order_relaxed);
            }
            const std::size_t at = (head + size) % kCapacityFrames * kChannels;
            ring[at] = frames ? frames[i * kChannels] : 0;
            ring[at + 1] = frames ? frames[i * kChannels + 1] : 0;
            ++size;
        }
    }

    void silenceUntil(std::int64_t frame) {
        std::int64_t have;
        {
            std::lock_guard<std::mutex> lock(ringLock);
            have = written;
        }
        if (frame > have) push(nullptr, static_cast<std::size_t>(frame - have));
    }

    void finishStart(const std::string& error) {
        std::lock_guard<std::mutex> lock(startLock);
        startError = error;
        startDone = true;
        started.notify_all();
    }

    void run() {
        CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        ComPtr<IAudioClient> client;
        ComPtr<IAudioCaptureClient> capture;
        HANDLE packetEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
        std::string error = open(client, capture, packetEvent);
        if (error.empty()) {
            startSeconds = qpcSeconds();
            const HRESULT h = client->Start();
            if (FAILED(h)) error = hex("IAudioClient::Start", h);
        }
        alive = error.empty();
        finishStart(error);
        if (alive) loop(client.Get(), capture.Get(), packetEvent);
        if (client) client->Stop();
        alive = false;
        capture.Reset();
        client.Reset();
        CloseHandle(packetEvent);
        CoUninitialize();
    }

    std::string open(ComPtr<IAudioClient>& client, ComPtr<IAudioCaptureClient>& capture, HANDLE packetEvent) {
        AUDIOCLIENT_ACTIVATION_PARAMS params{};
        params.ActivationType = AUDIOCLIENT_ACTIVATION_TYPE_PROCESS_LOOPBACK;
        params.ProcessLoopbackParams.TargetProcessId = target ? target : GetCurrentProcessId();
        params.ProcessLoopbackParams.ProcessLoopbackMode = target
            ? PROCESS_LOOPBACK_MODE_INCLUDE_TARGET_PROCESS_TREE
            : PROCESS_LOOPBACK_MODE_EXCLUDE_TARGET_PROCESS_TREE;
        PROPVARIANT activation{};
        activation.vt = VT_BLOB;
        activation.blob.cbSize = sizeof params;
        activation.blob.pBlobData = reinterpret_cast<BYTE*>(&params);

        auto* handler = new ActivationHandler();
        ComPtr<IActivateAudioInterfaceAsyncOperation> operation;
        HRESULT h = ActivateAudioInterfaceAsync(VIRTUAL_AUDIO_DEVICE_PROCESS_LOOPBACK, __uuidof(IAudioClient),
                                                &activation, handler, &operation);
        if (FAILED(h)) {
            handler->Release();
            return hex("ActivateAudioInterfaceAsync (process loopback needs Windows 10 2004 or later)", h);
        }
        const DWORD waited = WaitForSingleObject(handler->done(), 5000);
        handler->Release();
        if (waited != WAIT_OBJECT_0) return "process loopback activation timed out";
        HRESULT activated = E_FAIL;
        ComPtr<IUnknown> unknown;
        h = operation->GetActivateResult(&activated, &unknown);
        if (FAILED(h)) return hex("GetActivateResult", h);
        if (FAILED(activated)) return hex("process loopback activation", activated);
        h = unknown.As(&client);
        if (FAILED(h)) return hex("IAudioClient", h);

        WAVEFORMATEX format{};
        format.wFormatTag = WAVE_FORMAT_PCM;
        format.nChannels = static_cast<WORD>(kChannels);
        format.nSamplesPerSec = kRate;
        format.wBitsPerSample = 16;
        format.nBlockAlign = static_cast<WORD>(kChannels * 2);
        format.nAvgBytesPerSec = kRate * format.nBlockAlign;
        h = client->Initialize(AUDCLNT_SHAREMODE_SHARED,
                               AUDCLNT_STREAMFLAGS_LOOPBACK | AUDCLNT_STREAMFLAGS_EVENTCALLBACK |
                                   AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM | AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY,
                               200000 /* 20 ms */, 0, &format, nullptr);
        if (FAILED(h)) return hex("IAudioClient::Initialize", h);
        h = client->SetEventHandle(packetEvent);
        if (FAILED(h)) return hex("IAudioClient::SetEventHandle", h);
        h = client->GetService(IID_PPV_ARGS(&capture));
        if (FAILED(h)) return hex("IAudioCaptureClient", h);
        return {};
    }

    void loop(IAudioClient*, IAudioCaptureClient* capture, HANDLE packetEvent) {
        const HANDLE waits[2] = {stopEvent, packetEvent};
        for (;;) {
            const DWORD w = WaitForMultipleObjects(2, waits, FALSE, 10);
            if (w == WAIT_OBJECT_0) return;
            for (;;) {
                UINT32 next = 0;
                if (FAILED(capture->GetNextPacketSize(&next))) return;  // e.g. audio service restarted
                if (!next) break;
                BYTE* data = nullptr;
                UINT32 frames = 0;
                DWORD flags = 0;
                UINT64 qpc = 0;
                if (FAILED(capture->GetBuffer(&data, &frames, &flags, nullptr, &qpc))) return;
                const double now = qpcSeconds();
                // The packet's capture time (100 ns units of the QPC clock); without a usable
                // stamp, its arrival time less its length.
                double stamp = qpc * 1e-7;
                if (!qpc || (flags & AUDCLNT_BUFFERFLAGS_TIMESTAMP_ERROR) || stamp > now + 0.05 ||
                    stamp < now - 1.0) {
                    stamp = now - static_cast<double>(frames) / kRate;
                }
                {
                    const auto at = static_cast<std::int64_t>((stamp - startSeconds) * kRate);
                    std::int64_t have;
                    {
                        std::lock_guard<std::mutex> lock(ringLock);
                        have = written;
                    }
                    if (at > have + kGapFrames) silenceUntil(at);
                }
                const bool silent = (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0;
                push(silent ? nullptr : reinterpret_cast<const std::int16_t*>(data), frames);
                capture->ReleaseBuffer(frames);
            }
            const auto now = static_cast<std::int64_t>((qpcSeconds() - startSeconds) * kRate);
            silenceUntil(now - kSilenceLagFrames);
        }
    }
};

ProcessLoopback::ProcessLoopback() : impl_(std::make_unique<Impl>()) {}

ProcessLoopback::~ProcessLoopback() { stop(); }

bool ProcessLoopback::start(std::string& error, std::uint32_t target) {
    stop();
    auto& m = *impl_;
    m.target = target;
    m.startDone = false;
    m.startError.clear();
    {
        std::lock_guard<std::mutex> lock(m.ringLock);
        m.head = m.size = 0;
        m.written = 0;
    }
    m.droppedFrames = 0;
    m.stopEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    m.thread = std::thread([this] { impl_->run(); });
    std::unique_lock<std::mutex> lock(m.startLock);
    m.started.wait(lock, [&] { return m.startDone; });
    if (!m.startError.empty()) {
        error = m.startError;
        lock.unlock();
        stop();
        return false;
    }
    return true;
}

void ProcessLoopback::stop() {
    auto& m = *impl_;
    if (m.thread.joinable()) {
        SetEvent(m.stopEvent);
        m.thread.join();
    }
    if (m.stopEvent) {
        CloseHandle(m.stopEvent);
        m.stopEvent = nullptr;
    }
    m.alive = false;
}

bool ProcessLoopback::running() const { return impl_->alive.load(); }

double ProcessLoopback::startTime() const { return impl_->startSeconds; }

std::size_t ProcessLoopback::read(std::int16_t* out, std::size_t maxFrames) {
    auto& m = *impl_;
    std::lock_guard<std::mutex> lock(m.ringLock);
    const std::size_t n = std::min(maxFrames, m.size);
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t at = (m.head + i) % kCapacityFrames * kChannels;
        out[i * kChannels] = m.ring[at];
        out[i * kChannels + 1] = m.ring[at + 1];
    }
    m.head = (m.head + n) % kCapacityFrames;
    m.size -= n;
    return n;
}

std::uint64_t ProcessLoopback::dropped() const { return impl_->droppedFrames.load(); }

}  // namespace ta::win
