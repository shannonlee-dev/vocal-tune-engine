// Phase 1 tool: zero-processing microphone -> headphone passthrough with
// latency / stability measurement. Output is muted unless --monitor is given.
//
//   trap_passthrough list
//   trap_passthrough probe
//   trap_passthrough run [--in N] [--out N] [--mode exclusive|shared-ll|shared]
//                        [--period FRAMES] [--safety FRAMES] [--seconds S]
//                        [--monitor] [--gain G] [--measure] [--json FILE]
//                        [--engine 0|1|2 --level 0|1|2 [--mix 0|1|2]]  (run a live tuner)
#define NOMINMAX
#include <windows.h>
#include <objbase.h>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "platform/windows/wasapi_engine.h"

using namespace ta::win;

namespace {

void printDevices(const std::vector<DeviceInfo>& devices) {
    int index = 0;
    for (const auto& d : devices) {
        std::printf("  [%d] %-6s %s%s\n", index++, d.capture ? "input" : "output", d.name.c_str(), d.isDefault ? "  (default)" : "");
    }
}

double median(std::vector<double> v) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

const char* arg(int argc, char** argv, const char* name) {
    for (int i = 2; i + 1 < argc; ++i)
        if (std::strcmp(argv[i], name) == 0) return argv[i + 1];
    return nullptr;
}

bool flag(int argc, char** argv, const char* name) {
    for (int i = 2; i < argc; ++i)
        if (std::strcmp(argv[i], name) == 0) return true;
    return false;
}

int usage() {
    std::printf(
        "usage:\n"
        "  trap_passthrough list\n"
        "  trap_passthrough probe\n"
        "  trap_passthrough run [--in N] [--out N] [--mode exclusive|shared-ll|shared]\n"
        "                       [--out-mode exclusive|shared-ll|shared] (default: same as --mode)\n"
        "                       [--period FRAMES] [--safety FRAMES] [--seconds S]\n"
        "                       [--monitor] [--gain G] [--measure] [--json FILE]\n"
        "                       [--engine 0|1|2 --level 0|1|2 [--mix 0|1|2]]\n"
        "Output is silent unless --monitor is given (feedback protection).\n"
        "--measure plays clicks: hold a headphone cup against the mic, volume low.\n");
    return 2;
}

void printStream(const char* label, const StreamInfo& s) {
    std::printf("  %-6s %s, %u Hz, %u ch, %u-bit%s, period %u fr (%.2f ms), buffer %u fr (%.2f ms), "
                "API stream latency %.2f ms\n         %s\n",
                label, modeName(s.mode), s.rate, s.channels, s.bits, s.isFloat ? " float" : "", s.periodFrames,
                1000.0 * s.periodFrames / s.rate, s.bufferFrames, 1000.0 * s.bufferFrames / s.rate, s.apiStreamLatencyMs,
                s.note.c_str());
}

}  // namespace

int main(int argc, char** argv) {
    SetConsoleOutputCP(CP_UTF8);
    CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    if (argc < 2) return usage();
    const std::string cmd = argv[1];
    auto devices = listDevices();

    if (cmd == "list") {
        printDevices(devices);
        return 0;
    }
    if (cmd == "probe") {
        int index = 0;
        for (const auto& d : devices) {
            std::printf("[%d] %s %s\n%s", index++, d.capture ? "input " : "output", d.name.c_str(), probeDevice(d).c_str());
        }
        return 0;
    }
    if (cmd != "run") return usage();

    EngineConfig cfg;
    auto pick = [&](const char* name, bool capture) -> bool {
        const char* v = arg(argc, argv, name);
        if (!v) return true;
        const int i = std::atoi(v);
        if (i < 0 || i >= static_cast<int>(devices.size()) || devices[static_cast<std::size_t>(i)].capture != capture) {
            std::printf("%s %s is not an %s device (see `list`)\n", name, v, capture ? "input" : "output");
            return false;
        }
        (capture ? cfg.inputId : cfg.outputId) = devices[static_cast<std::size_t>(i)].id;
        return true;
    };
    if (!pick("--in", true) || !pick("--out", false)) return 2;
    const char* mode = arg(argc, argv, "--mode");
    if (mode) {
        std::string m = mode;
        cfg.mode = m == "exclusive" ? Mode::Exclusive : m == "shared-ll" ? Mode::SharedLowLatency : Mode::Shared;
    }
    if (const char* v = arg(argc, argv, "--out-mode")) {
        std::string m = v;
        cfg.separateOutputMode = true;
        cfg.outputMode = m == "exclusive" ? Mode::Exclusive : m == "shared-ll" ? Mode::SharedLowLatency : Mode::Shared;
    }
    if (const char* v = arg(argc, argv, "--period")) cfg.periodFrames = static_cast<std::uint32_t>(std::atoi(v));
    if (const char* v = arg(argc, argv, "--safety")) cfg.safetyFrames = static_cast<std::uint32_t>(std::atoi(v));
    const double seconds = arg(argc, argv, "--seconds") ? std::atof(arg(argc, argv, "--seconds")) : 10.0;
    const bool monitor = flag(argc, argv, "--monitor");
    cfg.measure = flag(argc, argv, "--measure");
    const float gain = arg(argc, argv, "--gain") ? static_cast<float>(std::atof(arg(argc, argv, "--gain"))) : 1.0f;
    cfg.gain = (monitor || cfg.measure) ? gain : 0.0f;

    const char* engineArg = arg(argc, argv, "--engine");
    cfg.tuner = engineArg != nullptr;
    Engine engine;
    std::string error;
    if (!engine.start(cfg, error)) {
        std::printf("start failed: %s\n", error.c_str());
        return 1;
    }
    if (engineArg) {
        const int level = arg(argc, argv, "--level") ? std::atoi(arg(argc, argv, "--level")) : 1;
        const int mix = arg(argc, argv, "--mix") ? std::atoi(arg(argc, argv, "--mix")) : 0;
        engine.setEngine(std::atoi(engineArg));
        engine.setTune(level, -1, false);
        engine.setMix(mix);
        std::printf("tuner: engine %d level %d mix %d\n", std::atoi(engineArg), level, mix);
    }
    const auto& in = engine.input();
    const auto& out = engine.output();
    std::printf("streams (API-reported):\n");
    printStream("input", in);
    printStream("output", out);
    const double rate = in.rate;
    const double estimate = 1000.0 * (in.periodFrames + engine.fifoTarget() + out.periodFrames) / rate;
    std::printf("estimate (software buffering only, excludes USB/ADC/DAC hardware): capture period %.2f + FIFO %.2f + "
                "output queue %.2f = %.2f ms\n",
                1000.0 * in.periodFrames / rate, 1000.0 * engine.fifoTarget() / rate, 1000.0 * out.periodFrames / rate, estimate);
    std::printf("output: %s\n", cfg.measure ? "CLICKS (measure mode)" : monitor ? "LIVE MONITOR" : "muted (add --monitor to hear)");

    const auto& st = engine.stats();
    std::uint64_t cap1 = 0, ren1 = 0;
    LARGE_INTEGER t1{}, t2{};
    const int ticks = static_cast<int>(seconds * 2);
    for (int i = 1; i <= ticks; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if (i == 2) {  // drift window starts after 1 s of settling
            cap1 = st.captureFrames.load();
            ren1 = st.renderFrames.load();
            QueryPerformanceCounter(&t1);
        }
        if (i % 2 == 0) {
            std::printf("  t=%2ds  in-peak %.3f  fifo %4u  starved %llu  underrun %llu  in-glitch %llu  drift -%llu/+%llu\n", i / 2,
                        st.inputPeak.exchange(0.0f), st.fifoLevel.load(), (unsigned long long)st.fifoStarved.load(),
                        (unsigned long long)st.renderUnderruns.load(), (unsigned long long)st.captureGlitches.load(),
                        (unsigned long long)st.driftDropped.load(), (unsigned long long)st.driftRepeated.load());
        }
    }
    const std::uint64_t cap2 = st.captureFrames.load(), ren2 = st.renderFrames.load();
    QueryPerformanceCounter(&t2);
    engine.stop();

    const double elapsed = static_cast<double>(t2.QuadPart - t1.QuadPart) / engine.qpcFrequency();
    const double capRate = elapsed > 0 ? (cap2 - cap1) / elapsed : 0;
    const double renRate = elapsed > 0 ? (ren2 - ren1) / elapsed : 0;
    const double ppm = renRate > 0 ? (capRate - renRate) / renRate * 1e6 : 0;
    const auto timing = engine.callbackTiming();
    const auto probes = engine.loopbackMs();

    std::printf("\nresults (measured):\n");
    {
        const auto scope = engine.inputScope();
        double sum = 0, sq = 0;
        std::size_t clipped = 0;
        for (float x : scope) {
            sum += x;
            sq += static_cast<double>(x) * x;
            if (std::fabs(x) >= 0.999f) ++clipped;
        }
        const double n = scope.empty() ? 1.0 : static_cast<double>(scope.size());
        const double dc = sum / n, rms = std::sqrt(sq / n);
        std::printf("  input first %.2f s: DC %+.4f  RMS %.4f (%.1f dBFS)  clipped samples %zu\n", scope.size() / rate, dc, rms,
                    20.0 * std::log10(rms + 1e-12), clipped);
    }
    std::printf("  callback work: n=%llu  p50 %.1f us  p95 %.1f us  p99 %.1f us  max %.1f us  (budget per period %.0f us)\n",
                (unsigned long long)timing.count, timing.p50, timing.p95, timing.p99, timing.max, 1e6 * out.periodFrames / rate);
    std::printf("  clock: input %.2f Hz, output %.2f Hz, relative drift %+.1f ppm over %.1f s (QPC-timed)\n", capRate, renRate, ppm,
                elapsed);
    std::printf("  glitches: fifo-starved %llu, output-underrun %llu, input-discontinuity %llu, fifo-overflow %llu, timeouts %llu\n",
                (unsigned long long)st.fifoStarved.load(), (unsigned long long)st.renderUnderruns.load(),
                (unsigned long long)st.captureGlitches.load(), (unsigned long long)st.fifoOverflow.load(),
                (unsigned long long)st.waitTimeouts.load());
    if (cfg.measure) {
        // Robust pairing: the delay that explains the most detections (clicks are
        // irregularly spaced, so only the true delay lines many of them up).
        const auto emits = engine.clickTimesMs(false), dets = engine.clickTimesMs(true);
        double bestDelay = -1;
        int bestHits = 0;
        for (double d = 0.5; d <= 1500.0; d += 0.25) {
            int hits = 0;
            for (double t : dets)
                for (double e : emits)
                    if (std::fabs(t - e - d) <= 1.5) { ++hits; break; }
            if (hits > bestHits) { bestHits = hits; bestDelay = d; }
        }
        std::vector<double> matched;
        for (double t : dets)
            for (double e : emits)
                if (std::fabs(t - e - bestDelay) <= 1.5) { matched.push_back(t - e); break; }
        std::printf("  clicks emitted %zu, onsets detected %zu\n", emits.size(), dets.size());
        if (bestHits >= 3) {
            const auto [lo, hi] = std::minmax_element(matched.begin(), matched.end());
            std::printf("  ROBUST round trip: %.2f ms (explains %d of %zu detections; range %.2f..%.2f)\n", median(matched),
                        bestHits, dets.size(), *lo, *hi);
        } else {
            std::printf("  ROBUST round trip: not enough consistent detections (%d) -> UNVERIFIED\n", bestHits);
        }
        if (probes.empty()) {
            std::printf("  loopback: no clicks detected -> UNVERIFIED (hold headphone to mic, raise --gain a little)\n");
        } else {
            const auto [mn, mx] = std::minmax_element(probes.begin(), probes.end());
            std::printf("  loopback round trip (output->air->input, %zu clicks): median %.2f ms, min %.2f, max %.2f\n", probes.size(),
                        median(probes), *mn, *mx);
            std::printf("  => live monitoring latency ~= round trip + FIFO %.2f ms = %.2f ms (measured, includes hardware)\n",
                        1000.0 * engine.fifoTarget() / rate, median(probes) + 1000.0 * engine.fifoTarget() / rate);
        }
    } else {
        std::printf("  loopback: not run (add --measure) -> end-to-end latency UNVERIFIED\n");
    }

    if (const char* path = arg(argc, argv, "--json")) {
        std::ofstream j(path);
        j << "{\"inputMode\":\"" << modeName(in.mode) << "\",\"outputMode\":\"" << modeName(out.mode) << "\",\"inputPeriodFrames\":" << in.periodFrames
          << ",\"outputPeriodFrames\":" << out.periodFrames << ",\"fifoTargetFrames\":" << engine.fifoTarget()
          << ",\"apiInputLatencyMs\":" << in.apiStreamLatencyMs << ",\"apiOutputLatencyMs\":" << out.apiStreamLatencyMs
          << ",\"estimateMs\":" << estimate << ",\"callbackP50Us\":" << timing.p50 << ",\"callbackP95Us\":" << timing.p95
          << ",\"callbackP99Us\":" << timing.p99 << ",\"callbackMaxUs\":" << timing.max << ",\"driftPpm\":" << ppm
          << ",\"fifoStarved\":" << st.fifoStarved.load() << ",\"outputUnderruns\":" << st.renderUnderruns.load()
          << ",\"inputGlitches\":" << st.captureGlitches.load() << ",\"loopbackMedianMs\":" << (probes.empty() ? -1.0 : median(probes))
          << ",\"loopbackCount\":" << probes.size() << "}\n";
    }
    return 0;
}
