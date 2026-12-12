// Pure DSP / diagnostics tests. Build on WSL (g++) or Windows (MSVC).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <vector>

#include "diagnostics/loopback_probe.h"
#include "diagnostics/timing_stats.h"
#include "dsp/drift_compensator.h"
#include "dsp/spsc_ring.h"
#include "dsp/output_rms.h"

static int failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);          \
            ++failures;                                                          \
        }                                                                        \
    } while (0)

static void ring_preserves_order_and_bounds() {
    ta::SpscRing ring(5);
    CHECK(ring.capacity() == 8);
    float in[10];
    for (int i = 0; i < 10; ++i) in[i] = static_cast<float>(i);
    CHECK(ring.push(in, 10) == 8);  // full: never overwrites unread audio
    float out[10] = {};
    CHECK(ring.pop(out, 3) == 3);
    CHECK(out[0] == 0 && out[2] == 2);
    CHECK(ring.push(in, 2) == 2);   // wraps around
    CHECK(ring.discard(5) == 5);
    CHECK(ring.pop(out, 10) == 2);
    CHECK(out[0] == 0 && out[1] == 1);
}

static void ring_is_safe_across_threads() {
    ta::SpscRing ring(256);
    const int total = 200000;
    std::thread producer([&] {
        float v = 0;
        int sent = 0;
        while (sent < total) {
            if (ring.push(&v, 1) == 1) { v += 1; ++sent; }
        }
    });
    float expect = 0, x;
    int received = 0;
    bool ordered = true;
    while (received < total) {
        if (ring.pop(&x, 1) == 1) {
            if (x != expect) ordered = false;
            expect += 1;
            ++received;
        }
    }
    producer.join();
    CHECK(ordered);
}

// Simulate a capture clock running `ppm` fast/slow against the render clock.
static ta::DriftStats simulate_drift(double ppm, double* finalLevel) {
    const std::size_t period = 64;
    ta::SpscRing ring(4096);
    ta::DriftCompensator comp(96, 24);
    std::vector<float> block(period + 2, 0.5f), out(period);
    double owed = 0;
    for (int i = 0; i < 48000 * 60 / 64; ++i) {  // one minute of audio
        owed += period * (1.0 + ppm * 1e-6);
        std::size_t n = static_cast<std::size_t>(owed);
        owed -= static_cast<double>(n);
        ring.push(block.data(), n);
        comp.render(ring, out.data(), period);
    }
    *finalLevel = comp.averageLevel();
    return comp.stats();
}

static void drift_is_absorbed_without_glitches() {
    for (double ppm : {-300.0, -50.0, 0.0, 50.0, 300.0}) {
        double level = 0;
        ta::DriftStats s = simulate_drift(ppm, &level);
        CHECK(s.starved == 0);
        CHECK(std::fabs(level - 96) < 40);  // stays near target: latency does not creep
        if (ppm > 0) CHECK(s.dropped > 0 && s.repeated == 0);
        if (ppm < 0) CHECK(s.repeated > 0 && s.dropped == 0);
        if (ppm == 0) CHECK(s.dropped == 0 && s.repeated == 0);
        // 300 ppm over 1 minute = 864 frames to absorb.
        if (ppm == 300.0) CHECK(s.dropped > 700 && s.dropped < 1000);
    }
}

static void starved_fifo_reprimes_instead_of_glitching_repeatedly() {
    ta::SpscRing ring(1024);
    ta::DriftCompensator comp(32, 8);
    std::vector<float> in(256, 1.0f), out(64);
    ring.push(in.data(), 96);
    CHECK(comp.render(ring, out.data(), 64));
    CHECK(comp.primed() && out[0] == 1.0f);
    CHECK(!comp.render(ring, out.data(), 64));  // only 32 left
    CHECK(comp.stats().starved == 1 && !comp.primed());
    CHECK(comp.render(ring, out.data(), 64));   // re-priming outputs silence, no new glitch
    CHECK(out[0] == 0.0f && comp.stats().starved == 1);
}

static void probe_measures_known_delay() {
    const std::size_t block = 64;
    for (std::size_t delay : {0u, 37u, 480u, 1000u}) {
        ta::ClickGenerator gen(4800);
        ta::OnsetDetector det(2400);
        std::vector<float> line(delay + 48000, 0.0f), buf(block);
        std::vector<long> emitted, detected;
        for (std::size_t pos = 0; pos + block <= 24000; pos += block) {
            long c = gen.fill(buf.data(), block);
            if (c >= 0) emitted.push_back(static_cast<long>(pos) + c);
            for (std::size_t i = 0; i < block; ++i) line[pos + i + delay] += buf[i] * 0.3f;
            // a little noise like a real room
            for (std::size_t i = 0; i < block; ++i) line[pos + i] += 0.002f * std::sin(0.37f * (pos + i));
            long d = det.feed(&line[pos], block);
            if (d >= 0) detected.push_back(static_cast<long>(pos) + d);
        }
        CHECK(!emitted.empty() && detected.size() >= emitted.size() - 1);
        for (std::size_t i = 0; i + 1 < emitted.size() && i < detected.size(); ++i) {
            long error = detected[i] - emitted[i] - static_cast<long>(delay);
            if (error < 0 || error > 1) std::printf("  delay %zu: onset error %ld frames\n", delay, error);
            CHECK(error >= 0 && error <= 1);  // onset within 1 frame (21 us) of the true start
        }
    }
}

static void timing_percentiles() {
    ta::TimingStats t(1000);
    for (int i = 1; i <= 100; ++i) t.record(i);
    auto s = t.summarize();
    CHECK(s.count == 100 && s.max == 100);
    CHECK(std::fabs(s.p50 - 50.5) <= 1 && std::fabs(s.p99 - 99) <= 1);
}

static void output_rms_tracks_clamped_audio() {
    ta::OutputRms meter(4);
    meter.push(.5f);
    CHECK(meter.rms() == .5f);
    meter.push(-2.f);
    meter.push(.5f);
    meter.push(0.f);
    CHECK(std::fabs(meter.rms() - std::sqrt(1.5 / 4)) < 1e-6);
    for (int i = 0; i < 4; ++i) meter.push(0.f);
    CHECK(meter.rms() == 0.f);
}

int main() {
    output_rms_tracks_clamped_audio();
    ring_preserves_order_and_bounds();
    ring_is_safe_across_threads();
    drift_is_absorbed_without_glitches();
    starved_fifo_reprimes_instead_of_glitching_repeatedly();
    probe_measures_known_delay();
    timing_percentiles();
    if (failures) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("all DSP tests passed\n");
    return 0;
}
