// What every other process on the PC plays (e.g. a karaoke backing track in a browser),
// captured by Windows process loopback with this process tree excluded - so a live monitor
// running in this process never leaks into it. Windows 10 build 20348 or later.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace ta::win {

class ProcessLoopback {
public:
    static constexpr std::uint32_t kRate = 48000;  // stereo int16, interleaved

    ProcessLoopback();
    ~ProcessLoopback();
    ProcessLoopback(const ProcessLoopback&) = delete;
    ProcessLoopback& operator=(const ProcessLoopback&) = delete;

    // Blocks until the capture runs (true) or failed (false, error set).
    // Nonzero: capture only this process tree. Zero preserves the original MR path.
    bool start(std::string& error, std::uint32_t target = 0);
    void stop();
    bool running() const;
    // Frame k of the stream is startTime() + k / kRate seconds on the QueryPerformanceCounter
    // clock (the clock of Python's time.perf_counter on Windows). Stretches in which nothing
    // plays are filled with silence, so the stream keeps that timeline.
    double startTime() const;
    // Up to maxFrames interleaved stereo frames; returns the frames copied.
    std::size_t read(std::int16_t* out, std::size_t maxFrames);
    std::uint64_t dropped() const;  // frames lost because nobody read for 10 s

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace ta::win
