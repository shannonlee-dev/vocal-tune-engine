# Trap Hard-Tune (Windows, ultra-low latency)

Real-time hard-tune vocal processor for a plain USB microphone and wired headphones.
Developed in WSL2, built and run as a **native Windows x64 executable** (MSVC, native WASAPI).

Status: Phase 0–1 done (environment, measured passthrough). Hard-tune DSP (YIN, chromatic /
auto-key / manual-key snapping, epoch-aligned causal TD-PSOLA, 11.3 ms look-ahead) and a native
monitor C API (`src/api/ta_autotune.h`) are used by Speaking Recorder's song mode. C API v8 adds an auto-floor noise gate in front of every engine (`ta_set_gate`, `ta_monitor_set_gate`). On the live monitor the same switch also runs a spectral noise reducer (`src/dsp/denoiser.h`, +256 frames of latency) that learns the mic noise while the gate is closed and removes it while the voice holds the gate open. C API v9 adds a backing-track capture (`ta_loopback_*`, `src/platform/windows/process_loopback.cpp`): Windows process loopback of every other app's audio, this process excluded, on the QueryPerformanceCounter timeline. C API v10 adds an out-of-key mode for every engine (`ta_set_out_of_key`, `ta_monitor_set_out_of_key`): with a key in use, a semitone outside it that is held within 30 cents for about 60 ms is kept as the target instead of snapped into the key. It also stamps the monitor's capture tap with the device's capture time (`ta_monitor_tap_start_time`) and fills frames the device lost with silence (`ta_monitor_tap_filled`), so a recording stays on the wall clock next to the loopback track. C API v11 adds the mix (`ta_set_mix`, `ta_monitor_set_mix`): mode3's chain without its tuner (`VocalChain(rate, false)`, 51 frames) after the HardTune or Classic voice, or after the plain voice of mode3 at level 0; a tuning mode3 chain gets nothing extra.

## Build and run (from WSL)

```bash
scripts/test-dsp-wsl.sh            # pure DSP tests with g++ (Linux ELF, never shipped)
scripts/build-windows.sh           # MSVC + VS-bundled CMake/Ninja -> dist/*.exe (PE checked)
scripts/run-windows.sh trap_passthrough list
scripts/run-windows.sh trap_passthrough probe        # device capabilities, queried from drivers
scripts/run-windows.sh trap_passthrough run --in 1 --out 5 --mode exclusive --seconds 10
#   --monitor   actually hear yourself (output is muted by default: feedback protection)
#   --measure   acoustic loopback: plays clicks, hold a headphone cup to the mic, low volume
#   --period N  request N-frame periods (clamped to what the device supports)
#   --json F    machine-readable results
```

Requirements on the Windows side: Visual Studio 2022 with the "Desktop development with C++"
workload. CMake and Ninja come bundled with it. The source is mirrored to
`%LOCALAPPDATA%\TrapAutoTune\src` for building, because MSVC and Ninja are slow and unreliable
on `\\wsl.localhost` paths. The `.exe` uses the static CRT, so the target PC needs no WSL and no
VC++ redistributable.

GUI decision: no JUCE. Its free tiers are AGPLv3, or come with revenue-capped and splash-screen
terms. The GUI phase will use Win32 + Dear ImGui (MIT).

## Layout

```text
src/dsp/               pure, allocation-free DSP (SPSC ring, drift compensation)      - WSL-testable
src/diagnostics/       timing percentiles, loopback click generator / onset detector  - WSL-testable
src/platform/windows/  WASAPI engine: exclusive / IAudioClient3 / shared, MMCSS, events
src/app/               trap_passthrough CLI (Phase 1 tool)
src/pitch, src/gui     (Phase 2+, empty)
tests/                 test_dsp.cpp (ring, threading, drift +/-300 ppm, probe accuracy, percentiles)
scripts/               build-windows.sh/.ps1, run-windows.sh, test-dsp-wsl.sh
```

## Audio thread rules (enforced by design)

One event-driven thread (`WaitForMultipleObjects` on capture + render events), MMCSS "Pro Audio"
at critical priority. No allocation, no locks, no I/O and no logging on it: every buffer is created in
`Engine::start()`. Stats go out through atomics. Execution-time samples go into a preallocated
array, and percentiles are computed later on the main thread.

Independent clocks: a FIFO sits between capture and render, and its target is one capture period.
A slow fill-level average (about 500 periods) skips or repeats one frame when the clocks
really drift. This adds no buffering, unlike a resampler.

## Phase 1 results, this PC (2026-11-19)

Devices: `마이크(USB Advanced Audio Device)` -> `스피커(USB Advanced Audio Device)` (USB headset).

What the drivers report (`probe`, every device on this PC):

| | value |
|---|---|
| IAudioClient3 low-latency shared | **not supported** (engine period min = default = 480 fr / 10 ms) |
| Exclusive minimum device period | **144 frames = 3.00 ms** |
| 32 / 64 / 128-frame buffers | **not possible** with these drivers (below the 3 ms minimum) |
| 256-frame buffer | works (5.33 ms) |
| USB mic / headset exclusive format | 48 kHz, 2 ch, int16 |

Passthrough comparison. Output was muted, so this measures the software side only.

| | exclusive 144 fr | exclusive 256 fr | standard shared |
|---|---|---|---|
| period (API) | 3.00 ms | 5.33 ms | 10.00 ms (buffer 22 ms) |
| software buffering **estimate** (capture period + FIFO + output queue) | **9.0 ms** | 16.0 ms | 30.0 ms |
| callback p50 / p99 / max (**measured**) | 29 / 113 / 1110 us | 33 / 1014 / 1085 us | 9 / 35 / 54 us |
| glitches over 20-30 s (**measured**) | **0** | 0 | 0 |
| clock drift mic vs headset (**measured**) | 0.0 ppm (same USB device clock) | 0.0 ppm | 0.0 ppm |

Choice: **exclusive mode, 144-frame periods.** It's the smallest buffer these drivers allow,
stable over 30 s, and the worst-case callback uses 37% of the period budget. Exclusive mode
locks the mic and headset for other apps while running. Shared mode is the automatic fallback.

### End-to-end latency: UNVERIFIED

The 9 ms above is an **estimate of software buffering only**. It excludes USB transfer, ADC/DAC,
and driver-internal buffers. The real number needs the acoustic loopback test:

1. Put the headset on the desk with one ear cup pressed against the microphone. Set system volume low.
2. `scripts/run-windows.sh trap_passthrough run --in 1 --out 5 --mode exclusive --measure --seconds 10`
3. The tool plays a click every 0.5 s and timestamps when each click is written to the output
   and when it is read back from the microphone, both on the QueryPerformanceCounter clock.
   It reports the median round trip and `round trip + FIFO = live monitoring latency`.

The click detector itself is verified in `tests/test_dsp.cpp` (onset within 1 frame for known delays).
The hardware measurement has not been run yet.

## Next: Phase 2

Causal pitch detector (YIN vs MPM) as a pure module in `src/pitch/`, tested on synthetic tones in
WSL. Its analysis window is managed independently of the 144-frame callback.

## License

MIT — see `LICENSE`. Auto-Tune/AutoTune is a trademark of Antares Audio Technologies; this
project implements its own hard-tune pitch correction and is not affiliated with Antares or
any product named in the documentation.
