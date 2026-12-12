// C ABI for embedding the tune DSP (e.g. Python ctypes in Speaking Recorder).
#pragma once
#include <stdint.h>

#ifdef _WIN32
#define TA_API __declspec(dllexport)
#else
#define TA_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ta_tuner ta_tuner;

TA_API int ta_version(void);
TA_API ta_tuner* ta_create(double sample_rate);  // low-latency (live) tuner
// low_latency 0: two grain-halves of look-ahead (~21 ms) for slightly cleaner offline files.
TA_API ta_tuner* ta_create_ex(double sample_rate, int32_t low_latency);
TA_API void ta_destroy(ta_tuner* t);
TA_API void ta_reset(ta_tuner* t);
TA_API int64_t ta_latency(const ta_tuner* t);  // fixed algorithmic delay, frames
// 0 = standard tune, 1 = maximum (version >= 2).
TA_API void ta_set_strength(ta_tuner* t, float strength);
// Beat key (version >= 3): tonic 0..11 (C=0, C#=1 ... B=11), minor 0/1; tonic -1 = automatic.
TA_API void ta_set_key(ta_tuner* t, int32_t tonic, int32_t minor);
// Notes in use as the major-scale tonic pitch class (A minor reports 0 = C), -1 = chromatic.
TA_API int32_t ta_key(const ta_tuner* t);
// Mono int16 in -> mono int16 out, same frame count; in and out may alias.
TA_API void ta_process_i16(ta_tuner* t, const int16_t* in, int16_t* out, int32_t frames);
TA_API void ta_process_f32(ta_tuner* t, const float* in, float* out, int32_t frames);
// Last analysis: detected / target pitch in Hz (0 when unvoiced). The target is the note
// being applied: Classic reports 0 while Flex leaves the note uncorrected, and holds the
// last values through its short voicing hold (up to 20 ms of detector dropout).
TA_API void ta_state(const ta_tuner* t, float* detected_hz, float* target_hz, float* confidence);

/* ---- Engine selection (version >= 6) ---------------------------------------------
 * 0 = VER1 tune (default; unchanged), 1 = Classic (smoothed retune toward the note),
 * 2 = mode3 vocal chain (version >= 7, see below).
 * ta_process_*, ta_latency, ta_state and ta_key follow the selected engine; ta_set_key
 * applies to all; ta_set_strength only affects engine 0 (Classic uses its parameters).
 * Selecting a different engine starts it from a reset state. Unknown values are ignored. */
typedef struct ta_classic_params {
    float retune_ms;        /* retune speed time constant, 0 = instant */
    float humanize;         /* 0..100: slower retune on sustained notes */
    float flex;             /* 0..100: leave notes far from any target alone */
    float hysteresis_cents; /* extra cents needed to switch the target note */
    float eps;              /* detector voicing threshold (0.10 typical) */
    int32_t ignore_vibrato; /* 1 = steer around vibrato, keeping its depth */
} ta_classic_params;
TA_API void ta_set_engine(ta_tuner* t, int32_t engine);
TA_API void ta_set_classic(ta_tuner* t, const ta_classic_params* p);  /* NULL is ignored */

/* ---- mode3 vocal chain (version >= 7) --------------------------------------------
 * Engine 2 = mode3: cleanup -> AutoLevel -> Classic tune -> EQ / de-ess / compressors /
 * saturation -> reverb (+ delay at MAX) -> limiter, presets fixed in the library
 * (ta_set_classic and ta_set_strength do not affect it). Latency 59 frames at 48 kHz.
 * Its output can be longer than its input: feed zeros after a take to let the reverb
 * and delay ring out. ta_set_engine(t, 2) and ta_reset start the chain from a reset
 * state, which also clears the level hint.
 * ta_set_level: 1 = ON (default), 2 = MAX, 0 = off (input delayed by the latency); other
 * values are ignored. Only engine 2 uses it; engines 0 and 1 are unaffected.
 * ta_set_level_hint: start the chain's AutoLevel from the voiced RMS (dBFS) of the take
 * (file renders: the whole take, high-passed at 90 Hz, loud frames only) instead of 0 dB
 * gain; call it after ta_set_engine / ta_reset. */
TA_API void ta_set_level(ta_tuner* t, int32_t level);
TA_API void ta_set_level_hint(ta_tuner* t, float voiced_rms_dbfs);

/* ---- Noise gate (version >= 8) ----------------------------------------------------
 * An auto-floor noise gate on the input, in front of whichever engine is selected: the
 * quiet between phrases is lowered by a fixed 30 dB, phrases pass unchanged (see
 * ta::fx::NoiseGate in dsp/vocal_fx.h). Off by default; while off the input does not
 * touch the gate at all, so output is bit-identical to version 7. With engine 2 at level 0
 * the output is the gated input delayed by the latency (a gate-only render).
 * ta_reset and a change of engine reset the gate (floor back to -50 dBFS, closed).
 * ta_set_gate_floor_hint: start the floor from the take's noise level (dBFS, clamped to
 * -80..-45); call it after ta_set_engine / ta_reset. */
TA_API void ta_set_gate(ta_tuner* t, int32_t on);
TA_API void ta_set_gate_floor_hint(ta_tuner* t, float floor_dbfs);

/* ---- Native low-latency monitor (Windows WASAPI), version >= 4 -------------------
 * Mic -> (tuner of the selected engine: VER1, Classic or mode3) -> headphones in one MMCSS audio
 * thread. Devices are chosen by endpoint friendly name (UTF-8, as Windows shows it;
 * NULL/"" = default device).
 * The input tries exclusive mode (smallest buffers) and falls back to shared; the
 * output is shared so other apps (e.g. the beat) still play. One monitor at a time. */
typedef struct ta_monitor_info {
    int32_t input_exclusive, output_exclusive;
    int32_t input_period_frames, output_period_frames, fifo_frames, tuner_latency_frames;
    int32_t sample_rate;
    double estimate_ms;  /* software buffering + denoiser; excludes the tuner and USB/ADC/DAC hardware */
    uint64_t underruns, input_glitches, fifo_starved, wait_timeouts, tap_dropped;
} ta_monitor_info;

TA_API int32_t ta_monitor_start(const char* input_name, const char* output_name, int32_t exclusive_input,
                                char* error, int32_t error_size);
/* v13: send the same processed mono signal to two distinct shared endpoints.
 * Dual output starts muted until ta_monitor_set_gain is called. */
TA_API int32_t ta_monitor_start_dual(const char* input_name, const char* output_name, const char* mirror_name,
                                     int32_t exclusive_input, char* error, int32_t error_size);
TA_API void ta_monitor_stop(void);
TA_API int32_t ta_monitor_running(void);
TA_API void ta_monitor_set_gain(float gain);
TA_API void ta_monitor_set_tune(int32_t level, int32_t tonic, int32_t minor);
/* Version >= 6: engine of the running monitor (0 = VER1, 1 = Classic, 2 = mode3 from
 * version 7) and Classic parameters. For mode3 the level of ta_monitor_set_tune picks
 * ON (1) / MAX (2); a switch back into mode3 keeps the chain's AutoLevel gain from the
 * last time it ran (a fresh monitor starts it at 0 dB). While a level is on, a switch
 * keeps the outgoing engine at full weight for the incoming engine's latency, then
 * crossfades into it over 5 ms. Like
 * ta_monitor_set_tune they act on the running monitor only - call them again after
 * ta_monitor_start. Level 0 stays dry whatever the engine (a switch needs no fade);
 * ta_monitor_pitch/ta_monitor_key report the selected engine. */
TA_API void ta_monitor_set_engine(int32_t engine);
TA_API void ta_monitor_set_classic(const ta_classic_params* p);
TA_API int32_t ta_monitor_key(void);
/* Live pitch of the monitored voice (version >= 5): detected and applied target in Hz,
 * 0 when unvoiced (target 0 also when Classic's Flex leaves the note alone); analysed
 * even when the tune level is 0. */
TA_API void ta_monitor_pitch(float* detected_hz, float* target_hz, float* confidence);
TA_API float ta_monitor_input_rms(void);  /* v13: last 3 s before processing */
TA_API float ta_monitor_output_rms(void);  /* v13: last 3 s after voice processing and gain */
TA_API float ta_monitor_peak(void);  /* input peak since the last call, 0..1 */
TA_API void ta_monitor_get_info(ta_monitor_info* info);
/* Version >= 8: the noise gate of the running monitor, applied to the mic right after the
 * clock-drift FIFO and before the engine - so it also gates level 0 (dry listening). Off
 * when a monitor starts; switching ramps the gain (no click). The capture tap
 * (ta_monitor_read) always carries the ungated input.
 * The same switch runs a spectral noise reducer: it learns the mic's noise while the gate
 * is closed and takes it out while the voice holds the gate open. It delays the monitor
 * by a fixed 256 frames (5.3 ms at 48 kHz) whether on or off; estimate_ms includes it. */
TA_API void ta_monitor_set_gate(int32_t on);
TA_API void ta_monitor_tap(int32_t on);
TA_API int32_t ta_monitor_read(int16_t* out, int32_t max_frames);  /* mono 48 kHz */

/* ---- Backing-track capture (version >= 9) ------------------------------------------
 * Records what every other process on the PC plays (e.g. a karaoke track in a browser)
 * with Windows process loopback, this process tree excluded - the monitor's own output
 * never leaks in. Needs Windows 10 2004 or later. 48 kHz stereo int16, interleaved.
 * Frame k of the capture is ta_loopback_start_time() + k / 48000 seconds on the
 * QueryPerformanceCounter clock (Python's time.perf_counter on Windows); stretches in
 * which nothing plays are filled with silence, so the capture keeps that timeline.
 * One capture at a time, independent of the monitor. After ta_loopback_stop the frames
 * captured before it can still be read, until the next ta_loopback_start. */
TA_API int32_t ta_loopback_start(char* error, int32_t error_size);
/* v12: include only the specified process and descendants. PID zero is invalid.
 * Shares the single loopback capture with ta_loopback_start. */
TA_API int32_t ta_loopback_start_process(uint32_t pid, char* error, int32_t error_size);
TA_API void ta_loopback_stop(void);
TA_API int32_t ta_loopback_running(void);
TA_API double ta_loopback_start_time(void);
TA_API int32_t ta_loopback_read(int16_t* out, int32_t max_frames);  /* returns frames */
TA_API uint64_t ta_loopback_dropped(void);  /* frames lost to a reader 10 s behind */

/* ---- Out-of-key notes (version >= 10) -----------------------------------------------
 * With a key in use (manual, or VER1 MAX's detected key), a semitone outside the key that
 * is sung within 30 cents of its centre for about 60 ms is taken as meant: it becomes the
 * target (tuned to that semitone) and is held while the voice stays on it. Glides passing
 * through are too short to count. Off by default (strict key); no effect while chromatic.
 * Applies to every engine of the tuner / of the running monitor (call again after
 * ta_monitor_start). */
TA_API void ta_set_out_of_key(ta_tuner* t, int32_t on);
TA_API void ta_monitor_set_out_of_key(int32_t on);

/* ---- Capture tap timing (version >= 10) ---------------------------------------------
 * ta_monitor_read's frames follow the device clock: frames the device lost (a capture
 * discontinuity) come as silence (at most 1 s per gap). Frame k read since
 * ta_monitor_tap(1) was captured at ta_monitor_tap_start_time() + k / rate seconds on the
 * QueryPerformanceCounter clock (time.perf_counter on Windows), as the device stamped the
 * first packet; 0 until that packet arrives or without a monitor.
 * ta_monitor_tap_filled: silent frames put in so far for this monitor. */
TA_API double ta_monitor_tap_start_time(void);
TA_API uint64_t ta_monitor_tap_filled(void);

/* ---- Mix (version >= 11) ------------------------------------------------------------
 * mode3's chain without its tuner - cleanup, AutoLevel, EQ, compressors, saturation,
 * reverb (+ delay at 2), limiter - after the tuned voice of engines 0 and 1, or after the
 * plain voice of mode3 at level 0. Level 0 = no mix (default), 1 = ON, 2 = MAX. A tuning
 * mode3 chain (engine 2, level > 0) is the mix already: nothing is added. Adds 51 frames
 * at 48 kHz to ta_latency / the monitor's tuner latency; ta_set_level_hint also starts
 * its AutoLevel. A file render feeds zeros after the take for the reverb tail, as for
 * mode3. The live monitor applies it to what is heard: the tuned voice while a level is
 * on, else the dry voice. */
TA_API void ta_set_mix(ta_tuner* t, int32_t level);
TA_API void ta_monitor_set_mix(int32_t level);

#ifdef __cplusplus
}
#endif
