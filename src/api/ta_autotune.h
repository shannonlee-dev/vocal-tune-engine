// C ABI for embedding the hard-tune DSP (e.g. Python ctypes in Speaking Recorder).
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
// 0 = standard hard tune, 1 = maximum (version >= 2).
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
 * 0 = VER1 hard tune (default; unchanged), 1 = Classic (Auto-Tune style retune).
 * ta_process_*, ta_latency, ta_state and ta_key follow the selected engine; ta_set_key
 * applies to both; ta_set_strength only affects engine 0 (Classic uses its parameters).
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

/* ---- Native low-latency monitor (Windows WASAPI), version >= 4 -------------------
 * Mic -> (tuner of the selected engine, VER1 or Classic) -> headphones in one MMCSS audio
 * thread. Devices are chosen by endpoint friendly name (UTF-8, as Windows shows it;
 * NULL/"" = default device).
 * The input tries exclusive mode (smallest buffers) and falls back to shared; the
 * output is shared so other apps (e.g. the beat) still play. One monitor at a time. */
typedef struct ta_monitor_info {
    int32_t input_exclusive, output_exclusive;
    int32_t input_period_frames, output_period_frames, fifo_frames, tuner_latency_frames;
    int32_t sample_rate;
    double estimate_ms;  /* software buffering + tuner; excludes USB/ADC/DAC hardware */
    uint64_t underruns, input_glitches, fifo_starved, wait_timeouts, tap_dropped;
} ta_monitor_info;

TA_API int32_t ta_monitor_start(const char* input_name, const char* output_name, int32_t exclusive_input,
                                char* error, int32_t error_size);
TA_API void ta_monitor_stop(void);
TA_API int32_t ta_monitor_running(void);
TA_API void ta_monitor_set_gain(float gain);
TA_API void ta_monitor_set_tune(int32_t level, int32_t tonic, int32_t minor);
/* Version >= 6: engine of the running monitor (0 = VER1, 1 = Classic) and Classic
 * parameters. While a level is on, a switch keeps the outgoing engine at full weight for
 * the incoming engine's latency, then crossfades into it over 5 ms. Like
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
TA_API float ta_monitor_peak(void);  /* input peak since the last call, 0..1 */
TA_API void ta_monitor_get_info(ta_monitor_info* info);
TA_API void ta_monitor_tap(int32_t on);
TA_API int32_t ta_monitor_read(int16_t* out, int32_t max_frames);  /* mono 48 kHz */

#ifdef __cplusplus
}
#endif
