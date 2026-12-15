#ifndef DCT3_GUI_AUDIO_PLAYBACK_H
#define DCT3_GUI_AUDIO_PLAYBACK_H

#include <stdatomic.h>
#include <stdint.h>

enum {
    GUI_PLAYBACK_WINDOW = 128,
    GUI_PLAYBACK_HOP = 64,
    GUI_PLAYBACK_SEARCH = 80,
    GUI_PLAYBACK_FIFO = 8192,
    GUI_PLAYBACK_RESAMPLE_TAPS = 69,
    GUI_PLAYBACK_RESAMPLE_PHASES = 64,
    GUI_PLAYBACK_RESAMPLE_HISTORY = 128,
    GUI_PLAYBACK_BASE_MS = 60,
    GUI_PLAYBACK_MAX_MS = 150
};

typedef struct {
    float window[GUI_PLAYBACK_WINDOW];
    float overlap[GUI_PLAYBACK_HOP], reference[GUI_PLAYBACK_HOP];
    int16_t fifo[GUI_PLAYBACK_FIFO];
    float resample_kernel[GUI_PLAYBACK_RESAMPLE_PHASES + 1][GUI_PLAYBACK_RESAMPLE_TAPS];
    int16_t resample_history[GUI_PLAYBACK_RESAMPLE_HISTORY];
    uint32_t resample_head;
    uint32_t analysis, retained, fifo_head, fifo_tail, last_head, previous_count;
    uint32_t rate_samples, rate_produced, rate_window;
    uint32_t base_target, maximum_target, target, peak_delta, previous_peak;
    uint64_t produced_total;
    double input_rate, device_rate, producer_ratio, analysis_fraction, phase;
    int16_t last_sample;
    uint8_t window_ready, have_reference, primed, observed, waiting, resample_ready;
} GuiAudioPlayback;

typedef struct {
    uint32_t preprime_samples;
    uint32_t underrun_samples;
    uint32_t nonempty_underrun_samples;
} GuiAudioPlaybackMetrics;

/* Presentation only: no DSP, machine, network, clock or allocation dependency.
 * The audio callback owns the state. Reset only while it is excluded. A new
 * source epoch must reset to its immutable first-sample publication anchor.
 * One ring stays bound through an epoch; capacity is a power of two. The
 * producer publishes data before head and retains it until the returned
 * consumer cursor is published. Indices may wrap modulo 2^32. */
void gui_audio_playback_reset(GuiAudioPlayback *playback, uint32_t anchor);
/* Optional host speaker gain; invalid/out-of-range text selects unity.
 * The S16 presentation boundary clips boosted samples to its output range. */
double gui_audio_playback_gain_parse(const char *decibels);
void gui_audio_playback_gain(int16_t *samples, uint32_t count, double factor);
uint32_t gui_audio_playback_render(GuiAudioPlayback *playback,
    const int16_t *ring, uint32_t capacity, uint32_t head,
    double input_rate, double device_rate, int16_t *out, uint32_t count,
    GuiAudioPlaybackMetrics *metrics);

/* The MU4 headphone jack has a separate sample clock. Mix its stereo
 * frames into the existing handset output using one shared phase. */
/* A 290 ms reserve plus a 128 ms device stall can exceed 18,000 frames
 * at 44.1 kHz. Use a power of two so cursor wrap preserves ring indices. */
enum { GUI_STEREO_CAPACITY = 32768 };
typedef struct {
    uint32_t phase;
    uint32_t played;
    int32_t fill_error;
    int primed;
    unsigned peak[2]; /* Last callback, resampled jack only, before the mono mix. */
} GuiStereoPlayback;

uint32_t gui_audio_stereo_mix(GuiStereoPlayback *playback,
    const int16_t ring[][2], uint32_t head, uint32_t tail,
    uint32_t input_rate, uint32_t device_rate, int16_t *out, uint32_t frames);

/* One producer on the music board and one consumer on the audio device. */
typedef struct {
    int16_t ring[GUI_STEREO_CAPACITY][2];
    uint64_t cycle[GUI_STEREO_CAPACITY];
    _Atomic uint32_t head, tail;
    GuiStereoPlayback playback;
} GuiStereoQueue;

void gui_stereo_queue_push(GuiStereoQueue *q, uint64_t cycle, int16_t left, int16_t right);
/* Consumer only. Zero when no headset frame is ready for this callback. */
uint64_t gui_stereo_queue_cycle(const GuiStereoQueue *q, uint32_t input_rate);
void gui_stereo_queue_mix(GuiStereoQueue *q, uint32_t input_rate, uint32_t device_rate,
                          int16_t *out, uint32_t frames);
/* Run on the consumer or with the device callback locked out. */
void gui_stereo_queue_discard(GuiStereoQueue *q);

#endif
