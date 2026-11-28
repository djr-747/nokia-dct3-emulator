/* SDL microphone capture, bounded host resampling and ADC-source replay.
 * No machine state is observed: the frontend owns binding to the ADC. */
#ifdef DCT3_SDL
#include <SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include "gui_mic.h"
#include "gui_audio_meter.h"
#include "host/pcm_input.h"
#define AUDIO_DEV_HZ 48000u
// --- PC microphone input (SDL capture -> HAL pcm_source) --------------------
// GUIMIC=1 opens the default mono S16 capture device. SDL supplies a native
// host-rate stream (normally 48 kHz); PcmInputAdapter low-pass filters before
// downsampling to target_rate. The co-sim can run below realtime, so it retains
// a 60ms backlog, or two negotiated capture quanta if larger. Older samples
// are dropped rather than accumulating seconds of stale microphone latency.
// GUIMIC_RECORD=<path> records exactly the codec-rate samples handed to the
// emulated COBBA ADC for replay with
// DSP54_PCMIN_FILE=<path>.
#define MICRING_SZ 65536u
static int16_t g_mic_ring[MICRING_SZ];
static PcmInputAdapter g_mic_input;
static SDL_AudioDeviceID g_mic_dev = 0;
static SDL_SpinLock g_mic_lock = 0;
static FILE *g_mic_record = NULL;
static int g_mic_meter_enabled;
static GuiAudioMeter g_mic_meter;
static uint64_t g_mic_delivered; /* source thread only */
static _Atomic uint64_t g_mic_delivered_published;

static void mic_capture_cb(void *ud, Uint8 *stream, int len)
{
    size_t count = len > 0 ? (size_t)len / sizeof(int16_t) : 0u;
    (void)ud;
    if (!count)
        return;
    if (g_mic_meter_enabled)
        gui_audio_meter_push(&g_mic_meter, (const int16_t *)stream, count);
    SDL_AtomicLock(&g_mic_lock);
    pcm_input_push(&g_mic_input, (const int16_t *)stream, count);
    SDL_AtomicUnlock(&g_mic_lock);
}

void gui_mic_open(int playback_opened, int meters, uint32_t target_rate)
{
    g_mic_meter_enabled = meters;
    const char *enabled = getenv("GUIMIC");
    const char *device = getenv("GUIMIC_DEVICE");
    SDL_AudioSpec want, have;
    int pipewire_hint;

    if (!enabled || !*enabled || atoi(enabled) == 0)
        return;
    pipewire_hint = gui_audio_prefer_pipewire();
    if (SDL_InitSubSystem(SDL_INIT_AUDIO) != 0) {
        if (pipewire_hint && !playback_opened) {
            gui_audio_clear_pipewire_hint();
            if (SDL_InitSubSystem(SDL_INIT_AUDIO) == 0)
                goto mic_audio_ready;
        }
        fprintf(stderr, "GUI: microphone audio init failed (%s)\n",
                SDL_GetError());
        return;
    }
mic_audio_ready:
    SDL_zero(want);
    want.freq = (int)AUDIO_DEV_HZ;
    want.format = AUDIO_S16SYS;
    want.channels = 1;
    want.samples = 1024;
    want.callback = mic_capture_cb;
    g_mic_dev = SDL_OpenAudioDevice(device && *device ? device : NULL, 1,
                                    &want, &have,
                                    SDL_AUDIO_ALLOW_FREQUENCY_CHANGE);
    if (!g_mic_dev) {
        fprintf(stderr, "GUI: no microphone capture device (%s)\n",
                SDL_GetError());
        return;
    }
    uint32_t backlog = have.freq > 0 ?
        (uint32_t)(((uint64_t)(unsigned)have.freq * 60u + 999u) / 1000u) : 0u;
    uint32_t quantum_margin = (uint32_t)have.samples * 2u;
    if (backlog < quantum_margin)
        backlog = quantum_margin;
    if (have.format != AUDIO_S16SYS || have.channels != 1 || have.freq <= 0 ||
        !pcm_input_configure(&g_mic_input, g_mic_ring, MICRING_SZ,
                             (uint32_t)have.freq, target_rate,
                             backlog)) {
        fprintf(stderr,
                "GUI: unsupported microphone format freq=%d format=%04x channels=%u\n",
                have.freq, have.format, have.channels);
        SDL_CloseAudioDevice(g_mic_dev);
        g_mic_dev = 0;
        return;
    }
    {
        const char *record = getenv("GUIMIC_RECORD");
        if (record && *record) {
            g_mic_record = fopen(record, "wb");
            if (!g_mic_record)
                fprintf(stderr, "GUI: cannot record microphone to %s\n", record);
        }
    }
    SDL_PauseAudioDevice(g_mic_dev, 0);
    fprintf(stderr,
            "GUI: microphone %d Hz mono S16 -> %u Hz codec%s\n",
            have.freq, target_rate,
            g_mic_record ? " (recording codec input)" : "");
}

int gui_pcm_source_active(void) { return g_mic_dev != 0; }

int gui_pcm_source(struct Mad2 *m, int ch, int16_t *sample)
{
    int available;
    (void)m;
    if (ch != 1 || !sample || !g_mic_dev)
        return 0;
    SDL_AtomicLock(&g_mic_lock);
    available = pcm_input_next(&g_mic_input, sample);
    SDL_AtomicUnlock(&g_mic_lock);
    if (available && g_mic_record)
        fwrite(sample, sizeof *sample, 1u, g_mic_record);
    if (available && g_mic_meter_enabled && (++g_mic_delivered % 64u) == 0u)
        atomic_store_explicit(&g_mic_delivered_published, g_mic_delivered,
                              memory_order_relaxed);
    return available;
}

void gui_mic_status(GuiHostStatus *host)
{
    static uint64_t previous;
    uint64_t delivered = atomic_load_explicit(&g_mic_delivered_published,
                                              memory_order_relaxed);
    host->mic_peak = gui_audio_meter_take(&g_mic_meter);
    host->mic_enabled = g_mic_dev != 0;
    host->mic_routed = delivered != previous;
    previous = delivered;
}

void gui_mic_close(void)
{
    if (g_mic_dev) {
        PcmInputMetrics metrics;
        SDL_CloseAudioDevice(g_mic_dev);
        g_mic_dev = 0;
        pcm_input_metrics(&g_mic_input, &metrics);
        fprintf(stderr,
                "GUI: microphone input=%llu codec=%llu nonzero=%llu peak=%u "
                "underflow=%llu overflow_drop=%llu latency_drop=%llu hash=%08X\n",
                (unsigned long long)metrics.pushed_samples,
                (unsigned long long)metrics.output_samples,
                (unsigned long long)metrics.nonzero_samples,
                metrics.peak,
                (unsigned long long)metrics.underflows,
                (unsigned long long)metrics.overflow_drops,
                (unsigned long long)metrics.latency_drops,
                metrics.hash);
    }
    if (g_mic_record) { fclose(g_mic_record); g_mic_record = NULL; }
}
#endif
