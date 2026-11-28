#include "gui_audio_playback.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { CAP = 2048, BLOCK = 480 };
static GuiAudioPlayback p;
static int16_t ring[CAP], output[1024];
static uint32_t head, tail;

static void reset(uint32_t anchor)
{
    memset(ring, 0xa5, sizeof ring);
    gui_audio_playback_reset(&p, anchor);
    head = tail = anchor;
}
static void push(int16_t sample)
{
    assert(head - tail < CAP - 1u);
    ring[head++ & (CAP - 1u)] = sample;
}
static GuiAudioPlaybackMetrics render(unsigned count)
{
    GuiAudioPlaybackMetrics m;
    tail = gui_audio_playback_render(&p, ring, CAP, head, 8000, 48000,
                                     output, count, &m);
    assert(head - tail < CAP);
    return m;
}
static void test_source_boundary(void)
{
    reset(50000);
    for (unsigned part = 0; part < 60; ++part) {
        for (unsigned i = 0; i < 80; ++i) push(12000);
        assert(render(BLOCK).underrun_samples == 0);
    }
    assert(output[BLOCK - 1u] > 10000);
    /* Keep the old backing bytes: only the new source's published prefix
     * may be read, and no old overlap/FIFO sample may survive reset. */
    gui_audio_playback_reset(&p, head);
    tail = head;
    for (unsigned part = 0; part < 60; ++part) {
        for (unsigned i = 0; i < 80; ++i) push(0);
        assert(render(BLOCK).underrun_samples == 0);
        for (unsigned i = 0; i < BLOCK; ++i) assert(output[i] == 0);
    }
}
static void test_pause_and_resume(void)
{
    reset(1234);
    for (unsigned part = 0; part < 60; ++part) {
        for (unsigned i = 0; i < 80; ++i) push(12000);
        (void)render(BLOCK);
    }
    uint64_t missing = 0;
    for (unsigned part = 0; part < 200; ++part) {
        missing += render(BLOCK).underrun_samples;
        if (part > 30)
            for (unsigned i = 0; i < BLOCK; ++i) assert(output[i] == 0);
    }
    assert(missing > 0 && !p.primed);
    /* An absent producer is not a new 1/8-speed source. */
    assert(p.waiting && p.producer_ratio == 1.0);
    for (unsigned part = 0; part < 60; ++part) {
        for (unsigned i = 0; i < 80; ++i) push(0);
        (void)render(BLOCK);
        /* Once the old stream has faded completely, a silent resumed
         * producer must not replay the unframed suffix from before pause. */
        for (unsigned i = 0; i < BLOCK; ++i) assert(output[i] == 0);
    }
    assert(p.primed && !p.waiting);
}
static int16_t sample_at(uint32_t n)
{
    uint32_t value = n * 1664525u + 1013904223u;
    value ^= value >> 13;
    return (int16_t)((int)(value >> 18) - 8192);
}
static void sequence(uint32_t anchor, int16_t *all)
{
    reset(anchor);
    uint32_t supplied = 0;
    for (unsigned part = 0; part < 300; ++part) {
        for (unsigned i = 0; i < 80; ++i) push(sample_at(supplied++));
        assert(render(BLOCK).underrun_samples == 0);
        memcpy(all + part * BLOCK, output, sizeof *output * BLOCK);
    }
}
static void test_cursor_wrap(void)
{
    int16_t *a = malloc(300u * BLOCK * sizeof *a);
    int16_t *b = malloc(300u * BLOCK * sizeof *b);
    assert(a && b);
    sequence(0, a);
    sequence(UINT32_MAX - 511u, b);
    assert(memcmp(a, b, 300u * BLOCK * sizeof *a) == 0);
    free(a); free(b);
}
static void crowded_sequence(uint32_t capacity, int16_t *all)
{
    int16_t storage[4096];
    GuiAudioPlayback state;
    uint32_t write = 0, read = 0, supplied = 0;
    memset(storage, 0xa5, sizeof storage);
    gui_audio_playback_reset(&state, 0);
    for (unsigned part = 0; part < 300; ++part) {
        while (write - read < 2047u) {
            storage[write++ & (capacity - 1u)] = sample_at(supplied++);
        }
        GuiAudioPlaybackMetrics metrics;
        read = gui_audio_playback_render(&state, storage, capacity, write,
            8000, 48000, all + part * BLOCK, BLOCK, &metrics);
        assert(!metrics.underrun_samples);
    }
}
static void test_released_history(void)
{
    int16_t *small = malloc(300u * BLOCK * sizeof *small);
    int16_t *large = malloc(300u * BLOCK * sizeof *large);
    assert(small && large);
    /* Identical published samples and timing. Only the smaller ring reuses
     * released slots immediately. Playback must not depend on freed bytes. */
    crowded_sequence(2048, small);
    crowded_sequence(4096, large);
    assert(memcmp(small, large, 300u * BLOCK * sizeof *small) == 0);
    free(small); free(large);
}
static void test_invalid_input(void)
{
    const double rates[] = {0, -1, NAN, INFINITY};
    for (unsigned r = 0; r < sizeof rates / sizeof *rates; ++r) {
        reset(123);
        memset(output, 0x5a, sizeof output);
        GuiAudioPlaybackMetrics m;
        assert(gui_audio_playback_render(&p, ring, CAP, 123, rates[r], 48000,
            output, BLOCK, &m) == 123);
        for (unsigned i = 0; i < BLOCK; ++i) assert(output[i] == 0);
    }
}

static void test_speech_band_reconstruction(void)
{
    const double pi = 3.14159265358979323846;
    const unsigned rates[] = {48000, 44100};
    const unsigned tones[] = {200, 1000, 2000, 3000, 3400};
    for (unsigned r = 0; r < sizeof rates/sizeof *rates; ++r) {
        unsigned count = rates[r]/100;
        for (unsigned f = 0; f < sizeof tones/sizeof *tones; ++f) {
            reset(0);
            uint32_t supplied = 0, measured = 0;
            double real = 0, imag = 0, image_real = 0, image_imag = 0;
            for (unsigned block = 0; block < 300; ++block) {
                for (unsigned i = 0; i < 80; ++i)
                    push((int16_t)lrint(12000*sin(2*pi*tones[f]*supplied++/8000)));
                GuiAudioPlaybackMetrics m;
                tail = gui_audio_playback_render(&p, ring, CAP, head,
                    8000, rates[r], output, count, &m);
                assert(!m.underrun_samples);
                if (block < 100) continue;
                for (unsigned i = 0; i < count; ++i) {
                    double time = (double)measured++/rates[r];
                    real += output[i]*cos(2*pi*tones[f]*time);
                    imag += output[i]*sin(2*pi*tones[f]*time);
                    image_real += output[i]*cos(2*pi*(8000-tones[f])*time);
                    image_imag += output[i]*sin(2*pi*(8000-tones[f])*time);
                }
            }
            double amplitude = 2*hypot(real,imag)/measured;
            double image = 2*hypot(image_real,image_imag)/measured;
            /* Independent sine projections: retain the whole voice band
             * within 0.18dB and reject its first spectral image by 60dB.
             * Linear interpolation fails both at the upper speech band. */
            assert(amplitude > 12000*.98 && amplitude < 12000*1.02);
            assert(image < amplitude*.001);
        }
    }
}
int main(void)
{
    test_source_boundary(); test_pause_and_resume(); test_cursor_wrap(); test_released_history(); test_invalid_input();
    test_speech_band_reconstruction();
    puts("host playback source boundaries, pause/resume, ring/cursor wrap: PASS");
    return 0;
}
