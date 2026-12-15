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
static void test_stereo_device_clock(void)
{
    enum { N = 1024, SIZE = GUI_STEREO_CAPACITY };
    static int16_t stereo[SIZE][2], mix[2 * N];
    /* Retire each source block in 24 ms bursts. The device requests
     * nominal 48 kHz blocks at speeds up to one percent either side. */
    for (int speed = 99; speed <= 101; ++speed) {
        GuiStereoPlayback state = {0};
        uint32_t rd = UINT32_MAX - 2000u, wr = rd, produced = 0;
        for (unsigned block = 1; block <= 1600; ++block) {
            const uint64_t elapsed = block * (uint64_t)N * 100000u / (48000u * speed);
            /* Exercise single delayed grants and a 128 ms producer stall
             * after the input and output clocks have settled. The next
             * grant must fit in the ring and every callback must stay full. */
            const int delayed = block % 73 == 0 || (block >= 1280 && block < 1286);
            const uint32_t target = delayed ? produced :
                (uint32_t)((elapsed / 24u) * 24u * 44100u / 1000u);
            while (produced < target) {
                assert(wr - rd < SIZE);
                stereo[wr % SIZE][0] = 9000;
                stereo[wr % SIZE][1] = -3000;
                ++produced;
                ++wr;
            }
            for (unsigned i = 0; i < 2 * N; ++i) mix[i] = 200;
            const uint32_t before = rd, phase = state.phase;
            rd = gui_audio_stereo_mix(&state, stereo, wr, rd, 44100, 48000, mix, N);
            assert(state.primed || block < 5);
            if (state.primed) {
                /* The reserve must not grow without bound or change the
                 * pitch correction limit, even across a cursor wrap. */
                const uint32_t used = (rd - before) * 48000u + state.phase - phase;
                assert(used >= N * (44100u - 44100u / 64u));
                assert(used <= N * (44100u + 44100u / 64u));
                assert(wr - rd < 44100u / 5u);
            }
            for (unsigned i = 0; i < N; ++i) {
                assert(mix[2 * i] == (state.primed ? 9200 : 200));
                assert(mix[2 * i + 1] == (state.primed ? -2800 : 200));
            }
        }
        /* A short supply must not force another full pre-roll. */
        rd = wr - 4;
        memset(mix, 0, sizeof mix);
        rd = gui_audio_stereo_mix(&state, stereo, wr, rd, 44100, 48000, mix, N);
        assert(state.primed && rd == wr && mix[0] == 9000 && !mix[2 * N - 1]);
        wr += N;
        memset(mix, 0, sizeof mix);
        rd = gui_audio_stereo_mix(&state, stereo, wr, rd, 44100, 48000, mix, N);
        assert(state.primed && mix[0] == 9000 && mix[2 * N - 1] == -3000);
        /* When the producer pauses, preserve the handset, then prime again. */
        for (unsigned i = 0; i < 6; ++i) {
            memset(mix, 0, sizeof mix);
            rd = gui_audio_stereo_mix(&state, stereo, wr, rd, 44100, 48000, mix, N);
        }
        assert(!state.primed && rd == wr && !state.phase && !state.played);
        assert(!mix[0] && !mix[1]);
    }
}

static void test_stereo_long_playback(void)
{
    enum { N = 1024, HZ = 44100 };
    static GuiStereoQueue q;
    int16_t mix[2 * N];
    for (unsigned speed = 99; speed <= 101; ++speed) {
        /* The 5510 plays steadily before a late slowdown in a long song.
         * Let the board fall 250 ms behind over 2.5 s, then catch up.
         * Later let the audio device miss six callbacks instead. */
        gui_stereo_queue_discard(&q);
        uint32_t produced = 0;
        for (unsigned block = 1; block <= 8500; ++block) {
            unsigned ms = (unsigned)((uint64_t)block * N * 100000 / (48000 * speed));
            if (ms >= 171000) ms += 128;
            unsigned late = 0;
            if (ms >= 155000 && ms < 157500) late = (ms - 155000) / 10;
            if (ms >= 157500 && ms < 157750) late = 157750 - ms;
            uint32_t due = (uint32_t)((uint64_t)((ms - late) / 24) * 24 * HZ / 1000);
            while (produced < due) {
                assert(q.head - q.tail < GUI_STEREO_CAPACITY);
                gui_stereo_queue_push(&q, 0, 9000, -3000);
                ++produced;
            }
            memset(mix, 0, sizeof mix);
            uint32_t before = q.tail, phase = q.playback.phase;
            gui_stereo_queue_mix(&q, HZ, 48000, mix, N);
            if (block < 5) continue;
            assert(q.playback.primed);
            for (unsigned i = 0; i < N; ++i) {
                assert(mix[2 * i] == 9000 && mix[2 * i + 1] == -3000);
            }
            uint32_t used = (q.tail - before) * 48000u + q.playback.phase - phase;
            assert(used >= N * (HZ - HZ / 64) && used <= N * (HZ + HZ / 64));
            /* Bound latency separately for interactive playback, a settled
             * stream and recovery from a delayed consumer. */
            if (ms < 30000) assert(q.head - q.tail < HZ / 5);
            if (ms < 155000) assert(q.head - q.tail < HZ * 310 / 1000);
            assert(q.head - q.tail < HZ * 450 / 1000);
        }
        assert(q.playback.played == HZ * 140u);
        gui_stereo_queue_discard(&q);
        assert(!q.playback.played && !q.playback.primed && q.head == q.tail);
    }
}

static void test_stereo_frame_time(void)
{
    static GuiStereoQueue q;
    enum { HZ = 44100, N = 1024 };
    int16_t mix[2 * N] = {0};
    const uint64_t origin = UINT64_C(5000000000);
    q.head = q.tail = UINT32_MAX - 47u;
    uint32_t start = q.head;
    for (unsigned i = 0; i < HZ * 80 / 1000 - 1; ++i)
        gui_stereo_queue_push(&q, origin + i * 295u, 1, 2);
    assert(!gui_stereo_queue_cycle(&q, HZ));
    gui_stereo_queue_push(&q, origin + (q.head - start) * 295u, 1, 2);
    assert(gui_stereo_queue_cycle(&q, HZ) == origin);
    for (unsigned i = 0; i < 3; ++i) {
        gui_stereo_queue_mix(&q, HZ, 48000, mix, N);
        assert(gui_stereo_queue_cycle(&q, HZ) == origin + (q.tail - start) * 295u);
    }
    gui_stereo_queue_mix(&q, HZ, 48000, mix, N);
    assert(!gui_stereo_queue_cycle(&q, HZ));
    gui_stereo_queue_discard(&q);
    for (unsigned i = 0; i < 4096; ++i)
        gui_stereo_queue_push(&q, 0, 0, 0);
    assert(!gui_stereo_queue_cycle(&q, HZ));
}

static void test_stereo_unplug(void)
{
    static GuiStereoQueue q;
    enum { N = 1024 };
    int16_t mix[2 * N] = {0};
    q.head = q.tail = UINT32_MAX - 16u;
    for (unsigned i = 0; i < GUI_STEREO_CAPACITY; ++i)
        gui_stereo_queue_push(&q, 0, 9000, -3000);
    gui_stereo_queue_push(&q, 0, -1, -1);
    assert(q.head - q.tail == GUI_STEREO_CAPACITY);
    gui_stereo_queue_mix(&q, 44100, 48000, mix, N);
    assert(mix[0] == 9000 && mix[1] == -3000);
    assert(q.playback.peak[0] == 9000 && q.playback.peak[1] == 3000);
    assert(q.playback.primed && q.head - q.tail > 4096);

    /* Unplug at full playback. Keep the earpiece and discard the entire
     * stereo reserve, including the fractional source position. */
    gui_stereo_queue_discard(&q);
    assert(q.head == q.tail && !q.playback.primed && !q.playback.phase &&
           !q.playback.played && !q.playback.fill_error);
    for (unsigned i = 0; i < 2 * N; ++i)
        mix[i] = 200;
    gui_stereo_queue_mix(&q, 44100, 48000, mix, N);
    assert(!q.playback.peak[0] && !q.playback.peak[1]);
    for (unsigned i = 0; i < 2 * N; ++i)
        assert(mix[i] == 200);

    /* Reinsert with a different source. No old channel data may leak. */
    for (unsigned i = 0; i < 4096; ++i)
        gui_stereo_queue_push(&q, 0, -4000, 5000);
    gui_stereo_queue_mix(&q, 44100, 48000, mix, N);
    assert(q.playback.peak[0] == 4000 && q.playback.peak[1] == 5000);
    for (unsigned i = 0; i < N; ++i)
        assert(mix[2 * i] == -3800 && mix[2 * i + 1] == 5200);
}

static void test_jack_peaks_follow_playback(void)
{
    static GuiStereoQueue q;
    int16_t mix[2] = {INT16_MIN, INT16_MAX};
    gui_stereo_queue_push(&q, 1, INT16_MIN, 0);
    gui_stereo_queue_mix(&q, 8000, 8000, mix, 1);
    /* The meter stays silent during priming even with loud mono output. */
    assert(!q.playback.peak[0] && !q.playback.peak[1]);
    for (unsigned i = 0; i < 1440; ++i)
        gui_stereo_queue_push(&q, i + 2, 0, -800);
    gui_stereo_queue_mix(&q, 8000, 8000, mix, 1);
    assert(q.playback.peak[0] == 32768u && !q.playback.peak[1]);
    assert(mix[0] == INT16_MIN && mix[1] == INT16_MAX);
    gui_stereo_queue_mix(&q, 8000, 8000, mix, 1);
    assert(!q.playback.peak[0] && q.playback.peak[1] == 800);
    assert(mix[0] == INT16_MIN && mix[1] == INT16_MAX - 800);
    gui_stereo_queue_discard(&q);
    assert(!q.playback.peak[0] && !q.playback.peak[1]);
}

int main(void)
{
    test_source_boundary(); test_pause_and_resume(); test_cursor_wrap(); test_released_history(); test_invalid_input();
    test_speech_band_reconstruction();
    test_stereo_device_clock();
    test_stereo_long_playback();
    test_stereo_unplug();
    test_stereo_frame_time();
    test_jack_peaks_follow_playback();
    puts("host playback source boundaries, pause/resume, ring/cursor wrap: PASS");
    return 0;
}
