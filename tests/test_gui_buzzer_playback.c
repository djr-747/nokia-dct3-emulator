#include "gui_buzzer_playback.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static GuiBuzzerPlayback playback;
static int16_t out[9600];

static void test_slow_frontier_keeps_the_oscillator_continuous(void)
{
    gui_buzzer_playback_reset(&playback, 0);
    assert(gui_buzzer_playback_push(&playback, (BuzzerControl){0, 9856, 1}));
    gui_buzzer_playback_commit(&playback, 130000, 0); /* ten guest milliseconds */
    memset(out, 0, sizeof out);
    gui_buzzer_playback_mix(&playback, out, 480);
    assert(playback.cursor == 130000);
    uint32_t phase = playback.voice.phase;
    /* No producer advancement: this models a real slow emulator, rather
     * than filling an invented PCM backlog. The note must not fall silent. */
    memset(out, 0, sizeof out);
    gui_buzzer_playback_mix(&playback, out, 960);
    assert(playback.cursor == 130000);
    assert(playback.voice.phase != phase);
    unsigned zeros = 0, longest = 0;
    for (unsigned i = 0; i < 960; ++i) {
        zeros = out[i] == 0 ? zeros+1 : 0;
        if (zeros > longest) longest = zeros;
    }
    assert(longest < 8);
}

static void test_future_off_waits_for_the_completed_clock(void)
{
    assert(gui_buzzer_playback_push(&playback, (BuzzerControl){260000, 9856, 0}));
    memset(out, 0, sizeof out);
    gui_buzzer_playback_mix(&playback, out, 480);
    assert(playback.enabled == 1);
    assert(atomic_load(&playback.read) == 1);
    gui_buzzer_playback_commit(&playback, 390000, 0);
    gui_buzzer_playback_mix(&playback, out, 960);
    assert(playback.enabled == 0);
    assert(atomic_load(&playback.read) == 2);
    gui_buzzer_playback_commit(&playback, 3900000, 0);
    memset(out, 0, sizeof out);
    gui_buzzer_playback_mix(&playback, out, 9600);
    for (unsigned i = 9000; i < 9600; ++i) assert(out[i] == 0);
}

static void test_explicit_pause_reset_and_overflow(void)
{
    gui_buzzer_playback_reset(&playback, 100);
    assert(gui_buzzer_playback_push(&playback, (BuzzerControl){100, 9856, 1}));
    gui_buzzer_playback_commit(&playback, 130100, 1);
    for (unsigned i = 0; i < 960; ++i) out[i] = 1234;
    gui_buzzer_playback_mix(&playback, out, 960);
    for (unsigned i = 0; i < 960; ++i) assert(out[i] == 1234);
    assert(playback.cursor == 100 && playback.voice.phase == 0);
    gui_buzzer_playback_commit(&playback, 130100, 0);
    gui_buzzer_playback_mix(&playback, out, 480);
    assert(playback.enabled == 1);
    gui_buzzer_playback_reset(&playback, 0);
    assert(playback.enabled == 0 && playback.voice.phase == 0);
    for (unsigned i = 0; i < GUI_BUZZER_CONTROL_CAP; ++i)
        assert(gui_buzzer_playback_push(&playback, (BuzzerControl){i, 9856, 1}));
    assert(!gui_buzzer_playback_push(&playback, (BuzzerControl){2000, 9856, 0}));
    assert(gui_buzzer_playback_overflow(&playback));
    memset(out, 0, sizeof out);
    gui_buzzer_playback_mix(&playback, out, 960);
    for (unsigned i = 0; i < 960; ++i) assert(out[i] == 0);
    gui_buzzer_playback_reset(&playback, 2000);
    assert(!gui_buzzer_playback_overflow(&playback));
    assert(!gui_buzzer_playback_push(&playback, (BuzzerControl){1999, 9856, 1}));
}

static void test_headphone_time_controls_note_placement(void)
{
    /* After a pause the sounder can be ahead of the buffered stereo
     * stream. A note five milliseconds into this block must wait. */
    gui_buzzer_playback_reset(&playback, 0);
    assert(gui_buzzer_playback_push(&playback, (BuzzerControl){1365000, 29545, 1}));
    assert(gui_buzzer_playback_push(&playback, (BuzzerControl){1495000, 0, 0}));
    gui_buzzer_playback_commit(&playback, 3900000, 0);
    playback.cursor = 2600000;
    gui_buzzer_playback_align(&playback, 1300000);
    memset(out, 0, sizeof out);
    gui_buzzer_playback_mix(&playback, out, 480);
    for (unsigned i = 0; i < 240; ++i) assert(out[i] == 0);
    assert(playback.enabled && playback.voice.phase && atomic_load(&playback.read) == 1);
    uint32_t phase = playback.voice.phase;
    gui_buzzer_playback_align(&playback, 1429000);
    assert(playback.voice.phase == phase);
    gui_buzzer_playback_mix(&playback, out, 480);
    assert(!playback.enabled && atomic_load(&playback.read) == 2);
    uint64_t cursor = playback.cursor;
    gui_buzzer_playback_align(&playback, 0);
    assert(playback.cursor == cursor);
    gui_buzzer_playback_commit(&playback, 3900000, 1);
    gui_buzzer_playback_align(&playback, 1700000);
    assert(playback.cursor == cursor);
    gui_buzzer_playback_commit(&playback, 3900000, 0);
    gui_buzzer_playback_align(&playback, 4000000);
    assert(playback.cursor == 3900000);
}

static void test_short_note_is_retained_before_first_callback(void)
{
    gui_buzzer_playback_reset(&playback, 0);
    assert(gui_buzzer_playback_push(&playback, (BuzzerControl){0, 9856, 1}));
    assert(gui_buzzer_playback_push(&playback, (BuzzerControl){13000, 9856, 0}));
    gui_buzzer_playback_commit(&playback, 130000, 0);
    memset(out, 0, sizeof out);
    gui_buzzer_playback_mix(&playback, out, 480);
    unsigned nonzero = 0;
    for (unsigned i = 0; i < 480; ++i) nonzero += out[i] != 0;
    assert(nonzero > 40 && playback.enabled == 0);
}

static void test_sounder_peak_excludes_the_speaker(void)
{
    unsigned expected = 0;
    for (int pass = 0; pass < 2; ++pass) {
        gui_buzzer_playback_reset(&playback, 0);
        assert(gui_buzzer_playback_push(&playback, (BuzzerControl){0, 9856, 1}));
        gui_buzzer_playback_commit(&playback, 130000, 0);
        for (unsigned i = 0; i < 480; ++i) out[i] = pass ? INT16_MAX : 0;
        unsigned peak = gui_buzzer_playback_mix(&playback, out, 480);
        if (!pass) {
            for (unsigned i = 0; i < 480; ++i) {
                unsigned level = (unsigned)(out[i] < 0 ? -out[i] : out[i]);
                if (level > expected) expected = level;
            }
            assert(expected > 0 && expected < INT16_MAX);
        }
        assert(peak == expected);
        gui_buzzer_playback_commit(&playback, 260000, 1);
        assert(gui_buzzer_playback_mix(&playback, out, 480) == 0);
    }
}

static void test_silent_bulk_preserves_scalar_clock_and_existing_pcm(void)
{
    uint32_t random = 0x54c3310u;
    for (unsigned iteration = 0; iteration < 3000; ++iteration) {
        random = random * 1664525u + 1013904223u;
        unsigned count = random % 4097u;
        unsigned remainder = (random >> 5) % BUZZER_OUTPUT_HZ;
        uint64_t cursor = 1000000u + iteration;
        uint64_t distance = iteration % 4u ? random % 1000000u : 0u;
        uint64_t done = cursor + distance;
        uint64_t expected = cursor;
        unsigned fraction = remainder;
        /* Original per-sample completed-frontier rule is the reference. */
        for (unsigned i = 0; i < count; ++i) if (expected < done) {
            fraction += 13000000u % BUZZER_OUTPUT_HZ;
            uint64_t next = expected + 13000000u / BUZZER_OUTPUT_HZ;
            if (fraction >= BUZZER_OUTPUT_HZ) {
                ++next; fraction -= BUZZER_OUTPUT_HZ;
            }
            expected = next < done ? next : done;
        }
        gui_buzzer_playback_reset(&playback, cursor);
        playback.remainder = remainder;
        /* An unrepresentable ultrasonic control is silent too. */
        playback.enabled = iteration & 1u;
        playback.divider = playback.enabled ? 100u : 9856u;
        gui_buzzer_playback_commit(&playback, done, 0);
        for (unsigned i = 0; i < count; ++i) out[i] = (int16_t)(i * 31u);
        assert(gui_buzzer_playback_mix(&playback, out, count) == 0);
        assert(playback.cursor == expected && playback.remainder == fraction);
        assert(playback.voice.phase == 0 && !playback.voice.envelope && !playback.voice.tail);
        for (unsigned i = 0; i < count; ++i) assert(out[i] == (int16_t)(i * 31u));
    }
}

int main(void)
{
    test_slow_frontier_keeps_the_oscillator_continuous();
    test_future_off_waits_for_the_completed_clock();
    test_explicit_pause_reset_and_overflow();
    test_short_note_is_retained_before_first_callback();
    test_headphone_time_controls_note_placement();
    test_sounder_peak_excludes_the_speaker();
    test_silent_bulk_preserves_scalar_clock_and_existing_pcm();
    puts("gui buzzer playback PASS");
    return 0;
}
