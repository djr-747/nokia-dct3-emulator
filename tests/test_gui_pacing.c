#include "gui_pacing.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

enum { FRAME = 216667, TICKS_MS = 13000 };

static void test_frame_deadline(void)
{
    /* FLASHWAIT can release the parked phone at RTC zero. */
    assert(gui_next_frame_deadline(FRAME, 0) == FRAME);
    assert(gui_next_frame_deadline(FRAME, FRAME - 1) == FRAME);
    assert(gui_next_frame_deadline(FRAME, FRAME) == 2 * FRAME);
    assert(gui_next_frame_deadline(FRAME, FRAME + 3) == 2 * FRAME);
    assert(gui_next_frame_deadline(FRAME, 9 * FRAME - 1) == 9 * FRAME);
    assert(gui_next_frame_deadline(37, 37 + 9 * FRAME) == 37 + 10 * FRAME);
    assert(gui_next_frame_deadline(UINT64_MAX - FRAME, UINT64_MAX - FRAME) == UINT64_MAX);
    assert(gui_next_frame_deadline(UINT64_MAX - 1, UINT64_MAX - 1) == UINT64_MAX);
    assert(gui_next_frame_deadline(FRAME, UINT64_MAX) == UINT64_MAX);
}

static void test_continuous_boot(void)
{
    GuiPacer p = {0};
    uint32_t ms = 70;
    uint64_t rtc = FRAME;
    assert(gui_pacer_delay(&p, rtc, ms) == 0);

    /* 48 slow frames take 1344 ms for 800 ms of guest time. No
     * individual frame was a pause. Use available headroom on recovery. */
    for (unsigned i = 0; i < 48; ++i) {
        ms += 28;
        rtc += FRAME;
        assert(gui_pacer_delay(&p, rtc, ms) == 0);
    }
    for (unsigned i = 0; i < 51; ++i) {
        ms += 6;
        rtc += FRAME;
        assert(gui_pacer_delay(&p, rtc, ms) == 0);
    }
    assert(gui_pacer_delay(&p, rtc + FRAME, ms + 6) == 10);
}

static void test_continuous_pacing(void)
{
    GuiPacer p = {0};
    uint32_t ms = UINT32_MAX - 250;
    uint32_t start = ms;
    assert(gui_pacer_delay(&p, 0, ms) == 0);
    for (uint64_t i = 1; i <= 6000; ++i) {
        ms += 6;
        ms += gui_pacer_delay(&p, i * FRAME, ms);
        int64_t delta = (int64_t)(i * FRAME) - (int64_t)(ms - start) * TICKS_MS;
        assert(delta >= 0 && delta <= TICKS_MS);
    }
}

static void test_pause_and_overload(void)
{
    GuiPacer p = {0};
    assert(gui_pacer_delay(&p, 0, 0) == 0);
    assert(gui_pacer_delay(&p, FRAME, 6) == 10);
    /* Previous sleep or host oversleep is charged exactly once. */
    assert(gui_pacer_delay(&p, 2 * FRAME, 35) == 0);
    assert(gui_pacer_delay(&p, 3 * FRAME, 41) == 9);
    assert(gui_pacer_delay(&p, 4 * FRAME, 1041) == 0);
    assert(gui_pacer_delay(&p, 5 * FRAME, 1047) == 10);
    assert(gui_pacer_delay(&p, 0, 1063) == 0);
    assert(gui_pacer_delay(&p, FRAME, 1069) == 10);

    p = (GuiPacer){0};
    for (uint32_t i = 0; i <= 1000; ++i)
        assert(gui_pacer_delay(&p, i * FRAME, i * 40) == 0);
    for (uint32_t i = 1; i <= 60; ++i)
        assert(gui_pacer_delay(&p, (1000 + i) * FRAME, 40000) == 0);
    assert(gui_pacer_delay(&p, 1061 * FRAME, 40000) == 16);
    assert(gui_pacer_delay(&p, UINT64_MAX, 40001) == 250);
    p.started = false;
    assert(gui_pacer_delay(&p, 0, 40002) == 0);
}

int main(void)
{
    test_frame_deadline();
    test_continuous_boot();
    test_continuous_pacing();
    test_pause_and_overload();
    puts("gui pacing ok");
    return 0;
}
