#include <assert.h>
#include <string.h>
#include "dsp/c54x/chips/baseband/mad2_dsp.h"
#include "dsp/host/dsp_hpi.h"

static Mad2Dsp chip;
static uint16_t rom[65536];

/* Compare the fast and ordinary paths at the same timer phase. */
static void idle_grant(Mad2Dsp *m, unsigned mode)
{
    m->cpu.idle = mode;
    const unsigned clocks = mad2_dsp_quiet_clocks(m, 2);
    assert(clocks == 12);
    C54 start = m->cpu;
    DspTimerPort initial = m->timer;
    assert(mad2_dsp_run_until(m, start.cycles + clocks) == C54_STOP_DEADLINE);
    C54 end = m->cpu;
    DspTimerPort timer = m->timer;
    m->cpu = start;
    m->timer = initial;
    mad2_dsp_advance_idle(m, clocks);
    assert(m->cpu.cycles == end.cycles && m->cpu.limit == end.limit);
    assert(m->cpu.retired == end.retired && m->cpu.pc == end.pc);
    assert(m->cpu.idle == end.idle && m->cpu.ifr == end.ifr);
    assert(m->timer.clock == timer.clock && m->timer.pending == timer.pending);
    assert(m->timer.counter.tim == timer.counter.tim);
}

int main(void)
{
    enum { ENTRY = 0x1000, LEFT = 0x439, RIGHT = 0x315 };
    const uint16_t wait[] = { 0x0882, 0xfa45, ENTRY, 0x10f8, RIGHT };
    const Mad2DspImage image = {
        .program = rom, .program_words = 65536, .die = MAD2_DSP_ROM6, .overlay_end = 0x2000
    };
    Mad2Dsp *m = &chip;
    C54 *c = &m->cpu;
    assert(mad2_dsp_init(m, &image));
    memcpy(m->data + ENTRY, wait, sizeof wait);
    c->pc = ENTRY;
    c->ar[2] = LEFT;
    c->pmst = C54_OVLY;
    m->pll.mode = 0x5006;
    assert(mad2_dsp_run_until(m, 6) == C54_STOP_DEADLINE);
    assert(c->retired == 3);

    /* Enter and leave at every phase, including partly paid instructions. */
    for (unsigned i = 0; i < 6; ++i) {
        uint64_t now = c->cycles, instructions = c->retired;
        unsigned clocks = mad2_dsp_quiet_clocks(m, 19);
        assert(clocks == 114 && c->cycles == now && c->retired == instructions);
        assert(mad2_dsp_run_until(m, now + clocks) == C54_STOP_DEADLINE);
        assert(c->retired == instructions + 57);
        assert(c->cycles == now + clocks && m->timer.clock == c->cycles);
        assert(mad2_dsp_run_until(m, c->cycles + 1) == C54_STOP_DEADLINE);
    }

    assert(!mad2_dsp_quiet_clocks(m, UINT64_MAX));
    m->data[RIGHT] = 1;
    assert(!mad2_dsp_quiet_clocks(m, 2));
    m->data[RIGHT] = 0;
    m->data[ENTRY + 2]++;
    assert(!mad2_dsp_quiet_clocks(m, 2));
    m->data[ENTRY + 2]--;
    c->ar[2] = DSP_HPI_DATA_BASE;
    assert(!mad2_dsp_quiet_clocks(m, 2) && !m->hpi.last_plus_one);
    c->ar[2] = LEFT;
    m->hpi.stores = 1;
    assert(!mad2_dsp_quiet_clocks(m, 2));
    m->hpi.stores = 0;
    m->hpi.waits = 1;
    assert(!mad2_dsp_quiet_clocks(m, 2));
    m->hpi.waits = 0;
    c->imr = m->uncertain_lines = DSP_TINT;
    assert(!mad2_dsp_quiet_clocks(m, 2));
    m->uncertain_lines = 0;
    c->ifr = DSP_TINT;
    assert(!mad2_dsp_quiet_clocks(m, 2));
    c->imr = 0;

    /* An edge exactly at the end belongs to the normal grant. */
    m->timer.accept_at = c->cycles + 12;
    assert(mad2_dsp_quiet_clocks(m, 1) == 6 && !mad2_dsp_quiet_clocks(m, 2));
    c->ifr = m->timer.accept_at = 0;
    m->timer.counter.tim = 9;
    assert(mad2_dsp_quiet_clocks(m, 1) == 6 && !mad2_dsp_quiet_clocks(m, 2));
    m->timer.counter.tim = 100;
    m->pll.mode &= ~DSP_PLL_SELECT;
    m->pll.divider_at = c->cycles + 12;
    assert(mad2_dsp_quiet_clocks(m, 1) == 6 && !mad2_dsp_quiet_clocks(m, 2));
    m->pll.divider_at = 0;
    assert(!mad2_dsp_quiet_clocks(m, 1));
    m->pll.mode |= DSP_PLL_SELECT;
    c->pc = 0;
    for (unsigned mode = 1; mode <= 3; ++mode)
        idle_grant(m, mode);
    assert(mad2_dsp_quiet_clocks(m, INT_MAX / 6) == (INT_MAX / 6) * 6);
    assert(!mad2_dsp_quiet_clocks(m, INT_MAX / 6 + 1u));
    c->remaining = 1;
    assert(!mad2_dsp_quiet_clocks(m, 2));
    return 0;
}
