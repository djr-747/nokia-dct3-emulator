#include <assert.h>
#include "dsp/c54x/chips/timer.h"

static unsigned tick(DspTimer *t)
{
    if (t->control & DSP_TSS)
        return 0;
    if (t->psc) {
        --t->psc;
        return 0;
    }
    t->psc = t->control & DSP_TDDR;
    if (t->tim) {
        --t->tim;
        return 0;
    }
    t->tim = t->prd;
    return 1;
}

static void countdown(void)
{
    for (unsigned divider = 0; divider < 16; ++divider) {
        for (unsigned psc = 0; psc < 16; ++psc) {
            for (unsigned period = 0; period < 8; ++period) {
                DspTimer initial = { 5, period, divider, psc }, slow = initial;
                unsigned first = 0;
                for (unsigned n = 0; n <= 257; ++n) {
                    if (n && tick(&slow) && !first)
                        first = n;
                    DspTimer fast = initial;
                    assert(dsp_timer_advance(&fast, n) == first);
                    assert(fast.tim == slow.tim && fast.psc == slow.psc);
                }
                assert(first == dsp_timer_due(&initial));
            }
        }
    }
}

static void registers(void)
{
    DspTimer t = { 0 };
    dsp_timer_write(&t, DSP_PRD, 0x800);
    dsp_timer_write(&t, DSP_TCR, 0x33);
    assert(dsp_timer_read(&t, DSP_TCR) == 0xd3);
    assert(!dsp_timer_due(&t) && !dsp_timer_advance(&t, UINT64_MAX));
    dsp_timer_write(&t, DSP_TCR, 0xfbd1);
    assert(dsp_timer_read(&t, DSP_TCR) == 0x8d1);
    assert(dsp_timer_read(&t, DSP_TIM) == 0x800);
    dsp_timer_write(&t, DSP_TCR, 0x31);
    assert(dsp_timer_read(&t, DSP_TCR) == 0x51);
    dsp_timer_write(&t, DSP_TIM, 2);
    assert(dsp_timer_read(&t, DSP_PRD) == 0x800);
}

static void wide(void)
{
    DspTimer t = { 0 };
    assert(dsp_timer_advance(&t, UINT64_MAX) == 1 && !t.tim && !t.psc);
    dsp_timer_write(&t, DSP_PRD, 0xffff);
    dsp_timer_write(&t, DSP_TCR, DSP_TRB | 15);
    assert(dsp_timer_due(&t) == 1048576);
    assert(dsp_timer_advance(&t, UINT64_MAX) == 1048576);
    assert(!t.tim && !t.psc);
    assert(dsp_timer_advance(&t, 1) == 1 && t.tim == 0xffff && t.psc == 15);
}

int main(void)
{
    registers();
    countdown();
    wide();
    return 0;
}
