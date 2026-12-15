#include <assert.h>
#include "dsp/c54x/chips/timer_port.h"

static void adjacent(void)
{
    DspTimerPort timer;
    C54 cpu = { .limit = 100 };
    dsp_timer_port_reset(&timer, 0);
    timer.counter = (DspTimer){ 0x800, 0x800, DSP_TSS, 0 };
    dsp_timer_port_write(&timer, &cpu, DSP_TCR, DSP_TRB);
    assert(cpu.limit == 2 && !cpu.remaining);
    cpu.cycles = 1;
    dsp_timer_port_write(&timer, &cpu, DSP_TCR, DSP_TSS);
    assert(cpu.remaining == 1 && timer.count == 2);
    assert(!dsp_timer_sync(&timer, 2, false));
    assert(timer.hold && timer.count == 1);
    cpu.cycles = 3;
    cpu.remaining = 0;
    assert(dsp_timer_port_read(&timer, &cpu, DSP_TIM) == 0x7ff);
    assert(cpu.remaining == 3 && timer.clock == 2 && timer.counter.tim == 0x800);
    assert(!dsp_timer_sync(&timer, 7, false));
    assert(!timer.count && timer.counter.tim == 0x7ff && timer.counter.control == DSP_TSS);
}

static void collision(unsigned reg)
{
    DspTimerPort timer;
    C54 cpu = { .limit = 50 };
    dsp_timer_port_reset(&timer, 0);
    timer.counter = (DspTimer){ 1, 9, 0, 0 };
    dsp_timer_port_write(&timer, &cpu, reg, 200);
    assert(dsp_timer_deadline(&timer, false) == 2);
    assert(!dsp_timer_sync(&timer, 2, false));
    assert(timer.counter.tim == (reg == DSP_TIM ? 200 : 9));
    assert(timer.counter.prd == (reg == DSP_PRD ? 200 : 9));
    assert(dsp_timer_deadline(&timer, false) == 4);
    assert(!dsp_timer_sync(&timer, 3, false));
    assert(dsp_timer_sync(&timer, 4, false) == 4);
}

static void dense(void)
{
    for (unsigned period = 0; period < 7; ++period) {
        for (unsigned step = 1; step < 17; ++step) {
            DspTimerPort t;
            dsp_timer_port_reset(&t, 7);
            t.counter = (DspTimer){ 0, period, 0, 0 };
            unsigned expected = 10;
            for (unsigned i = 1; i < 20; ++i) {
                unsigned end = 7 + i * step;
                assert(dsp_timer_deadline(&t, false) == expected);
                assert(dsp_timer_sync(&t, end, false) == (expected <= end ? expected : 0));
                while (expected <= end)
                    expected += period + 1;
            }
        }
    }
}

int main(void)
{
    adjacent();
    collision(DSP_TIM);
    collision(DSP_PRD);
    dense();
    return 0;
}
