#include <assert.h>
#include "dsp/c54x/chips/baseband/mad2_dsp.h"

static uint16_t rom[65536];
static Mad2Dsp phone, split;
enum { ENTRY = 0x1000, VECTOR = 19 * 4 };

static void setup(unsigned tim, unsigned prd)
{
    const Mad2DspImage image = {
        .program = rom, .program_words = 65536, .die = MAD2_DSP_ROM6, .overlay_end = 0x2000
    };
    assert(mad2_dsp_init(&phone, &image));
    phone.cpu.pc = ENTRY;
    phone.cpu.sp = 0x2000;
    phone.cpu.pmst = C54_OVLY;
    phone.cpu.imr = DSP_TINT;
    phone.cpu.st1 &= ~C54_INTM;
    phone.timer.counter.tim = tim;
    phone.timer.counter.prd = prd;
    for (unsigned i = 0; i != 32; ++i)
        phone.data[ENTRY + i] = 0xf495;
    rom[VECTOR] = 0xf495;
}

static void run(Mad2Dsp *m, unsigned through)
{
    assert(mad2_dsp_run_until(m, through) == C54_STOP_DEADLINE);
    assert(m->cpu.cycles == through && m->timer.clock == through);
}

static void compare(void)
{
    assert(split.cpu.pc == phone.cpu.pc && split.cpu.retired == phone.cpu.retired);
    assert(split.cpu.sp == phone.cpu.sp && split.cpu.rtn == phone.cpu.rtn);
    assert(split.cpu.ifr == phone.cpu.ifr && split.bus.deferred == phone.bus.deferred);
    assert(split.cpu.remaining == phone.cpu.remaining && split.cpu.idle == phone.cpu.idle);
    assert(split.timer.counter.tim == phone.timer.counter.tim);
    assert(split.timer.accept_at == phone.timer.accept_at);
    assert(split.timer.pending == phone.timer.pending);
    assert(split.timer.count == phone.timer.count);
}

static void adjacent_writes(void)
{
    setup(0x800, 0x800);
    phone.timer.counter.control = DSP_TSS;
    phone.cpu.acc[0] = DSP_TRB;
    phone.cpu.acc[1] = DSP_TSS;
    phone.data[ENTRY] = 0x8826; /* STLM A,TCR */
    phone.data[ENTRY + 1] = 0x8926;
    phone.data[ENTRY + 2] = 0x4824; /* LDM TIM,A */
    split = phone;
    mad2_dsp_rebind(&split);
    run(&phone, 7);
    assert(phone.cpu.retired == 3 && phone.cpu.acc[0] == 0x7ff);
    run(&split, 2);
    assert(split.cpu.retired == 1 && split.cpu.remaining == 1 && split.timer.count == 1);
    mad2_dsp_rebind(&split);
    run(&split, 7);
    assert(split.cpu.acc[0] == phone.cpu.acc[0]);
    compare();
}

static void interrupt(void)
{
    setup(0, 100);
    split = phone;
    mad2_dsp_rebind(&split);
    run(&phone, 10);
    run(&split, 1);
    assert(split.timer.counter.tim == 100 && !split.cpu.ifr);
    run(&split, 3);
    assert(split.cpu.ifr == DSP_TINT && split.timer.accept_at == 6);
    mad2_dsp_rebind(&split);
    run(&split, 6);
    assert(split.cpu.sp == 0x2000 && split.cpu.ifr == DSP_TINT);
    run(&split, 7);
    assert(split.cpu.pc == VECTOR && split.cpu.remaining == 2 && split.cpu.retired == 6);
    assert(split.data[0x1fff] == ENTRY + 6 && !split.cpu.ifr);
    run(&split, 9);
    assert(split.cpu.pc == VECTOR && !split.cpu.remaining);
    run(&split, 10);
    assert(split.cpu.pc == VECTOR + 1 && split.cpu.retired == 7);
    compare();

    setup(0, 100);
    run(&phone, 3);
    mad2_dsp_interrupt(&phone, DSP_TINT);
    assert(!phone.bus.deferred && phone.cpu.pc == VECTOR && phone.data[0x1fff] == ENTRY + 3);
}

static void timed_poll(void)
{
    for (unsigned tim = 14; tim < 32; ++tim) {
        setup(tim, 0xffff);
        const uint16_t code[] = { 0x0985, 0xfa4d, ENTRY, 0x11f8, 0x315 };
        for (unsigned i = 0; i < 5; ++i)
            phone.data[ENTRY + i] = code[i];
        phone.cpu.ar[5] = 0x439;
        phone.cpu.acc[1] = phone.data[0x439] = phone.data[0x315] = 0x53;
        /* Fill the overlay fetch view first. All later TINT phases must
         * preserve the same interrupted PC and stacked return address. */
        run(&phone, 6);
        assert(c54_in_stable_poll(&phone.cpu));
        split = phone;
        mad2_dsp_rebind(&split);
        run(&phone, tim + 3);
        for (unsigned i = 7; i <= tim + 3; ++i)
            run(&split, i);
        compare();
        assert(phone.cpu.ifr & DSP_TINT);
        assert(!c54_in_stable_poll(&phone.cpu));
        for (unsigned i = tim + 4; i <= tim + 16; ++i) {
            run(&phone, i);
            run(&split, i);
            compare();
        }
        assert(phone.cpu.sp == 0x1fff && phone.cpu.rtn == phone.data[0x1fff]);
        assert(phone.cpu.rtn == ENTRY || phone.cpu.rtn == ENTRY + 1);
    }
}

static void sleep(void)
{
    setup(16, 128);
    phone.data[ENTRY] = 0xf4e1; /* IDLE 1 */
    split = phone;
    mad2_dsp_rebind(&split);
    run(&phone, 25);
    run(&split, 20);
    assert(split.cpu.pc == VECTOR && split.cpu.remaining == 5 && split.cpu.retired == 1);
    assert(split.data[0x1fff] == ENTRY + 1);
    run(&split, 25);
    assert(split.timer.counter.tim == 120 && !split.cpu.remaining);
    compare();

    setup(16, 128);
    phone.data[ENTRY] = 0xf6e1; /* IDLE 2 */
    split = phone;
    mad2_dsp_rebind(&split);
    run(&phone, 50);
    assert(phone.timer.counter.tim == 12 && phone.cpu.idle == 2);
    run(&split, 1);
    assert(split.timer.counter.tim == 15 && split.cpu.remaining == 3);
    mad2_dsp_stall(&split, 2);
    assert(split.timer.counter.tim == 13 && split.cpu.remaining == 3);
    run(&split, 6);
    assert(split.timer.counter.tim == 10 && !split.cpu.remaining);
    mad2_dsp_stall(&split, 2);
    run(&split, 50);
    assert(split.timer.counter.tim == 10 && split.cpu.idle == 2);
    mad2_dsp_interrupt(&split, DSP_TINT);
    run(&split, 56);
    assert(split.timer.counter.tim == 4 && split.cpu.pc == VECTOR);
}

int main(void)
{
    adjacent_writes();
    interrupt();
    timed_poll();
    sleep();
    return 0;
}
