#include <assert.h>
#include "c54.h"

static void delayed_condition(void)
{
    /* Capture BNEQ at the branch. Changing B in the slot cannot undo it. */
    uint16_t code[] = { 0xfa4c, 5, 0xf120, 0, 0xe8ff, 0xe807 };
    C54Bus bus = { .fetch = { .words = code, .count = 6 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.acc[1] = 1;
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(cpu.delay == 2 && cpu.pc == 2);
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.pc == 5 && cpu.acc[1] == 0 && cpu.remaining == 1);
    assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 7 && !cpu.delay && cpu.retired == 3);

    c54_reset(&cpu, &bus, 0);
    assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 255 && cpu.pc == 5);
}

static void conditional_delay_slot(void)
{
    /* BCD target,BNEQ / XC 1,ALT / LD #3,A. The final delay word
     * counts whether executed or annulled (SPRU172C, BC and XC). */
    const uint16_t code[] = { 0xfa4c, 5, 0xfd43, 0xe803, 0xe904, 0xe905 };
    const C54Bus bus = { .fetch = { .words = code, .count = 6 } };
    for (int take = 0; take <= 1; ++take) {
        for (int execute = 0; execute <= 1; ++execute) {
            C54 cpu;
            c54_reset(&cpu, &bus, 0);
            cpu.acc[0] = execute ? -1 : 1;
            cpu.acc[1] = take;
            assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
            assert(cpu.remaining == !execute);
            assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
            assert(cpu.pc == (take ? 5 : 4) && !cpu.delay && !cpu.xc);
            assert(cpu.acc[0] == (execute ? 3 : 1));
            assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
            assert(cpu.acc[1] == (take ? 5 : 4));
        }
    }
}

typedef struct {
    C54Bus bus;
    unsigned misses;
} Chip;

static void map_fetch(void *context, uint32_t address)
{
    static const uint16_t destination[] = { 0xe90a };
    Chip *chip = context;
    ++chip->misses;
    assert(address == 0x30020);
    chip->bus.fetch = (C54Fetch){ .first = address, .words = destination, .count = 1 };
}

static void far_page(void)
{
    const uint16_t code[] = { 0xfa83, 0x0020, 0xe801, 0xe802 };
    Chip chip = { .bus = { .context = &chip, .map_fetch = map_fetch,
                           .fetch = { .words = code, .count = 4 } } };
    C54 cpu;
    c54_reset(&cpu, &chip.bus, 0);
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(cpu.delay == 1 && !cpu.xpc && cpu.acc[0] == 1);
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.xpc == 3 && cpu.pc == 0x20 && cpu.acc[0] == 2 && !chip.misses);
    assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 10 && chip.misses == 1);
}

static void compound_condition(void)
{
    uint16_t code[] = { 0xf83f, 7 }; /* TC and carry and BIO low */
    const C54Bus bus = { .fetch = { .words = code, .count = 2 } };
    C54 cpu;
    for (unsigned i = 0; i < 8; ++i) {
        c54_reset(&cpu, &bus, 0);
        cpu.st0 = (i & 1 ? C54_TC : 0) | (i & 2 ? C54_C : 0);
        cpu.bio = (i >> 2) & 1u;
        assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
        assert(cpu.pc == (i == 3 ? 7 : 2));
        assert(cpu.remaining == (i == 3 ? 2 : 0));
    }
    code[0] = 0xf87b; /* BLT and BOV */
    c54_reset(&cpu, &bus, 0);
    cpu.acc[1] = -1;
    cpu.st0 = C54_OVA | C54_OVB;
    assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
    assert(cpu.pc == 7 && cpu.st0 == C54_OVA);
}

static void compound_xc(void)
{
    static const struct { uint16_t op, flag; int a, b, take; } cases[] = {
        { 0xffae, C54_C, 0, 0, 1 }, { 0xffae, 0, 0, 0, 0 },
        { 0xfff7, C54_OVA, -1, 0, 1 }, { 0xfff7, C54_OVA, 1, 0, 0 },
        { 0xff74, C54_OVA, 2, 0, 1 }, { 0xff74, C54_OVB, 2, 0, 0 },
        { 0xffef, C54_OVB, 0, -1, 0 }, { 0xffef, 0, 0, -1, 1 },
        { 0xff5b, 0, 0, -5, 1 }, { 0xff5b, 0, 0, 5, 0 },
        { 0xff59, C54_OVA | C54_OVB, 3, 4, 1 }
    };
    for (unsigned i = 0; i < sizeof cases / sizeof *cases; ++i) {
        const C54Bus bus = { .fetch = { &cases[i].op, 1, 0 } };
        C54 c;
        c54_reset(&c, &bus, 0);
        c.acc[0] = cases[i].a;
        c.acc[1] = cases[i].b;
        c.st0 = cases[i].flag;
        c.bio = 1;
        assert(c54_step(&c) == C54_STOP_DEADLINE);
        assert(c.pc == (cases[i].take ? 1 : 3));
        unsigned clear = !(cases[i].op & 0x40) || !(cases[i].op & 0x20)
                       ? 0 : (cases[i].op & 8) ? C54_OVB : C54_OVA;
        assert(c.st0 == (cases[i].flag & ~clear));
    }
}

static void earlier_inputs(void)
{
    uint16_t code[] = { 0xe801, 0x8e00, 0xff44, 0xf020, 7, 0xe9ff };
    uint16_t data[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .count = 6 }, .write = { [1] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.st0 = 2;
    cpu.acc[0] = 0x20000;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 1);
    C54 restored = cpu;
    assert(c54_run_until(&restored, 2) == C54_STOP_DEADLINE);
    assert(data[0] == 2 && !restored.trn && !(restored.st0 & C54_TC));
    assert(c54_run_until(&restored, 3) == C54_STOP_DEADLINE);
    assert(restored.pc == 3 && restored.xc == 2);
    assert(c54_run_until(&restored, 5) == C54_STOP_DEADLINE);
    assert(restored.acc[0] == 7 && restored.pc == 5 && !restored.xc);

    /* XC sees A before both prior clocks. Skip two words without decoding. */
    c54_reset(&cpu, &bus, 0);
    cpu.st0 = 2;
    code[3] = 0xf7e0;
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(cpu.pc == 5 && !cpu.xc && cpu.remaining == 2);
    assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 1 && cpu.acc[1] == 255 && cpu.retired == 4);
}

static void auxiliary_loop(void)
{
    uint16_t code[] = { 0x6c8b, 0 };
    C54Bus bus = { .fetch = { .words = code, .count = 2 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[3] = 1;
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.pc == 0 && cpu.ar[3] == 0);
    assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
    assert(cpu.pc == 2 && cpu.ar[3] == 0xffff);
}

int main(void)
{
    delayed_condition();
    conditional_delay_slot();
    far_page();
    compound_condition();
    compound_xc();
    earlier_inputs();
    auxiliary_loop();
    return 0;
}
