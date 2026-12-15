#include <assert.h>
#include "c54.h"

static void delayed_call_and_return(void)
{
    /* CALLD pushes the address after its delay words. RETD pops once. */
    const uint16_t code[] = { 0xf274, 5, 0xf020, 10, 0xe92a,
                              0xfe00, 0xe803, 0xe804 };
    uint16_t stack[256] = { 0 };
    const C54Bus bus = { .fetch = { .words = code, .count = 8 },
                         .read = { [2] = stack }, .write = { [2] = stack } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.sp = 0x300;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.sp == 0x2ff && stack[255] == 4 && cpu.pc == 2);
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 10 && cpu.pc == 5 && cpu.retired == 2);
    assert(c54_run_until(&cpu, 7) == C54_STOP_DEADLINE);
    assert(cpu.sp == 0x300 && cpu.pc == 6 && cpu.delay == 2);
    stack[255] = 0;
    assert(c54_run_until(&cpu, 10) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 4 && cpu.acc[1] == 42 && cpu.pc == 5);
    assert(cpu.retired == 6);
}

static void far_stack(void)
{
    const uint16_t code[] = { 0xf5e7, 0xe81a, 0xf495, 0xf495, 0xf4e4 };
    uint16_t stack[256] = { 0 };
    const C54Bus bus = { .fetch = { .first = 0x2fffc, .words = code, .count = 5 },
                         .read = { [2] = stack }, .write = { [2] = stack } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0xfffc);
    cpu.xpc = 2;
    cpu.sp = 0x300;
    cpu.acc[1] = 0x30000;
    assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
    assert(cpu.pc == 0 && cpu.xpc == 3 && cpu.sp == 0x2fe);
    assert(stack[255] == 0xfffd && stack[254] == 2);
    assert(c54_run_until(&cpu, 13) == C54_STOP_DEADLINE);
    assert(cpu.pc == 0xfffe && cpu.xpc == 2 && cpu.sp == 0x300);
    assert(cpu.acc[0] == 26 && cpu.retired == 3);
}

static void far_transfers(void)
{
    uint16_t code[6], stack[256];
    const C54Bus bus = { .fetch = { .first = 0x1fffa, .words = code, .count = 6 },
                         .read[2] = stack, .write[2] = stack };
    /* Absolute FCALL and both accumulator forms of FBACC and FCALA. */
    const uint16_t ops[] = { 0xf983, 0xf4e6, 0xf5e6, 0xf4e7, 0xf5e7 };
    for (unsigned i = 0; i < sizeof ops / sizeof *ops; ++i) {
        for (unsigned delayed = 0; delayed < 2; ++delayed) {
            C54 c;
            c54_reset(&c, &bus, 0xfffa);
            c.xpc = 1;
            c.sp = 0x300;
            c.acc[(ops[i] >> 8) & 1] = 0x31234;
            stack[254] = stack[255] = 0xdead;
            unsigned size = i ? 1 : 2;
            code[0] = ops[i] | (delayed << 9);
            code[1] = 0x1234;
            code[size] = 0xe801;
            code[size + 1] = 0xe902;
            assert(c54_step(&c) == C54_STOP_DEADLINE);
            if (i == 1 || i == 2) {
                assert(c.sp == 0x300 && stack[255] == 0xdead);
            } else {
                assert(c.sp == 0x2fe && stack[254] == 1);
                assert(stack[255] == 0xfffa + size + 2 * delayed);
            }
            if (delayed) {
                assert(c.xpc == 1 && c.pc == 0xfffa + size && c.delay == 2);
                assert(c54_step(&c) == C54_STOP_DEADLINE && c.xpc == 1);
                assert(c54_step(&c) == C54_STOP_DEADLINE);
                assert(c.acc[0] == 1 && c.acc[1] == 2);
            }
            assert(c.xpc == 3 && c.pc == 0x1234 && !c.delay);
        }
    }
}

static void conditional_returns(void)
{
    uint16_t code[] = { 0, 0xe801, 0xe902 }, stack[256] = { 0x4444 };
    const C54Bus bus = { .fetch = { code, 3, 0 }, .read[2] = stack };
    const unsigned field[] = { 0x00, 0x02, 0x03, 0x08, 0x17, 0x2b, 0x2e, 0x30, 0x3f };
    for (unsigned i = 0; i < sizeof field / sizeof *field; ++i) {
        for (unsigned flags = 0; flags < 32; ++flags) {
            unsigned tc = flags & 1, carry = (flags >> 1) & 1, bio = (flags >> 2) & 1;
            unsigned delayed = (flags >> 3) & 1;
            const int take[] = { 1, bio, !bio, !carry, !bio, !tc && !carry && !bio,
                                 !tc && carry && bio, tc, tc && carry && !bio };
            C54 c;
            c54_reset(&c, &bus, 0);
            c.sp = 0x200;
            c.st0 = (tc ? C54_TC : 0) | (carry ? C54_C : 0);
            c.bio = bio;
            code[0] = 0xfc00 | (delayed << 9) | ((flags & 16) << 3) | field[i];
            assert(c54_step(&c) == C54_STOP_DEADLINE);
            assert(c.sp == 0x200 + take[i]);
            assert(c.delay == (take[i] && delayed ? 2 : 0));
            if (c.delay) {
                assert(c54_step(&c) == C54_STOP_DEADLINE);
                assert(c54_step(&c) == C54_STOP_DEADLINE);
                assert(c.acc[0] == 1 && c.acc[1] == 2);
            }
            assert(c.pc == (take[i] ? 0x4444 : 1));
        }
    }
}

static void untaken(void)
{
    const uint16_t code[] = { 0xf90c, 0x1234, 0xfc0c };
    const C54Bus bus = { .fetch = { .words = code, .count = 3 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.sp = 0x300;
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(cpu.pc == 2 && cpu.sp == 0x300);
    assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
    assert(cpu.pc == 3 && cpu.sp == 0x300);
}

int main(void)
{
    delayed_call_and_return();
    far_stack();
    far_transfers();
    conditional_returns();
    untaken();
    return 0;
}
